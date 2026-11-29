// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * cnc_api.c
 *
 * Stepper driver userspace API handlers.
 *
 * Copyright (C) 2015-2021 Glowforge, Inc. <opensource@glowforge.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#include <linux/bitops.h>
#include <linux/filelock.h>
#include "attr_parse.h"
#include "cnc_private.h"
#include "device_attr.h"
#include "notifiers.h"


#pragma mark - Character device fops

/* miscdevice sets filp's private_data pointer to itself, and it sits in the
 * driver data. An open file holds a reference to that data (cnc_life.h), so
 * the data outlives every open file, through a remove too (root's unbind of
 * the 40 V regulator runs the remove under an open file); an open file
 * also holds the module (the fops' owner). */
#define DEV_SELF_FROM_FILP(filp) \
  struct cnc *self = container_of((struct miscdevice *)(filp)->private_data, struct cnc, pulsedev)

/* Every file operation runs between these two, holding fops_lock for
 * reading: the remove marks the data gone holding it for writing, so an
 * operation runs wholly before the mark, with the hardware there, or
 * answers -ENODEV after it and touches nothing. */
static int pulsedev_enter(struct cnc *self)
{
  int ret;
  down_read(&self->fops_lock);
  ret = cnc_life_errno(&self->life);
  if (ret) {
    up_read(&self->fops_lock);
  }
  return ret;
}

static void pulsedev_leave(struct cnc *self)
{
  up_read(&self->fops_lock);
}

static int pulsedev_open(struct inode *inode, struct file *filp)
{
  DEV_SELF_FROM_FILP(filp);
  int ret = pulsedev_enter(self);
  if (ret) {
    return ret;
  }
  if (test_and_set_bit(0, &self->pulsedev_in_use)) {
    dev_warn(self->dev, PULSE_DEVICE_PATH " is in use");
    pulsedev_leave(self);
    return -EBUSY;
  }
  /* The open file's reference, given back at its final close. */
  ret = cnc_get_for_open(self);
  if (ret) {
    clear_bit(0, &self->pulsedev_in_use);
    pulsedev_leave(self);
    return ret;
  }
  /* A fresh open must not inherit the previous holder's armed dead man's
   * switch; the new holder arms its own with flock(LOCK_EX). Nor the
   * stepper faults it told the driver to ignore, nor, unless a run is in
   * flight (cnc_open_resets_run_settings), its streaming flag: the new
   * holder starts with no fault ignored and a run that ends at its last
   * byte. The motor lock carries over: a holder that locks the motors
   * before its open (the kernel drills lock every motor so that nothing
   * moves) keeps them locked. */
  self->deadman_switch_active = false;
  self->ignored_faults = 0;
  spin_lock_bh(&self->status_lock);
  if (cnc_open_resets_run_settings(self->status.state, self->start.claimed)) {
    self->status.streaming = false;
  }
  spin_unlock_bh(&self->status_lock);
  dev_info(self->dev, PULSE_DEVICE_PATH " opened");
  pulsedev_leave(self);
  return 0;
}


static int pulsedev_close(struct inode *inode, struct file *filp)
{
  DEV_SELF_FROM_FILP(filp);
  enum cnc_state st;
  bool armed;
  /* After the remove there is no hardware to stop (the remove stopped the
   * engine, parked FIRE and powered the steppers off): the reference is
   * all the close gives back. */
  if (pulsedev_enter(self)) {
    cnc_put(self);
    return 0;
  }
  /* If the deadman switch is active, halt the driver. The halt and the
   * latch relock come first, then the dead-man chain (its handlers log
   * below the console's level), the log lines last: a line at the console's
   * level prints on the serial console in this context, milliseconds a
   * line, and a lit run would play on through a line written ahead of the
   * halt. The lines say what was read before the halt. */
  st = cnc_state(self);
  armed = self->deadman_switch_active;
  /* With no dead man armed this close is no stop: a start in flight on another path still commits, and plays dark under the relock below. */
  if (armed) {
    /* Halt, not disable: dropping the 40 V rail is exactly the fast
     * off/on bounce that can wedge the stepper drivers, and crash
     * recovery must not be left in the state most likely to need the
     * rail-off ladder. The latch relock below covers the beam. The halt
     * is a stop request in every state: a run start in flight on another
     * path (a sysfs write) is refused at its commit. */
    cnc_halt(self);
  }
  cnc_laser_latch_close(self); /* every holder locks on the final close */
  if (armed && st == STATE_RUNNING) {
    dms_notifier_call_chain(&dms_notifier_list, 0, NULL);
  }
  dev_info(self->dev, PULSE_DEVICE_PATH " closed, driver state is '%s', dms is %s",
    cnc_string_for_state(st), armed ? "active" : "inactive");
  if (armed && st == STATE_RUNNING) {
    dev_warn(self->dev, PULSE_DEVICE_PATH " closed while locked and driver is running! Emergency stop.");
  }
  clear_bit(0, &self->pulsedev_in_use);
  pulsedev_leave(self);
  cnc_put(self);
  return 0;
}


static ssize_t pulsedev_write(struct file *filp, const char __user *data, size_t count, loff_t *offp)
{
  DEV_SELF_FROM_FILP(filp);
  ssize_t ret = pulsedev_enter(self);
  if (ret) {
    return ret;
  }
  ret = cnc_buffer_add_user_data(self, data, count);
  pulsedev_leave(self);
  return ret;
}


static int pulsedev_flock(struct file *filp, int cmd, struct file_lock *fl)
{
  DEV_SELF_FROM_FILP(filp);
  int ret;
  if (cmd != F_SETLK && cmd != F_SETLKW) {
    return -EINVAL;
  }
  /* A shared lock is meaningless on a single-writer device and must not
   * arm (or silently disarm) the dead man's switch. */
  if (fl->c.flc_type == F_RDLCK) {
    return -EINVAL;
  }
  ret = pulsedev_enter(self);
  if (ret) {
    return ret;
  }
  /* Arm or disarm the dead man's switch */
  self->deadman_switch_active = (fl->c.flc_type != F_UNLCK);
  dev_info(self->dev, "dms is %s", (self->deadman_switch_active) ? "active" : "inactive");
  pulsedev_leave(self);
  return 0;
}


/**
 * Seeking to certain offsets performs the following:
 * 0: clear pulse data, byte counters, and position counters
 * 1: clear pulse data and byte counters only
 * 2: clear position counters only
 */
static loff_t pulsedev_llseek(struct file *filp, loff_t off, int whence)
{
  DEV_SELF_FROM_FILP(filp);
  loff_t ret;
  if (off < 0 || off > PULSEDEV_LSEEK_MAX_VALID_OFFSET || whence != SEEK_SET) {
    return -EINVAL;
  }
  ret = pulsedev_enter(self);
  if (ret) {
    return ret;
  }
  ret = cnc_clear_pulse_data(self, (enum cnc_lseek_options)off);
  pulsedev_leave(self);
  return ret;
}



#pragma mark - Sysfs attributes

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%s\n", cnc_state_string(self));
}


static ssize_t faults_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_triggered_faults(self));
}


static ssize_t step_freq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_step_frequency(self));
}


static ssize_t step_freq_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  unsigned long new_freq;
  int ret = kstrtoul(buf, 10, &new_freq);
  if (ret) { return ret; }
  ret = cnc_set_step_frequency(self, new_freq);
  return (ret == 0) ? count : ret;
}


static ssize_t ramp_rate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_ramp_rate_hz_per_s(self));
}


static ssize_t ramp_rate_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  unsigned long new_rate;
  int ret = kstrtoul(buf, 10, &new_rate);
  if (ret) { return ret; }
  ret = cnc_set_ramp_rate_hz_per_s(self, new_rate);
  return (ret == 0) ? count : ret;
}


static ssize_t ignored_faults_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", self->ignored_faults);
}


static ssize_t ignored_faults_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  unsigned long new_mask;
  int ret = kstrtoul(buf, 10, &new_mask);
  if (ret) { return ret; }
  /* Three fault bits exist; anything wider would silently disable all
   * stepper-fault handling (the UAPI documents 0-7). */
  if (new_mask > 7) { return -EINVAL; }
  self->ignored_faults = new_mask;
  return count;
}


static ssize_t motor_lock_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_motor_lock(self));
}


static ssize_t motor_lock_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  unsigned long new_value;
  int ret = kstrtoul(buf, 10, &new_value);
  if (ret) { return ret; }
  /* 0 to 15, the two Y motors together (cnc_motor_lock_errno). */
  ret = cnc_motor_lock_errno(new_value);
  if (ret) { return ret; }
  ret = cnc_set_motor_lock(self, new_value);
  return (ret == 0) ? count : ret;
}


static ssize_t position_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  struct cnc_position *pos = (struct cnc_position *)buf;
  int ret = cnc_get_position(self, pos);
  return (ret == 0) ? sizeof(*pos) : ret;
}


/* The bytes a write may add now. A head sync that fails is answered with
 * its error, never with a count from a stale play position. */
static ssize_t free_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  size_t space;
  int ret = cnc_buffer_get_free_space(self, &space);
  return ret ? ret : scnprintf(buf, PAGE_SIZE, "%zu\n", space);
}


/* How far back a pause may walk the program, in steps: what the ring still
 * holds of what it has already played, less the deceleration tail. A caller
 * sizes both its backtrack and its laser-on lead from this, so a pause early
 * in a job (or on a ring that has just been refilled) shortens the retrace
 * instead of failing it. Each read performs SDMA channel-0 transactions. */
static ssize_t max_backtrack_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  uint32_t steps;
  mutex_lock(&self->pulsebuf_lock);
  steps = cnc_buffer_max_backtrack_length(self);
  mutex_unlock(&self->pulsebuf_lock);
  return scnprintf(buf, PAGE_SIZE, "%u\n", steps);
}


static ssize_t sdma_context_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return cnc_print_sdma_context(self, buf);
}


/* Streaming mode: a live feeder sets this to 1 to declare that running out
 * of pulse data mid-run is an UNDERRUN (fault-like STATE_UNDERRUN, position
 * no longer trusted) rather than normal end-of-program. Set it back to 0
 * after enqueueing the final bytes of a job so the terminal end-of-data is
 * treated as completion. */
static ssize_t streaming_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%d\n", self->status.streaming ? 1 : 0);
}


static ssize_t streaming_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  int on, ret = attr_parse_bit(buf, count, &on);
  if (ret) { return ret; }
  spin_lock_bh(&self->status_lock);
  self->status.streaming = on;
  spin_unlock_bh(&self->status_lock);
  return count;
}


static ssize_t underruns_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct cnc *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%u\n", self->underrun_count);
}


static ssize_t stop_requests_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_stop_requests(dev_get_drvdata(dev)));
}


static ssize_t ramp_age_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_ramp_age_ms(dev_get_drvdata(dev)));
}



/* A command attribute's write (attr_command): the command is called only
 * for a text it takes. A run and an enable take "1" alone, with one
 * optional trailing newline; a stop, a halt and a disable take any text
 * that begins with 1. A refused text is -EINVAL and changes nothing. The
 * one name gives the file, the command it calls (cnc_<cmd>) and, as the
 * written file's own name (attr->attr.name), the rule its text is read
 * by. */
#define _DEFINE_COMMAND_ATTR(cmd) \
  static int cmd##_written(void *ctx) { return cnc_##cmd(ctx); } \
  static ssize_t cmd##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    int ret = attr_command(attr->attr.name, buf, count, cmd##_written, dev_get_drvdata(dev)); \
    return (ret == 0) ? count : ret; } \
  static DEVICE_ATTR(cmd, S_IWUSR, NULL, cmd##_store)
#define DEFINE_COMMAND_ATTR(cmd) _DEFINE_COMMAND_ATTR(cmd)

#define DEFINE_MODE_ATTR(name, axis) \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    struct cnc *self = dev_get_drvdata(dev); \
    int mode, ret; if (sscanf(buf, "%d", &mode) != 1) { return -EINVAL; } \
    ret = cnc_set_microstep_mode(self, axis, mode); \
    return (ret == 0) ? count : ret; } \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    struct cnc *self = dev_get_drvdata(dev); \
    return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_microstep_mode(self, axis)); } \
  static DEVICE_ATTR(name, S_IRUSR|S_IWUSR, name##_show, name##_store)

#define DEFINE_DECAY_ATTR(name, axis) \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    struct cnc *self = dev_get_drvdata(dev); \
    int mode, ret; if (sscanf(buf, "%d", &mode) != 1) { return -EINVAL; } \
    ret = cnc_set_decay_mode(self, axis, mode); \
    return (ret == 0) ? count : ret; } \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    struct cnc *self = dev_get_drvdata(dev); \
    return scnprintf(buf, PAGE_SIZE, "%u\n", cnc_get_decay_mode(self, axis)); } \
  static DEVICE_ATTR(name, S_IRUSR|S_IWUSR, name##_show, name##_store)

/* A single Z step: 1 away from the bed, 0 toward it (attr_parse_bit). */
static ssize_t z_step_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  int up, ret = attr_parse_bit(buf, count, &up);
  if (ret) { return ret; }
  ret = cnc_single_z_step(self, up);
  return (ret == 0) ? count : ret;
}

/* A latch holder's write, read fail-safe (attr_parse_latch): "0" unlocks
 * the holder's lock, "1" locks it, and any other text locks it and is
 * refused. The lock lands before the refusal is answered. */
static ssize_t latch_store(struct cnc *self, int (*set)(struct cnc *, int),
                           const char *buf, size_t count)
{
  int lock, bad = attr_parse_latch(buf, count, &lock);
  int ret = set(self, lock);
  if (bad) { return bad; }
  return (ret == 0) ? count : ret;
}

static ssize_t laser_latch_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  return latch_store(dev_get_drvdata(dev), cnc_set_laser_latch, buf, count);
}

static ssize_t laser_latch_cooling_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  return latch_store(dev_get_drvdata(dev), cnc_set_laser_latch_cooling, buf, count);
}

/* Read-only attribute backed by an int-returning cnc_get_* function. */
#define _DEFINE_RO_GETTER_ATTR(name, fn) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return scnprintf(buf, PAGE_SIZE, "%d\n", fn(dev_get_drvdata(dev))); \
  } \
  static DEVICE_ATTR(name, S_IRUSR, name##_show, NULL)
#define DEFINE_RO_GETTER_ATTR(name, fn) _DEFINE_RO_GETTER_ATTR(name, fn)

/* Negative values: accelerate backwards, then decelerate and stop */
/* Positive values: accelerate forward, reenable laser, and continue */
/* Zero: accelerate forward, continue without reenabling laser */
static ssize_t resume_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) {
  long long raw_value;
  int32_t value;
  /* For ease of interfacing, allow signed and unsigned 2s complement values
   * (numbers in [2147483648,4294967295] are negative); the waypoint
   * counter's 28 bits bound the magnitude (cnc_resume_value). */
  struct cnc *self = dev_get_drvdata(dev);
  int ret = kstrtoll(buf, 10, &raw_value);
  if (ret) { return ret; }
  ret = cnc_resume_value(raw_value, &value);
  if (ret) { return ret; }
  if (value < 0) {
    ret = cnc_backtrack(self, -value);
  } else {
    ret = cnc_resume(self, value);
  }
  return (ret == 0) ? count : ret;
}



#ifdef GF_FAULT_INJECT
/* Debug builds only (cnc_fault_inject): a write of a stepper fault line's
 * number, 0 to 2, takes that line's edge as if its line read asserted. */
static ssize_t inject_fault_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct cnc *self = dev_get_drvdata(dev);
  unsigned long line;
  int ret = kstrtoul(buf, 10, &line);
  if (ret) { return ret; }
  ret = cnc_fault_inject(self, line);
  return (ret == 0) ? count : ret;
}
static DEVICE_ATTR(inject_fault, S_IWUSR, NULL, inject_fault_store);
#endif

DEFINE_COMMAND_ATTR(ATTR_RUN);
DEFINE_COMMAND_ATTR(ATTR_STOP);
DEFINE_COMMAND_ATTR(ATTR_HALT);
DEFINE_COMMAND_ATTR(ATTR_DISABLE);
DEFINE_COMMAND_ATTR(ATTR_ENABLE);
DEFINE_DEVICE_ATTR(ATTR_RESUME, S_IWUSR, NULL, resume_store);
DEFINE_DEVICE_ATTR(ATTR_STATE, S_IRUSR, state_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_FAULTS, S_IRUSR, faults_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_IGNORED_FAULTS, S_IRUSR|S_IWUSR, ignored_faults_show, ignored_faults_store);
DEFINE_DEVICE_ATTR(ATTR_STEP_FREQ, S_IRUSR|S_IWUSR, step_freq_show, step_freq_store);
DEFINE_DEVICE_ATTR(ATTR_RAMP_RATE, S_IRUSR|S_IWUSR, ramp_rate_show, ramp_rate_store);
DEFINE_DEVICE_ATTR(ATTR_POSITION, S_IRUSR, position_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_FREE, S_IRUSR, free_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_MAX_BACKTRACK, S_IRUSR, max_backtrack_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_SDMA_CONTEXT, S_IRUSR, sdma_context_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_MOTOR_LOCK, S_IRUSR|S_IWUSR, motor_lock_show, motor_lock_store);
DEFINE_DEVICE_ATTR(ATTR_STREAMING, S_IRUSR|S_IWUSR, streaming_show, streaming_store);
DEFINE_DEVICE_ATTR(ATTR_UNDERRUNS, S_IRUSR, underruns_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_STOP_REQUESTS, S_IRUSR, stop_requests_show, NULL);
DEFINE_DEVICE_ATTR(ATTR_RAMP_AGE_MS, S_IRUSR, ramp_age_ms_show, NULL);
DEFINE_MODE_ATTR(ATTR_X_MODE, AXIS_X);
DEFINE_MODE_ATTR(ATTR_Y_MODE, AXIS_Y);
DEFINE_DECAY_ATTR(ATTR_X_DECAY, AXIS_X);
DEFINE_DECAY_ATTR(ATTR_Y_DECAY, AXIS_Y);
DEFINE_DEVICE_ATTR(ATTR_Z_STEP, S_IWUSR, NULL, z_step_store);
DEFINE_DEVICE_ATTR(ATTR_LASER_LATCH, S_IWUSR, NULL, laser_latch_store);
DEFINE_DEVICE_ATTR(ATTR_LASER_LATCH_COOLING, S_IWUSR, NULL, laser_latch_cooling_store);
DEFINE_RO_GETTER_ATTR(ATTR_LASER_ENABLE, cnc_get_laser_enable);
DEFINE_RO_GETTER_ATTR(ATTR_LASER_ON, cnc_get_laser_on);
DEFINE_RO_GETTER_ATTR(ATTR_LASER_ON_SAMPLED, cnc_get_laser_on_sampled);
DEFINE_RO_GETTER_ATTR(ATTR_LASER_PGOOD, cnc_get_laser_pgood);
DEFINE_RO_GETTER_ATTR(ATTR_LASER_PGOOD_SAMPLED, cnc_get_laser_pgood_sampled);
DEFINE_RO_GETTER_ATTR(ATTR_INTERLOCK_CIRCUIT, cnc_get_interlock_circuit);
DEFINE_RO_GETTER_ATTR(ATTR_INTERLOCK_LATCH_RESET, cnc_get_interlock_latch_reset);
DEFINE_RO_GETTER_ATTR(ATTR_BUTTON_LATCH, cnc_get_button_latch);
DEFINE_RO_GETTER_ATTR(ATTR_CHARGE_PUMP_ALIVE, cnc_get_charge_pump_alive);

static struct attribute *cnc_attrs[] = {
  DEV_ATTR_PTR(ATTR_STATE),
  DEV_ATTR_PTR(ATTR_FAULTS),
  DEV_ATTR_PTR(ATTR_IGNORED_FAULTS),
  DEV_ATTR_PTR(ATTR_STEP_FREQ),
  DEV_ATTR_PTR(ATTR_RAMP_RATE),
  DEV_ATTR_PTR(ATTR_RUN),
  DEV_ATTR_PTR(ATTR_STOP),
  DEV_ATTR_PTR(ATTR_HALT),
  DEV_ATTR_PTR(ATTR_RESUME),
  DEV_ATTR_PTR(ATTR_DISABLE),
  DEV_ATTR_PTR(ATTR_ENABLE),
  DEV_ATTR_PTR(ATTR_LASER_LATCH),
  DEV_ATTR_PTR(ATTR_LASER_LATCH_COOLING),
  DEV_ATTR_PTR(ATTR_POSITION),
  DEV_ATTR_PTR(ATTR_FREE),
  DEV_ATTR_PTR(ATTR_MAX_BACKTRACK),
  DEV_ATTR_PTR(ATTR_STREAMING),
  DEV_ATTR_PTR(ATTR_UNDERRUNS),
  DEV_ATTR_PTR(ATTR_STOP_REQUESTS),
  DEV_ATTR_PTR(ATTR_RAMP_AGE_MS),
  DEV_ATTR_PTR(ATTR_SDMA_CONTEXT),
  DEV_ATTR_PTR(ATTR_X_MODE),
  DEV_ATTR_PTR(ATTR_Y_MODE),
  DEV_ATTR_PTR(ATTR_X_DECAY),
  DEV_ATTR_PTR(ATTR_Y_DECAY),
  DEV_ATTR_PTR(ATTR_Z_STEP),
  DEV_ATTR_PTR(ATTR_MOTOR_LOCK),
  DEV_ATTR_PTR(ATTR_LASER_ENABLE),
  DEV_ATTR_PTR(ATTR_LASER_ON),
  DEV_ATTR_PTR(ATTR_LASER_ON_SAMPLED),
  DEV_ATTR_PTR(ATTR_LASER_PGOOD),
  DEV_ATTR_PTR(ATTR_LASER_PGOOD_SAMPLED),
  DEV_ATTR_PTR(ATTR_INTERLOCK_CIRCUIT),
  DEV_ATTR_PTR(ATTR_INTERLOCK_LATCH_RESET),
  DEV_ATTR_PTR(ATTR_BUTTON_LATCH),
  DEV_ATTR_PTR(ATTR_CHARGE_PUMP_ALIVE),
#ifdef GF_FAULT_INJECT
  &dev_attr_inject_fault.attr,
#endif
  NULL
};

const struct attribute_group cnc_attr_group = {
  .attrs = cnc_attrs
};

const struct file_operations pulsedev_fops = {
  .owner    = THIS_MODULE,
  .open     = pulsedev_open,
  .write    = pulsedev_write,
  .flock    = pulsedev_flock,
  .llseek   = pulsedev_llseek,
  .release  = pulsedev_close,
};
