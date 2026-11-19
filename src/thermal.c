// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * thermal.c
 *
 * Copyright 2020-2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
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
#include "thermal_private.h"
#include "thermal.h"
#include "device_attr.h"
#include "attr_parse.h"
#include "heater_lease.h"
#include "thermal_safe.h"
#include "io.h"
#include "uapi/glowforge.h"
#include <linux/interrupt.h>
#include <linux/kdebug.h>
#include <linux/panic_notifier.h>

/* The heater's PWM period and duty scale are heater_lease.h's. */
static const ktime_t ktime_zero = {0};
static int thermal_set_heater_duty_fraction(struct thermal *self, unsigned long duty_fraction);



extern struct kobject *glowforge_kobj;
extern const struct attribute_group thermal_attr_group;

/** Module parameters */
extern int thermal_enabled;
extern unsigned int heater_lease_ms;

#pragma mark - GPIO/PWM definitions

/* The pins and the safe state's pin changes are thermal_pins.c's. */

static const struct pwm_channel_config thermal_pwm_configs[THERMAL_NUM_PWM_CHANNELS] = {
  [PWM_INTAKE]     = {"intake-pwm",     HZ_TO_PERIOD_NS(25000)},
  [PWM_EXHAUST]    = {"exhaust-pwm",    HZ_TO_PERIOD_NS(25000)},
};

static const pin_id tach_pin_ids[THERMAL_NUM_TACH_SIGNALS] = {
  [TACH_INTAKE1]    = PIN_INTAKE1_TACH,
  [TACH_INTAKE2]    = PIN_INTAKE2_TACH,
  [TACH_EXHAUST]    = PIN_EXHAUST_TACH,
};

#pragma mark - Deadman switch handler

/* The driver's steps of the heat sources' writes, the timer's edge, the
 * safe state and the teardown, in the orders thermal_safe.h holds; ctx is
 * the driver data. The heater's lock is taken from the timer's hard IRQ
 * too, so it saves and restores the interrupt state, in the driver data:
 * only its holder writes and reads the flags. */
static void thermal_op_lock(void *ctx)
{
  struct thermal *self = ctx;
  spin_lock_irqsave(&self->heater_lock, self->heater_lock_flags);
}

static void thermal_op_unlock(void *ctx)
{
  struct thermal *self = ctx;
  spin_unlock_irqrestore(&self->heater_lock, self->heater_lock_flags);
}

static void thermal_op_pins_low(void *ctx)
{
  struct thermal *self = ctx;
  io_change_pins(self->gpios, THERMAL_NUM_GPIO_PINS, thermal_safe_pin_changes);
  dev_info(self->dev, "making safe");
}

static void thermal_op_stop_timer(void *ctx)
{
  struct thermal *self = ctx;
  hrtimer_cancel(&self->heater_pwm_timer);
}

/* A value write to an output the module requested: no direction change,
 * no lock beyond the GPIO chip's own, nothing that sleeps (the panic path
 * takes it). */
static void thermal_op_heater_pin_low(void *ctx)
{
  struct thermal *self = ctx;
  gpio_set_value(self->gpios[PIN_WATER_HEATER], 0);
}

static void thermal_op_tec_pin(void *ctx, int level)
{
  struct thermal *self = ctx;
  gpio_set_value(self->gpios[PIN_TEC], level);
}

static void thermal_op_remove_attrs(void *ctx)
{
  struct thermal *self = ctx;
  sysfs_remove_link(glowforge_kobj, THERMAL_GROUP_NAME);
  sysfs_remove_group(&self->dev->kobj, &thermal_attr_group);
}

static void thermal_op_unregister_dms(void *ctx)
{
  struct thermal *self = ctx;
  dms_notifier_chain_unregister(&dms_notifier_list, &self->dms_notifier);
}

static void thermal_op_unregister_crash(void *ctx)
{
  struct thermal *self = ctx;
  atomic_notifier_chain_unregister(&panic_notifier_list, &self->panic_notifier);
  unregister_die_notifier(&self->die_notifier);
}

static void thermal_op_cancel_lapse_work(void *ctx)
{
  struct thermal *self = ctx;
  cancel_work_sync(&self->heater_lapse_work);
}

static const struct thermal_safe_ops thermal_safe_ops = {
  .lock = thermal_op_lock,
  .unlock = thermal_op_unlock,
  .pins_low = thermal_op_pins_low,
  .stop_timer = thermal_op_stop_timer,
  .heater_pin_low = thermal_op_heater_pin_low,
  .tec_pin = thermal_op_tec_pin,
  .remove_attrs = thermal_op_remove_attrs,
  .unregister_dms = thermal_op_unregister_dms,
  .unregister_crash = thermal_op_unregister_crash,
  .cancel_lapse_work = thermal_op_cancel_lapse_work,
};


/**
 * Puts the loop in its safe state: heater and TEC de-energized, their
 * leased levels first (thermal_safe.h).
 *
 * Deliberately not touched: the coolant pump and the exhaust/intake PWMs.
 * The control daemon's cooling engine owns those channels, coolant
 * circulation and airflow after an aborted cut are wanted rather than
 * stopped (the tube is hot and the workpiece may be smoldering), and a
 * pump stop/start cycle can airlock the loop. Runs from the dead man's
 * switch chain; remove and shutdown take the same steps.
 */
static void thermal_make_safe(struct thermal *self)
{
  thermal_safe_state(&thermal_safe_ops, self, &self->leases);
}


static int thermal_dms_handler(struct notifier_block *nb, unsigned long action, void *data)
{
  struct thermal *self = container_of(nb, struct thermal, dms_notifier);
  thermal_make_safe(self);
  return 0;
}


/* A panic: the heater's and the TEC's pins low (thermal_safe_panic).
 * Interrupts stay off from the panic to its reset (panic=10), so the
 * heater's timer takes no edge in that time and its lease cannot end the
 * heater; without this the pins keep their last levels until the reset. */
static int thermal_panic_handler(struct notifier_block *nb, unsigned long action, void *data)
{
  thermal_safe_panic(&thermal_safe_ops, container_of(nb, struct thermal, panic_notifier));
  return NOTIFY_DONE;
}

/* An oops, which panics on this kernel (PANIC_ON_OOPS) only once it is
 * printed, with interrupts off, for a few tenths of a second and up to
 * well over a second: the die chain's DIE_OOPS call comes after the oops
 * header and before the rest (the stepper driver's handler says how
 * long), so the heater's and the TEC's pins go low there, after the
 * stepper driver's. Taking it twice (the oops, then its panic) repeats the
 * same writes. With the panic turned off at run time the kernel goes on:
 * the heater's timer takes its next edge and the heater follows its leased
 * duty again; the TEC's pin is written only by a TEC write and its lease's
 * end, so the TEC stays off until its next write. */
static int thermal_die_handler(struct notifier_block *nb, unsigned long action, void *data)
{
  if (action == DIE_OOPS) {
    thermal_safe_panic(&thermal_safe_ops, container_of(nb, struct thermal, die_notifier));
  }
  return NOTIFY_DONE;
}


#pragma mark - Sysfs API

/** Must be called with tach spinlock held */
static inline u64 get_tach_value_ns(struct tach_channel *tach)
{
  ktime_t last_edge = ktime_sub(ktime_get(), tach->last_edge);
  u64 last_edge_ns = ktime_to_ns(last_edge);
  u64 last_period_ns = ktime_to_ns(tach->last_period);

  /* If the last edge or last recorded period was too long ago, we have stalled */
  return ((last_period_ns < MAXIMUM_TACH_PERIOD_NS && last_edge_ns < MAXIMUM_TACH_PERIOD_NS)
      ? last_period_ns : 0);
}

/* A fan duty: a read returns the duty in force, the last one the PWM took;
 * a write the PWM refuses fails with the PWM's error and leaves the duty in
 * force as it was. Two writers (the cooling engine and a controller) take
 * pwm_lock, so the duty read back is the one applied. */
#define DEFINE_PWM_ATTR(name, pwm) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    struct thermal *self = dev_get_drvdata(dev); \
    u16 duty; \
    mutex_lock(&self->pwm_lock); \
    duty = io_pwm_get_duty_cycle(&self->pwms[pwm]); \
    mutex_unlock(&self->pwm_lock); \
    return scnprintf(buf, PAGE_SIZE, "%hu\n", duty); } \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    struct thermal *self = dev_get_drvdata(dev); \
    unsigned long new_value; \
    ssize_t ret = kstrtoul(buf, 10, &new_value); \
    if (ret) { return ret; } \
    if (new_value > 65535) { return -EINVAL; } \
    mutex_lock(&self->pwm_lock); \
    ret = io_pwm_set_duty_cycle(&self->pwms[pwm], new_value); \
    mutex_unlock(&self->pwm_lock); \
    return ret ? ret : count; } \
  static DEVICE_ATTR(name, S_IRUSR|S_IWUSR, name##_show, name##_store)

/* The TEC: a write of 1 holds for the lease (heater_lease.h), as a heater
 * duty does, and the writer writes it again within the lease to keep the
 * TEC on; 0 needs no lease. The pin follows at once (thermal_tec_store).
 * Once the shutdown has begun a write of 1 fails with -ESHUTDOWN. A read
 * returns the pin's level. */
static ssize_t tec_on_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct thermal *self = dev_get_drvdata(dev);
  int on, ret = attr_parse_bit(buf, count, &on);
  if (ret) { return ret; }
  ret = thermal_tec_store(&thermal_safe_ops, self, &self->leases, on, ktime_get_ns(),
                          self->heater_lease_ms);
  return ret ? ret : count;
}

static ssize_t tec_on_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct thermal *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%d\n", (gpio_get_value(self->gpios[PIN_TEC]) != 0));
}

/* A GPIO attribute's write (the pump's alone, DEFINE_GPIO_ATTR): exactly 0
 * or 1 (attr_parse_bit) drives its pin. */
static ssize_t thermal_gpio_store(struct device *dev, int pin, const char *buf, size_t count)
{
  struct thermal *self = dev_get_drvdata(dev);
  int on;
  if (attr_parse_bit(buf, count, &on)) { return -EINVAL; }
  gpio_set_value(self->gpios[pin], on);
  return count;
}

#define DEFINE_GPIO_ATTR(name, pin) \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    return thermal_gpio_store(dev, pin, buf, count); } \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    struct thermal *self = dev_get_drvdata(dev); \
    return scnprintf(buf, PAGE_SIZE, "%d\n", (gpio_get_value(self->gpios[pin]) != 0)); } \
  static DEVICE_ATTR(name, S_IRUSR|S_IWUSR, name##_show, name##_store)

#define DEFINE_TACH_ATTR(name, tachnum) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    u64 reported_value_ns; \
    unsigned long flags; \
    struct thermal *self = dev_get_drvdata(dev); \
    struct tach_channel *tach = &self->tachs[tachnum]; \
    spin_lock_irqsave(&tach->lock, flags); \
    reported_value_ns = get_tach_value_ns(tach); \
    spin_unlock_irqrestore(&tach->lock, flags); \
    return scnprintf(buf, PAGE_SIZE, "%llu\n", reported_value_ns); } \
  static DEVICE_ATTR(name, S_IRUSR, name##_show, NULL)

static ssize_t heater_pwm_show(struct device *dev, struct device_attribute *attr, char *buf) {
  struct thermal *self = dev_get_drvdata(dev);
  return scnprintf(buf, PAGE_SIZE, "%hu\n", self->leases.heater_duty);
}

/* A write above zero holds for the lease; the writer writes it again
 * within the lease to keep the heater on (heater_lease.h). */
static ssize_t heater_pwm_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) {
  struct thermal *self = dev_get_drvdata(dev);
  unsigned long new_value;
  ssize_t ret = kstrtoul(buf, 10, &new_value);
  if (ret) { return ret; }
  /* A value over the duty's full scale is refused and renews nothing. */
  if (thermal_set_heater_duty_fraction(self, new_value) < 0) { return -EINVAL; }
  return count;
}

/* Leases that ran out with the heater on since the module loaded. */
static ssize_t heater_lapses_show(struct device *dev, struct device_attribute *attr, char *buf) {
  struct thermal *self = dev_get_drvdata(dev);
  unsigned long flags;
  u32 lapses;
  spin_lock_irqsave(&self->heater_lock, flags);
  lapses = self->leases.heater_lapses;
  spin_unlock_irqrestore(&self->heater_lock, flags);
  return scnprintf(buf, PAGE_SIZE, "%u\n", lapses);
}

/* Leases that ran out with the TEC on since the module loaded. */
static ssize_t tec_lapses_show(struct device *dev, struct device_attribute *attr, char *buf) {
  struct thermal *self = dev_get_drvdata(dev);
  unsigned long flags;
  u32 lapses;
  spin_lock_irqsave(&self->heater_lock, flags);
  lapses = self->leases.tec_lapses;
  spin_unlock_irqrestore(&self->heater_lock, flags);
  return scnprintf(buf, PAGE_SIZE, "%u\n", lapses);
}

DEFINE_PWM_ATTR(ATTR_INTAKE_PWM,     PWM_INTAKE);
DEFINE_PWM_ATTR(ATTR_EXHAUST_PWM,    PWM_EXHAUST);
static DEVICE_ATTR(heater_pwm, S_IRUSR|S_IWUSR, heater_pwm_show, heater_pwm_store);
static DEVICE_ATTR(heater_lapses, S_IRUSR, heater_lapses_show, NULL);
DEFINE_GPIO_ATTR(ATTR_WATER_PUMP_ON, PIN_WATER_PUMP);
static DEVICE_ATTR(tec_on, S_IRUSR|S_IWUSR, tec_on_show, tec_on_store);
static DEVICE_ATTR(tec_lapses, S_IRUSR, tec_lapses_show, NULL);
DEFINE_TACH_ATTR(ATTR_INTAKE1_TACH,  TACH_INTAKE1);
DEFINE_TACH_ATTR(ATTR_INTAKE2_TACH,  TACH_INTAKE2);
DEFINE_TACH_ATTR(ATTR_EXHAUST_TACH,  TACH_EXHAUST);

static struct attribute *thermal_attrs[] = {
  DEV_ATTR_PTR(ATTR_INTAKE_PWM),
  DEV_ATTR_PTR(ATTR_EXHAUST_PWM),
  DEV_ATTR_PTR(ATTR_HEATER_PWM),
  DEV_ATTR_PTR(ATTR_HEATER_LAPSES),
  DEV_ATTR_PTR(ATTR_WATER_PUMP_ON),
  DEV_ATTR_PTR(ATTR_TEC_ON),
  DEV_ATTR_PTR(ATTR_TEC_LAPSES),
  DEV_ATTR_PTR(ATTR_INTAKE1_TACH),
  DEV_ATTR_PTR(ATTR_INTAKE2_TACH),
  DEV_ATTR_PTR(ATTR_EXHAUST_TACH),
  NULL
};

const struct attribute_group thermal_attr_group = {
  .attrs = thermal_attrs
};



#pragma mark - Interrupt handlers

/**
 * IRQ handler called on every rising edge of fan tach signals.
 */
static irqreturn_t tach_irq_handler(int irq, void *dev_id)
{
  struct tach_channel *tach = (struct tach_channel *)dev_id;
  ktime_t now = ktime_get();

  /* The reader (tach attribute show, irqsave) and this handler share
   * two 64-bit fields; unlocked writes tear on a 32-bit machine. */
  spin_lock(&tach->lock);
  tach->last_period = ktime_sub(now, tach->last_edge);
  tach->last_edge = now;
  spin_unlock(&tach->lock);

  return IRQ_HANDLED;
}



#pragma mark - Probe/remove

/**
 * Teardown tachs, unregistering IRQs. Idempotent: frees only the IRQs
 * that were actually requested and marks them freed.
 */
static void thermal_teardown_tachs(struct thermal *self)
{
  int tach_num;
  for (tach_num = 0; tach_num < THERMAL_NUM_TACH_SIGNALS; tach_num++) {
    if (self->tachs[tach_num].irq_num >= 0) {
      struct tach_channel *tach = &self->tachs[tach_num];
      disable_irq(tach->irq_num);
      free_irq(tach->irq_num, (void *)tach);
      tach->irq_num = -1;
    }
  }
}

/**
 * Initialize tach structures, setting interrupt handlers. Cleans up
 * after itself on failure: no live handler is ever left registered
 * against the (devm-freed on probe failure) driver data, and irq_num
 * only records IRQs that were actually requested.
 */
static int thermal_init_tachs(struct thermal *self)
{
  int tach_num;
  /* init tachs struct to safe values */
  for (tach_num = 0; tach_num < THERMAL_NUM_TACH_SIGNALS; tach_num++) {
    self->tachs[tach_num].irq_num = -1;
    spin_lock_init(&self->tachs[tach_num].lock);
  }
  /* allocate interrupts */
  for (tach_num = 0; tach_num < THERMAL_NUM_TACH_SIGNALS; tach_num++) {
    int pin_id = tach_pin_ids[tach_num];
    int gpio = self->gpios[pin_id];
    int irq_num = gpio_to_irq(gpio);
    struct tach_channel *tach = &self->tachs[tach_num];
    int ret;
    const struct pin_config *pin = &thermal_pin_configs[pin_id];

    tach->last_period = ktime_set(0,0);

    if (unlikely(irq_num < 0)) {
      pr_err("no IRQ for GPIO pin \"%s\": %d\n", pin->name, irq_num);
      thermal_teardown_tachs(self);
      return -ENOENT;
    }

    ret = request_irq(irq_num, tach_irq_handler,
        IRQF_TRIGGER_RISING, pin->name, (void*)tach);
    if (unlikely(ret < 0)) {
      pr_err("request_irq(%d) failed: %d\n", irq_num, ret);
      thermal_teardown_tachs(self);
      return -ENOENT;
    }
    /* Recorded only after the request succeeded, so teardown never
     * frees a never-requested IRQ. */
    tach->irq_num = irq_num;
  }

  return 0;
}



#pragma mark - Heater PWM

/* Names a lapsed lease, the heater's or the TEC's, out of the timer's
 * hard IRQ. */
static void heater_lapse_work_fn(struct work_struct *work)
{
  struct thermal *self = container_of(work, struct thermal, heater_lapse_work);
  unsigned long flags;
  u32 lapses, tec_lapses;
  spin_lock_irqsave(&self->heater_lock, flags);
  lapses = self->leases.heater_lapses;
  tec_lapses = self->leases.tec_lapses;
  spin_unlock_irqrestore(&self->heater_lock, flags);
  if (lapses != self->heater_lapses_said) {
    self->heater_lapses_said = lapses;
    dev_warn(self->dev, "heater: no write within its %u ms lease; heater off (lapse %u)",
             self->heater_lease_ms, lapses);
  }
  if (tec_lapses != self->tec_lapses_said) {
    self->tec_lapses_said = tec_lapses;
    dev_warn(self->dev, "TEC: no write within its %u ms lease; TEC off (lapse %u)",
             self->heater_lease_ms, tec_lapses);
  }
}


/* Called from hard interrupt context. Every edge looks at the heater's
 * lease first, so a heater nobody writes again goes off within one PWM
 * period of its end, and at the TEC's, so a TEC nobody writes again goes
 * off within one period of its end too (thermal_lease_edge). */
static enum hrtimer_restart heater_pwm_timer_cb(struct hrtimer *timer)
{
  struct thermal *self = container_of(timer, struct thermal, heater_pwm_timer);
  int gpio = self->gpios[PIN_WATER_HEATER];
  int level_now = gpio_get_value(gpio);
  int new_gpio_level;
  long long next_ns;
  s64 now_ns = ktime_get_ns();

  if (thermal_lease_edge(&thermal_safe_ops, self, &self->leases, now_ns, level_now,
                         &new_gpio_level, &next_ns)) {
    schedule_work(&self->heater_lapse_work);
  }
  gpio_set_value(gpio, new_gpio_level);
  hrtimer_forward_now(timer, ns_to_ktime(next_ns));
  return HRTIMER_RESTART;
}


/* Process context only (the sysfs write, the safe state, probe). The
 * output follows on the next timer callback. A duty above zero starts a
 * new lease; a value over the duty's full scale is refused (negative) and
 * changes nothing (heater_lease_store). */
static int thermal_set_heater_duty_fraction(struct thermal *self, unsigned long duty_fraction)
{
  return thermal_heater_store(&thermal_safe_ops, self, &self->leases, duty_fraction,
                              ktime_get_ns(), self->heater_lease_ms);
}



#pragma mark -

int thermal_probe(struct platform_device *pdev)
{
  struct thermal *self;
  unsigned int lease_asked;
  int ret = 0;
  if (!thermal_enabled) { dev_info(&pdev->dev, "%s: disabled, skipping", __func__); return 0; }
  dev_info(&pdev->dev, "%s: started", __func__);

  /* Allocate driver data */
  self = devm_kzalloc(&pdev->dev, sizeof(*self), GFP_KERNEL);
  if (!self) {
    return -ENOMEM;
  }
  self->dev = &pdev->dev;
  platform_set_drvdata(pdev, self);

  spin_lock_init(&self->heater_lock);
  mutex_init(&self->pwm_lock);
  INIT_WORK(&self->heater_lapse_work, heater_lapse_work_fn);
  lease_asked = READ_ONCE(heater_lease_ms);
  /* The parameter reads back as the lease in use. */
  self->heater_lease_ms = heater_lease_ms_take(&heater_lease_ms);
  if (self->heater_lease_ms != lease_asked) {
    dev_warn(&pdev->dev, "heater_lease_ms=%u is out of range; the lease is %u ms",
             lease_asked, self->heater_lease_ms);
  }
  hrtimer_init(&self->heater_pwm_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
  self->heater_pwm_timer.function = heater_pwm_timer_cb;

  /* Set up GPIOs */
  ret = io_init_gpios(pdev->dev.of_node, thermal_pin_configs, self->gpios, THERMAL_NUM_GPIO_PINS);
  if (ret) {
    goto failed_io_init;
  }

  /* Set up PWMs */
  ret = io_init_pwms(&pdev->dev, thermal_pwm_configs, self->pwms, THERMAL_NUM_PWM_CHANNELS);
  if (ret) {
    goto failed_pwm_init;
  }

  /* Set up tach interrupts */
  ret = thermal_init_tachs(self);
  if (ret) {
    goto failed_tach_init;
  }

  /* Create sysfs attributes */
  ret = sysfs_create_group(&pdev->dev.kobj, &thermal_attr_group);
  if (ret < 0) {
    dev_err(&pdev->dev, "failed to register attribute group");
    goto failed_create_group;
  }

  /* Add a link in /sys/glowforge */
  ret = sysfs_create_link(glowforge_kobj, &pdev->dev.kobj, THERMAL_GROUP_NAME);
  if (ret) {
    goto failed_create_link;
  }

  /* Add deadman switch notifier */
  self->dms_notifier.notifier_call = thermal_dms_handler;
  dms_notifier_chain_register(&dms_notifier_list, &self->dms_notifier);

  /* And the panic and oops ones, below the stepper driver's (priority 0):
   * FIRE and the engine are parked first, then the heat sources. */
  self->panic_notifier.notifier_call = thermal_panic_handler;
  self->panic_notifier.priority = -1;
  atomic_notifier_chain_register(&panic_notifier_list, &self->panic_notifier);
  self->die_notifier.notifier_call = thermal_die_handler;
  self->die_notifier.priority = -1;
  register_die_notifier(&self->die_notifier);

  /* Set heater off, call timer immediately */
  thermal_set_heater_duty_fraction(self, 0);
  hrtimer_start(&self->heater_pwm_timer, ktime_zero, HRTIMER_MODE_REL);

  dev_info(&pdev->dev, "%s: done", __func__);
  return 0;

failed_create_link:
  sysfs_remove_group(&pdev->dev.kobj, &thermal_attr_group);
failed_create_group:
  thermal_teardown_tachs(self);
failed_tach_init:
  io_release_pwms(self->pwms, THERMAL_NUM_PWM_CHANNELS);
failed_pwm_init:
  io_release_gpios(self->gpios, THERMAL_NUM_GPIO_PINS);
failed_io_init:
  return ret;
}


void thermal_remove(struct platform_device *pdev)
{
  struct thermal *self = platform_get_drvdata(pdev);
  if (!thermal_enabled) { return; }
  dev_info(&pdev->dev, "%s: started", __func__);
  /* The attributes go first, so no write can turn the heater on again
   * between the safe state and the timer's end; the pin is driven low once
   * the timer has stopped, whatever its last edge was (thermal_safe.h). */
  thermal_safe_remove(&thermal_safe_ops, self, &self->leases);
  io_release_pwms(self->pwms, THERMAL_NUM_PWM_CHANNELS);
  thermal_teardown_tachs(self);
  io_release_gpios(self->gpios, THERMAL_NUM_GPIO_PINS);
  dev_info(&pdev->dev, "%s: done", __func__);
  return;
}


/**
 * Halt, power-off and reboot: the heater and the TEC go off. The leases
 * live in the heater's timer, and timers stop with the system, so a pin
 * would otherwise keep its last level; with the timer stopped here the
 * heater stays off. The device stays bound, so its attributes stay, and
 * after a forced reboot or halt the cooling engine may still be writing
 * the TEC: the shutdown marks the leases stopped first, so a TEC write of
 * 1 after it is refused, then takes the safe state and stops the heater
 * (thermal_safe.h). The notifiers and the pins are left as they are. The
 * pump and the fans are not touched.
 */
void thermal_shutdown(struct platform_device *pdev)
{
  struct thermal *self = platform_get_drvdata(pdev);
  if (!thermal_enabled || !self) { return; }
  dev_info(&pdev->dev, "%s: started", __func__);
  thermal_safe_shutdown(&thermal_safe_ops, self, &self->leases);
  dev_info(&pdev->dev, "%s: done", __func__);
}
