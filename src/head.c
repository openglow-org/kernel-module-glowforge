// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * head.c
 *
 * I2C driver for the Glowforge head.
 *
 * Copyright 2020-2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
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

#include "head_private.h"
#include "head_format.h"
#include "head_safe.h"
#include "head_verify.h"
#include "uapi/glowforge.h"
#include "device_attr.h"

#include <linux/delay.h>

extern struct kobject *glowforge_kobj;

/** Module parameters */
extern int head_enabled;


/* Read helpers return the (non-negative) register value or a negative
 * errno. Truncating to the register width here would turn -EIO into a
 * plausible reading - and these registers include the beam detector and
 * the accelerometer flag, where a failed read must never look like a
 * strong positive. */
int head_read_i2c_byte(struct i2c_client *client, int reg)
{
  struct head_data *self = i2c_get_clientdata(client);
  int ret;
  mutex_lock(&self->lock);
  ret = i2c_smbus_read_byte_data(client, reg);
  mutex_unlock(&self->lock);
  return ret;
}


int head_read_i2c_word(struct i2c_client *client, int reg)
{
  struct head_data *self = i2c_get_clientdata(client);
  int ret;
  mutex_lock(&self->lock);
  ret = i2c_smbus_read_word_data(client, reg);
  mutex_unlock(&self->lock);
  return ret;
}


/* The SMBus calls head_write_held() makes, under the head's lock. */
static int head_io_write_byte(void *ctx, int reg, int value)
{
  return i2c_smbus_write_byte_data(ctx, reg, value);
}

static int head_io_read_byte(void *ctx, int reg)
{
  return i2c_smbus_read_byte_data(ctx, reg);
}

static int head_io_write_word(void *ctx, int reg, int value)
{
  return i2c_smbus_write_word_data(ctx, reg, value);
}

static int head_io_read_word(void *ctx, int reg)
{
  return i2c_smbus_read_word_data(ctx, reg);
}

static void head_io_pause(void *ctx, int ms)
{
  msleep(ms);
}


/* A write that needed more than one try, or never held, is logged. */
static int head_write_report(struct i2c_client *client, int reg, int value, int ret, int got)
{
  if (ret > 1)
    dev_notice_ratelimited(&client->dev, "register 0x%02x held 0x%x after %d writes",
                           reg, value, ret);
  else if (ret < 0)
    dev_warn_ratelimited(&client->dev,
                         "register 0x%02x did not hold 0x%x after %d writes (it reads %d): %d",
                         reg, value, HEAD_WRITE_TRIES, got, ret);
  return ret < 0 ? ret : 0;
}


/* A word write the head holds, under its lock, with no refusal: the
 * held helpers' own write, and the safe state's. */
static int head_write_word_locked(struct i2c_client *client, int reg, uint16_t value)
{
  const struct head_write_io io = {
    head_io_write_word, head_io_read_word, head_io_pause, client,
  };
  int got = 0;
  int ret = head_write_held(&io, reg, value, reg, 0xffff, value, &got);

  return head_write_report(client, reg, value, ret, got);
}

/* A group register's bits set or cleared, held, under the lock, with no
 * refusal. */
static int head_write_bits_locked(struct i2c_client *client, int grp, uint8_t bits, int set)
{
  const struct head_write_io io = {
    head_io_write_byte, head_io_read_byte, head_io_pause, client,
  };
  int wreg = grp | (set ? HEAD_REG_BITS_SET : HEAD_REG_BITS_CLEAR);
  int got = 0;
  int ret = head_write_held(&io, wreg, bits, grp, bits, set ? bits : 0, &got);

  return head_write_report(client, wreg, bits, ret, got);
}


int head_write_word_held(struct i2c_client *client, int reg, uint16_t value)
{
  struct head_data *self = i2c_get_clientdata(client);
  int ret;

  mutex_lock(&self->lock);
  ret = head_write_refused(self->shut_down, reg == HEAD_REG_UV_LED || reg == HEAD_REG_MSR_LASER);
  if (!ret)
    ret = head_write_word_locked(client, reg, value);
  mutex_unlock(&self->lock);
  return ret;
}


int head_write_bits_held(struct i2c_client *client, int grp, uint8_t bits, int set)
{
  struct head_data *self = i2c_get_clientdata(client);
  int ret;

  mutex_lock(&self->lock);
  ret = head_write_refused(self->shut_down, grp == HEAD_REG_RW_GRP &&
                           (bits & (HEAD_REG_RW_Z_ENABLE | HEAD_REG_RW_Z_CURRENT | HEAD_REG_RW_Z_MODE)));
  if (!ret)
    ret = head_write_bits_locked(client, grp, bits, set);
  mutex_unlock(&self->lock);
  return ret;
}


/* head_safe.h's steps; ctx is the driver data. */
static void head_op_lock(void *ctx)
{
  struct head_data *self = ctx;
  mutex_lock(&self->lock);
}

static void head_op_unlock(void *ctx)
{
  struct head_data *self = ctx;
  mutex_unlock(&self->lock);
}

static void head_op_say(void *ctx)
{
  struct head_data *self = ctx;
  dev_info(self->dev, "making safe");
}

/* Both bits are active low: set = driver disabled, low current. */
static int head_op_lens_off(void *ctx)
{
  struct head_data *self = ctx;
  int ret = head_write_bits_locked(to_i2c_client(self->dev), HEAD_REG_RW_GRP,
                                   HEAD_REG_RW_Z_ENABLE | HEAD_REG_RW_Z_CURRENT, 1);
  if (ret < 0)
    dev_err(self->dev, "cannot de-energize the lens motor: %d", ret);
  return ret;
}

static int head_op_laser_off(void *ctx)
{
  struct head_data *self = ctx;
  int ret = head_write_word_locked(to_i2c_client(self->dev), HEAD_REG_MSR_LASER, 0);
  if (ret < 0)
    dev_err(self->dev, "cannot turn off the measure laser: %d", ret);
  return ret;
}

static int head_op_uv_off(void *ctx)
{
  struct head_data *self = ctx;
  int ret = head_write_word_locked(to_i2c_client(self->dev), HEAD_REG_UV_LED, 0);
  if (ret < 0)
    dev_err(self->dev, "cannot turn off the UV LED: %d", ret);
  return ret;
}

static const struct head_safe_ops head_safe_ops = {
  .lock = head_op_lock,
  .unlock = head_op_unlock,
  .say = head_op_say,
  .lens_off = head_op_lens_off,
  .laser_off = head_op_laser_off,
  .uv_off = head_op_uv_off,
};


/**
 * Puts the head in its safe state: emitters off, lens motor de-energized.
 *
 * Runs from the dead man's switch chain, which is blocking, so the I2C writes
 * are allowed here; the head/safe attribute (every controller reap), the
 * probe, shutdown and head_remove() use it too. The head MCU keeps its
 * registers across a reset of the SoC, so an emitter a previous boot left
 * on is still on at the probe.
 *
 * Deliberately not touched: air assist, purge air, and the white LED. The
 * cooling engine owns the head fans, and airflow after an aborted cut is
 * wanted rather than stopped; the white LED is the camera lamp, owned by the
 * control daemon. Turning either off here would fight its owner.
 */
int head_make_safe(struct head_data *self)
{
  return head_safe_make(&head_safe_ops, self);
}


static int head_dms_handler(struct notifier_block *nb, unsigned long action, void *data)
{
  struct head_data *self = container_of(nb, struct head_data, dms_notifier);
  head_make_safe(self);
  return 0;
}


int head_probe(struct i2c_client *client)
{
  struct head_data *self;
  int ret = 0;
  if (!head_enabled) {
    dev_info(&client->dev, "%s: disabled, skipping", __func__);
    return 0;
  }
  dev_info(&client->dev, "%s: started", __func__);

  /* Allocate driver data */
  self = devm_kzalloc(&client->dev, sizeof(*self), GFP_KERNEL);
  if (!self)
    return -ENOMEM;

  self->dev = &client->dev;
  mutex_init(&self->lock);
  i2c_set_clientdata(client, self);

  /* Check head identity: read again when the bus drops the read
   * (head_read_held), so one dropped transaction does not leave the head
   * unbound until a reboot. A wrong ID is not read again. */
  const struct head_write_io id_io = {
    NULL, head_io_read_word, head_io_pause, client,
  };
  int head_id = head_read_held(&id_io, HEAD_REG_ID);
  if (head_id < 0) {
    dev_err(&client->dev, "head identity read failed: %d\n", head_id);
    ret = head_id;
    goto failed_head_init;
  }
  {
    unsigned int generation;

    ret = head_id_check(head_id, &generation);
    if (ret == -EOPNOTSUPP) {
      dev_err(&client->dev, "head generation %u is not supported (id 0x%04x)\n", generation, head_id);
      ret = -ENODEV;
      goto failed_head_init;
    }
    if (ret) {
      dev_err(&client->dev, "head not detected (id 0x%04x)\n", head_id);
      goto failed_head_init;
    }
    dev_info(&client->dev, "head connected: id 0x%04x, generation %u\n", head_id, generation);
  }

  /* Whatever the last boot left on (the head keeps its registers across a
   * reset of the SoC) goes off before anything else here runs. A step that
   * does not hold is named and the probe goes on. */
  head_make_safe(self);

  /* The beam detector's coefficients are left as the head's firmware sets
   * them: each firmware version has its own defaults, and they shape only
   * the head's own verdict and baseline, never the reading published as
   * beam_detect_analog. */

  /* Create sysfs attributes */
  ret = sysfs_create_group(&client->dev.kobj, &head_attr_group);
  if (ret < 0) {
    dev_err(&client->dev, "failed to register attribute group");
    goto failed_create_group;
  }

  /* Add a link in /sys/glowforge */
  ret = sysfs_create_link(glowforge_kobj, &client->dev.kobj, HEAD_GROUP_NAME);
  if (ret) {
    goto failed_create_link;
  }

  /* Add deadman switch notifier */
  self->dms_notifier.notifier_call = head_dms_handler;
  dms_notifier_chain_register(&dms_notifier_list, &self->dms_notifier);

  dev_info(&client->dev, "%s: done", __func__);
  return 0;

failed_create_link:
  sysfs_remove_group(&client->dev.kobj, &head_attr_group);
failed_create_group:
failed_head_init:
  dev_err(&client->dev, "failed to configure head");
  return ret;
}


void head_remove(struct i2c_client *client)
{
  struct head_data *self = i2c_get_clientdata(client);
  if (!head_enabled)
    return;
  dev_info(&client->dev, "%s: started", __func__);
  /* The attributes first (their removal waits out a store in flight), so
   * no write turns an emitter back on after the safe state. */
  sysfs_remove_link(glowforge_kobj, HEAD_GROUP_NAME);
  sysfs_remove_group(&client->dev.kobj, &head_attr_group);
  head_make_safe(self);
  dms_notifier_chain_unregister(&dms_notifier_list, &self->dms_notifier);
  mutex_destroy(&self->lock);
  dev_info(&client->dev, "%s: done", __func__);
  return;
}


/**
 * Halt, power-off and reboot (orderly or forced: every kernel restart runs
 * the shutdown hooks; an emergency restart and a panic run none): the head
 * marked shut down and made safe, in one hold of its lock, the mark first
 * (head_safe.h), so no write lands between them and every later emitter
 * and lens write is refused. The head keeps its registers across the reset,
 * so an emitter left on here would still be on in the next boot until the
 * probe.
 */
void head_shutdown(struct i2c_client *client)
{
  struct head_data *self = i2c_get_clientdata(client);
  if (!head_enabled || !self)
    return;
  head_safe_shutdown(&head_safe_ops, self, &self->shut_down);
}
