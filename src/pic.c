// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * pic.c
 *
 * SPI driver for the PIC that acts as an analog I/O controller.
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

#include "pic_private.h"
#include "pic_user_reply.h"
#include "attr_parse.h"
#include "pic_sampler_policy.h"
#include "uapi/glowforge.h"
#include "notifiers.h"
#include <linux/delay.h>
#include <linux/lockdep.h>
#include <linux/workqueue.h>

extern struct kobject *glowforge_kobj;

/** Module parameters */
extern int pic_enabled;
extern unsigned int pic_settle_us;

/**
 * If 1, verify that each write to a register succeeded by reading back
 * the value.
 */
#define VERIFY_WRITES 1

/**
 * Microseconds the PIC needs to settle between words (the controller's
 * inter-word wait states, spi_transfer.word_delay) and after the last word
 * before the chip select changes (spi_transfer.delay).
 */
#define TRANSFER_DELAY_USECS  2

/**
 * One SPI transaction with the PIC, under a defined CPU load. A read
 * returns the PIC's last conversion of that channel, at most one loop of
 * its free-running sampler old (about 0.35 ms, 25 us a channel), and that
 * conversion's count depends on the SoC's load at the moment it was made:
 * the PIC converts against its own supply while the sensor dividers hang on
 * the board's reference, and the CPU's idle-to-busy step moves the supply
 * by about a percent (6 counts on the coolant thermistors, both regimes
 * tight). A reader that wakes and reads at once gets an idle-regime value;
 * one that has been busy gets the other. So every transaction is preceded
 * by pic_settle_us of the CPU kept busy, longer than one sampler loop, and
 * the value read was converted under the same load whoever the caller is
 * and whatever it was doing. Zero turns it off.
 *
 * The bus's xfer (pic_bus.h): reached only through pic_bus_transfer, which
 * refuses it once the bus is closed and takes the outputs its frames carry.
 */
static int pic_spi_xfer(void *ctx, const void *tx, void *rx, size_t len)
{
  struct spi_device *spi = ctx;
  struct spi_transfer x = {0};
  unsigned int settle = READ_ONCE(pic_settle_us);

  x.tx_buf = tx;
  x.rx_buf = rx;
  x.len = len;
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
  while (settle) {
    unsigned int step = settle > 50 ? 50 : settle;
    udelay(step);
    settle -= step;
  }
  return spi_sync_transfer(spi, &x, 1);
}

static void pic_bus_op_lock(void *ctx)
{
  struct pic *self = spi_get_drvdata(ctx);

  mutex_lock(&self->lock);
}

static void pic_bus_op_unlock(void *ctx)
{
  struct pic *self = spi_get_drvdata(ctx);

  mutex_unlock(&self->lock);
}

static int pic_bus_op_restore(void *ctx);
static int pic_bus_op_zero(void *ctx);

static const struct pic_bus_ops pic_bus_ops = {
  .lock = pic_bus_op_lock,
  .unlock = pic_bus_op_unlock,
  .xfer = pic_spi_xfer,
  .restore = pic_bus_op_restore,
  .pre_close = pic_bus_op_zero,
};

/* One transfer, under the lock, by the bus's rules (pic_bus_transfer):
 * refused with -ESHUTDOWN once the bus is closed (pic_shutdown), and its
 * output writes kept for a recovery to write again. */
static int pic_transfer(struct pic *self, struct spi_device *spi, const void *tx, void *rx, size_t len)
{
  lockdep_assert_held(&self->lock);
  return pic_bus_transfer(&self->bus, &pic_bus_ops, spi, tx, rx, len);
}

/**
 * Set of initial values to at initialization time.
 */
static const struct pic_transaction initial_values[] = {
  { REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_X), 33 },
  { REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_Y), 5 }
};


/* A single register's read, with register 0 read in the same transfer
 * (pic_frame_single_read): the reply's frames into @rx, the latched ID
 * into *@id (pic_bus_id, in the same hold of the lock), and the transfer's
 * result. */
static int pic_read_frames(struct spi_device *spi, enum pic_register reg,
                           struct pic_transaction rx[PIC_SINGLE_READ_FRAMES], pic_value *id)
{
  struct pic *self = spi_get_drvdata(spi);
  const size_t len = PIC_SINGLE_READ_FRAMES * sizeof(struct pic_transaction);
  int status;

  mutex_lock(&self->lock);
  pic_frame_single_read(self->txbuf, reg);
  status = pic_transfer(self, spi, self->txbuf, self->rxbuf, len);
  memcpy(rx, self->rxbuf, len);
  *id = pic_bus_id(&self->bus);
  mutex_unlock(&self->lock);
  return status;
}


/* The register's value, or a negative errno: -EIO when register 0 did not
 * read the PIC's latched ID, which is how a dead or reset PIC answers. */
int pic_read_one_register(struct spi_device *spi, enum pic_register reg)
{
  struct pic_transaction rx[PIC_SINGLE_READ_FRAMES];
  pic_value id;
  int status = pic_read_frames(spi, reg, rx, &id);

  return pic_single_read_result(rx, status, id);
}


/* The PIC's latched ID word (0: none latched). */
pic_value pic_id(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  pic_value id;

  mutex_lock(&self->lock);
  id = pic_bus_id(&self->bus);
  mutex_unlock(&self->lock);
  return id;
}


int pic_write_one_register(struct spi_device *spi, enum pic_register reg, pic_value new_value)
{
  struct pic *self = spi_get_drvdata(spi);
  size_t len = sizeof(struct pic_transaction);
  void *rx = NULL;
  int ret;

#if VERIFY_WRITES
  len *= 2;
  rx = self->rxbuf;
#endif

  mutex_lock(&self->lock);
#if VERIFY_WRITES
  pic_frame_verified_write(self->txbuf, reg, &new_value, 1);
#else
  pic_frame_write(&self->txbuf[0], reg, new_value);
#endif
  ret = pic_transfer(self, spi, self->txbuf, rx, len);

#if VERIFY_WRITES
  if (ret == 0) {
    if (new_value == self->rxbuf[1].value) {
      ret = 0;
    } else {
      dev_err(&spi->dev, "attempted to write value %d to register %d but read back %d", new_value, reg, self->rxbuf[1].value);
      ret = -EIO;
    }
  }
#endif
  mutex_unlock(&self->lock);
  return ret;
}


int pic_read_register_range(struct spi_device *spi, enum pic_register first_reg, enum pic_register last_reg, char *buf)
{
  struct pic *self = spi_get_drvdata(spi);
  size_t len;
  int ret;
  int num_regs;
  int i;
  pic_value *bptr = (pic_value *)buf;

  if (first_reg > last_reg) {
    return -EINVAL;
  }

  num_regs = last_reg-first_reg+1;
  len = sizeof(struct pic_transaction)*num_regs;

  mutex_lock(&self->lock);
  pic_frame_read_range(self->txbuf, first_reg, num_regs);
  ret = pic_transfer(self, spi, self->txbuf, self->rxbuf, len);
  if (ret == 0) {
    for (i = 0; i < num_regs; i++) {
      *bptr++ = self->rxbuf[i].value;
    }
  }
  mutex_unlock(&self->lock);
  return (ret == 0) ? num_regs*sizeof(pic_value) : ret;
}


/* Under the lock: a write of @num_regs registers from @first_reg up with
 * @values (not the transfer buffer), read back. 0, or a negative errno:
 * -EIO when a register reads back another value. */
static int pic_write_range_locked(struct pic *self, struct spi_device *spi, enum pic_register first_reg,
                                  int num_regs, const pic_value *values)
{
  size_t len = sizeof(struct pic_transaction)*num_regs;
  void *rx = NULL;
  int ret;
  int i;

#if VERIFY_WRITES
  len *= 2;
  rx = self->rxbuf;
#endif

#if VERIFY_WRITES
  pic_frame_verified_write(self->txbuf, first_reg, values, num_regs);
#else
  for (i = 0; i < num_regs; i++) {
    pic_frame_write(&self->txbuf[i], first_reg+i, values[i]);
  }
#endif
  ret = pic_transfer(self, spi, self->txbuf, rx, len);
#if VERIFY_WRITES
  if (ret == 0) {
    for (i = 0; i < num_regs; i++) {
      pic_value expected = values[i];
      pic_value actual = self->rxbuf[num_regs+i].value;
      if (actual != expected) {
        dev_err(&spi->dev, "attempted to write value %d to register %d but read back %d", expected, first_reg+i, actual);
        ret = -EIO;
        break;
      }
    }
  }
#endif
  return ret;
}


int pic_write_register_range(struct spi_device *spi, enum pic_register first_reg, enum pic_register last_reg, const char *buf, size_t count)
{
  struct pic *self = spi_get_drvdata(spi);
  int ret;
  int num_regs;

  if (first_reg > last_reg) {
    return -EINVAL;
  }

  num_regs = last_reg-first_reg+1;
  if (count != num_regs*sizeof(pic_value)) {
    dev_err(&spi->dev, "%d bytes required to write %d registers, but received %d", num_regs*sizeof(pic_value), num_regs, count);
    return -EINVAL;
  }
  /* Every output is a 10-bit DAC or PWM value: the one limit, whatever
   * writes the range (attr_parse.h). */
  ret = attr_levels_errno((const pic_value *)buf, num_regs);
  if (ret) {
    return ret;
  }

  mutex_lock(&self->lock);
  ret = pic_write_range_locked(self, spi, first_reg, num_regs, (const pic_value *)buf);
  mutex_unlock(&self->lock);
  return (ret == 0) ? count : ret;
}


/* Under the lock: every output written again with the value last sent to
 * it (the bus's outputs), read back. 0, or a negative errno. */
static int pic_restore_locked(struct pic *self, struct spi_device *spi)
{
  pic_value values[PIC_NUM_OUTPUT_REGISTERS];

  pic_bus_outputs(&self->bus, values);
  return pic_write_range_locked(self, spi, PIC_FIRST_OUTPUT_REGISTER, PIC_NUM_OUTPUT_REGISTERS, values);
}

/* The bus's restore (pic_bus_recover), under the lock. */
static int pic_bus_op_restore(void *ctx)
{
  return pic_restore_locked(spi_get_drvdata(ctx), ctx);
}

/* The bus's pre-close (pic_bus_close), under the lock while the bus is
 * still open: every output written zero (the stepper current DACs, the lid
 * lamp, the button LEDs), read back. */
static int pic_bus_op_zero(void *ctx)
{
  static const pic_value zeros[PIC_NUM_OUTPUT_REGISTERS] = {0};

  return pic_write_range_locked(spi_get_drvdata(ctx), ctx, PIC_FIRST_OUTPUT_REGISTER,
                                PIC_NUM_OUTPUT_REGISTERS, zeros);
}


/* Every output written again with the value last sent to it, as the
 * sampler does once a PIC that stopped answering answers again (a reset of
 * its own clears them). 0, or a negative errno, logged. */
int pic_restore_outputs(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  int ret;

  mutex_lock(&self->lock);
  ret = pic_restore_locked(self, spi);
  mutex_unlock(&self->lock);
  if (ret < 0) {
    dev_warn(&spi->dev, "outputs not written again (%d)", ret);
  }
  return ret;
}


/* A recovery (pic_bus_recover): the resync, in the transfer buffers, and,
 * once the ID reads, every output written again, under one hold of the
 * lock. Returns the padding bytes sent (0: it was in step), or a negative
 * errno; outputs that were not written again are logged. */
int pic_recover(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  int restored;
  int pads = pic_bus_recover(&self->bus, &pic_bus_ops, spi, (uint8_t *)self->txbuf,
                             (uint8_t *)self->rxbuf, &restored);

  if (restored < 0) {
    dev_warn(&spi->dev, "outputs not written again after the resync (%d)", restored);
  }
  return pads;
}


/* The reply to the last raw or hex write (pic_write_data), not whatever
 * transfer ran last. */
int pic_copy_last_read_data(struct spi_device *spi, void *buf)
{
  struct pic *self = spi_get_drvdata(spi);
  int ret;
  mutex_lock(&self->lock);
  ret = pic_user_reply_copy(buf, self->user_rx, self->user_rx_size);
  mutex_unlock(&self->lock);
  return ret;
}


int pic_write_data(struct spi_device *spi, const void *buf, size_t count)
{
  struct pic *self = spi_get_drvdata(spi);
  int ret;

  if (count % sizeof(struct pic_transaction) != 0) { return -EINVAL; }
  if (count > MAX_REGISTERS_PER_TRANSFER*sizeof(struct pic_transaction)) { return -E2BIG; }

  mutex_lock(&self->lock);
  memcpy(self->txbuf, buf, count);
  ret = pic_transfer(self, spi, self->txbuf, self->rxbuf, count);
  pic_user_reply_take(self->user_rx, &self->user_rx_size, self->rxbuf, count, ret);
  mutex_unlock(&self->lock);
  return ret;
}


/* Deadman switch trip notification */
static void pic_make_safe(struct spi_device *spi)
{
  /* Every output zero, written once more if the first write does not take;
   * then an info line, below the boot's console level, or an error line
   * naming a zero that took on neither write. */
  static pic_value zeros[PIC_NUM_OUTPUT_REGISTERS] = {0};
  int ret = pic_write_register_range(spi, PIC_FIRST_OUTPUT_REGISTER, PIC_LAST_OUTPUT_REGISTER, (char *)zeros, sizeof(zeros));
  if (ret < 0) {
    ret = pic_write_register_range(spi, PIC_FIRST_OUTPUT_REGISTER, PIC_LAST_OUTPUT_REGISTER, (char *)zeros, sizeof(zeros));
  }
  if (ret < 0) {
    dev_err(&spi->dev, "making safe: the outputs did not take zero: %d", ret);
  } else {
    dev_info(&spi->dev, "making safe");
  }
}


static int pic_dms_handler(struct notifier_block *nb, unsigned long action, void *data)
{
  struct pic *self = container_of(nb, struct pic, dms_notifier);
  struct spi_device *spi = to_spi_device(self->dev);
  pic_make_safe(spi);
  return 0;
}


int pic_probe(struct spi_device *spi)
{
  struct pic *self;
  int ret;
  if (!pic_enabled) { dev_info(&spi->dev, "%s: disabled, skipping", __func__); return 0; }
  dev_info(&spi->dev, "%s: started", __func__);
  /* The settle before every transaction, held before the first one
   * (pic_settle_take), as every write of the parameter is
   * (pic_settle_set): a value past the bound would stall every PIC reader
   * with the bus lock held. */
  pic_settle_take(&pic_settle_us);
  dev_info(&spi->dev, "SPI bus %hd, cs %hhd, %d Hz, %d bits/word, mode 0x%hx",
    spi->controller->bus_num,
    spi_get_chipselect(spi, 0),
    spi->max_speed_hz,
    spi->bits_per_word,
    spi->mode);

  /* Allocate driver data */
  self = devm_kzalloc(&spi->dev, sizeof(*self), GFP_KERNEL);
  if (!self) {
    return -ENOMEM;
  }
  self->txbuf = devm_kmalloc(&spi->dev, TX_RX_BUF_SIZE, GFP_KERNEL|GFP_DMA);
  if (!self->txbuf) {
    return -ENOMEM;
  }
  /* Set rxbuf to point to the second half of the buffer */
  self->rxbuf = &(self->txbuf[PIC_NUM_REGISTERS*2]);
  self->dev = &spi->dev;
  mutex_init(&self->lock);
  /* The outputs as the probe leaves them, which a recovery writes again:
   * the initial stepper currents, and each LED off until it is written. */
  pic_bus_init(&self->bus, initial_values, sizeof(initial_values));
  spi_set_drvdata(spi, self);
  pic_sampler_init(spi);

  /* Detect the device: register 0, read in both frames of one transfer,
   * must show the PIC's ID word (pic_frame_id_of: the high byte 0x4d, the
   * low byte its firmware build's), which is latched here
   * (pic_bus_id_latch): from then on a reply counts only with that word.
   * The frames are read here, not through pic_read_one_register, so a
   * word that is not an ID is named in the log. A PIC that keeps its power
   * across a warm reboot can be out of step from a transfer the reset cut;
   * without the ID the PIC is resynchronized (pic_recover), which latches
   * the word it brings back in step, and only a PIC that does not come
   * back fails the probe. */
  {
    struct pic_transaction rx[PIC_SINGLE_READ_FRAMES];
    pic_value id;

    ret = pic_read_frames(spi, PIC_REG_DUMMY, rx, &id);
    if (ret < 0) {
      dev_err(&spi->dev, "failed to communicate with device, error %d", ret);
      goto failed_pic_detect;
    }
    mutex_lock(&self->lock);
    id = pic_bus_id_latch(&self->bus, rx[0].value, rx[1].value);
    mutex_unlock(&self->lock);
    if (!id) {
      dev_warn(&spi->dev, "no ID: returned %04hx then %04hx; resynchronizing",
               rx[0].value, rx[1].value);
      ret = pic_recover(spi);
      if (ret < 0) {
        dev_err(&spi->dev, "failed to detect device: no ID after a resync (%d)", ret);
        ret = -ENODEV;
        goto failed_pic_detect;
      }
      dev_warn(&spi->dev, "back in step after %d padding byte(s)", ret);
    }
    dev_info(&spi->dev, "found device, ID=%04hx", pic_id(spi));
  }

  /* Register the LED devices */
  ret = pic_register_leds(spi);
  if (ret < 0) {
    dev_err(&spi->dev, "failed to register LEDs");
    goto failed_register_leds;
  }

  /* Create sysfs attributes */
  ret = sysfs_create_group(&spi->dev.kobj, &pic_attr_group);
  if (ret < 0) {
    dev_err(&spi->dev, "failed to register attribute group");
    goto failed_create_group;
  }

  /* Add a link in /sys/glowforge */
  ret = sysfs_create_link(glowforge_kobj, &spi->dev.kobj, PIC_GROUP_NAME);
  if (ret) {
    goto failed_create_link;
  }

  /* Add deadman switch notifier */
  self->dms_notifier.notifier_call = pic_dms_handler;
  dms_notifier_chain_register(&dms_notifier_list, &self->dms_notifier);

  /* Set initial values: written once more if the first write fails, and
   * named in the log if neither lands; the probe goes on. */
  ret = pic_write_data(spi, initial_values, sizeof(initial_values));
  if (ret < 0) {
    ret = pic_write_data(spi, initial_values, sizeof(initial_values));
  }
  if (ret < 0) {
    dev_err(&spi->dev, "the initial stepper currents were not written: %d", ret);
  }

  /* The sampler starts last, so no error path follows it; without it the
   * means and snapshot attributes refuse and everything else still works. */
  pic_sampler_start(spi);

  dev_info(&spi->dev, "%s: done", __func__);
  return 0;

failed_create_link:
  sysfs_remove_group(&spi->dev.kobj, &pic_attr_group);
failed_create_group:
  pic_unregister_leds(spi);
failed_register_leds:
failed_pic_detect:
  mutex_destroy(&self->lock);
  return ret;
}


void pic_remove(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  if (!pic_enabled) { return; }
  dev_info(&spi->dev, "%s: started", __func__);
  /* Every writer of an output goes first: the attributes (their removal
   * waits out a store in flight), the LEDs (their unregister waits out a
   * brightness write), the sampler (its recovery writes the outputs
   * again). Only then the outputs go to zero, so nothing turns one back
   * on after it. */
  sysfs_remove_link(glowforge_kobj, PIC_GROUP_NAME);
  sysfs_remove_group(&spi->dev.kobj, &pic_attr_group);
  pic_unregister_leds(spi);
  pic_sampler_stop(spi);
  pic_make_safe(spi);
  dms_notifier_chain_unregister(&dms_notifier_list, &self->dms_notifier);
  mutex_destroy(&self->lock);
  dev_info(&spi->dev, "%s: done", __func__);
  return;
}


/* pic_close's steps (pic_bus.h); ctx is the spi_device. */
static void pic_close_op_stop_sampler(void *ctx)
{
  pic_sampler_stop(ctx);
}

/* The outputs written zero and the bus closed, in one hold of the lock
 * (pic_bus_close with pic_bus_op_zero). The stepper driver's reboot
 * notifier has stopped the engine before any shutdown hook runs, so the
 * current DACs go to zero with nothing stepping, whichever driver shuts
 * down first. A zero that does not take is logged; the bus is closed
 * either way. */
static void pic_close_op_close_bus(void *ctx)
{
  struct pic *self = spi_get_drvdata(ctx);
  int ret = pic_bus_close(&self->bus, &pic_bus_ops, ctx);

  if (ret < 0) {
    dev_err(&((struct spi_device *)ctx)->dev, "shutdown: the outputs did not take zero: %d", ret);
  }
}

static void pic_close_op_flush_leds(void *ctx)
{
  struct pic *self = spi_get_drvdata(ctx);

  if (self->led_wq) {
    flush_workqueue(self->led_wq);
  }
}

static const struct pic_close_ops pic_close_ops = {
  .stop_sampler = pic_close_op_stop_sampler,
  .close_bus = pic_close_op_close_bus,
  .flush_leds = pic_close_op_flush_leds,
};


/**
 * Halt, power-off and reboot (an orderly reboot and reboot -f alike; an
 * emergency restart runs no shutdown): the sampler stops, the outputs go
 * to zero and the bus closes, so the reset that follows cannot cut a PIC
 * transfer (pic_close). The PIC keeps its power across a warm reboot, and
 * one cut part way through a transaction stays out of step with the SoC;
 * it keeps its outputs too, so the lid lamp and the button LEDs are dark
 * from here to the next probe. The device stays bound.
 */
void pic_shutdown(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);

  if (!pic_enabled || !self) { return; }
  dev_info(&spi->dev, "%s: started", __func__);
  pic_close(&pic_close_ops, spi);
  dev_info(&spi->dev, "%s: done", __func__);
}
