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
#include "uapi/glowforge.h"
#include "notifiers.h"
#include <linux/delay.h>
#include <linux/lockdep.h>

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
 * If 1, check the presence of the PIC by reading 16 bits from register 0
 * and comparing it with the magic value.
 */
#define ENABLE_DEVICE_DETECTION 1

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
 */
static int pic_transfer(struct pic *self, struct spi_device *spi, struct spi_transfer *x)
{
  unsigned int settle = READ_ONCE(pic_settle_us);

  lockdep_assert_held(&self->lock);
  while (settle) {
    unsigned int step = settle > 50 ? 50 : settle;
    udelay(step);
    settle -= step;
  }
  return spi_sync_transfer(spi, x, 1);
}

/**
 * Set of initial values to at initialization time.
 */
static const struct pic_transaction initial_values[] = {
  { REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_X), 33 },
  { REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_Y), 5 }
};


/* A single register's read, with register 0 read in the same transfer
 * (pic_frame_single_read): the reply's frames into @rx, and the transfer's
 * result. */
static int pic_read_frames(struct spi_device *spi, enum pic_register reg,
                           struct pic_transaction rx[PIC_SINGLE_READ_FRAMES])
{
  struct pic *self = spi_get_drvdata(spi);
  struct spi_transfer x = {0};
  int status;

  x.len = PIC_SINGLE_READ_FRAMES * sizeof(struct pic_transaction);
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
  x.tx_buf = self->txbuf;
  x.rx_buf = self->rxbuf;

  mutex_lock(&self->lock);
  pic_frame_single_read(self->txbuf, reg);
  self->rxbuf_size = x.len;
  status = pic_transfer(self, spi, &x);
  memcpy(rx, self->rxbuf, PIC_SINGLE_READ_FRAMES * sizeof(struct pic_transaction));
  mutex_unlock(&self->lock);
  return status;
}


/* The register's value, or a negative errno: -EIO when register 0 did not
 * read the PIC's ID, which is how a dead or reset PIC answers. */
int pic_read_one_register(struct spi_device *spi, enum pic_register reg)
{
  struct pic_transaction rx[PIC_SINGLE_READ_FRAMES];
  int status = pic_read_frames(spi, reg, rx);

  return pic_single_read_result(rx, status);
}


int pic_write_one_register(struct spi_device *spi, enum pic_register reg, pic_value new_value)
{
  struct pic *self = spi_get_drvdata(spi);
  struct spi_transfer x = {0};
  int ret;

  x.len = sizeof(struct pic_transaction);
  x.tx_buf = self->txbuf;
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
#if VERIFY_WRITES
  x.len *= 2;
  x.rx_buf = self->rxbuf;
#endif

  mutex_lock(&self->lock);
#if VERIFY_WRITES
  pic_frame_verified_write(self->txbuf, reg, &new_value, 1);
#else
  pic_frame_write(&self->txbuf[0], reg, new_value);
#endif
  self->rxbuf_size = x.len;
  ret = pic_transfer(self, spi, &x);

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
  struct spi_transfer x = {0};
  int ret;
  int num_regs;
  int i;
  pic_value *bptr = (pic_value *)buf;

  if (first_reg > last_reg) {
    return -EINVAL;
  }

  num_regs = last_reg-first_reg+1;
  x.len = sizeof(struct pic_transaction)*num_regs;
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
  x.tx_buf = self->txbuf;
  x.rx_buf = self->rxbuf;

  mutex_lock(&self->lock);
  pic_frame_read_range(self->txbuf, first_reg, num_regs);
  self->rxbuf_size = x.len;
  ret = pic_transfer(self, spi, &x);
  if (ret == 0) {
    for (i = 0; i < num_regs; i++) {
      *bptr++ = self->rxbuf[i].value;
    }
  }
  mutex_unlock(&self->lock);
  return (ret == 0) ? num_regs*sizeof(pic_value) : ret;
}


int pic_write_register_range(struct spi_device *spi, enum pic_register first_reg, enum pic_register last_reg, const char *buf, size_t count)
{
  struct pic *self = spi_get_drvdata(spi);
  struct spi_transfer x = {0};
  int ret;
  int num_regs;
  int i;
  pic_value *bptr = (pic_value *)buf;

  if (first_reg > last_reg) {
    return -EINVAL;
  }

  num_regs = last_reg-first_reg+1;
  if (count != num_regs*sizeof(pic_value)) {
    dev_err(&spi->dev, "%d bytes required to write %d registers, but received %d", num_regs*sizeof(pic_value), num_regs, count);
    return -EINVAL;
  }

  x.len = sizeof(struct pic_transaction)*num_regs;
  x.tx_buf = self->txbuf;
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
#if VERIFY_WRITES
  x.len *= 2;
  x.rx_buf = self->rxbuf;
#endif

  mutex_lock(&self->lock);
#if VERIFY_WRITES
  pic_frame_verified_write(self->txbuf, first_reg, bptr, num_regs);
#else
  for (i = 0; i < num_regs; i++) {
    pic_frame_write(&self->txbuf[i], first_reg+i, bptr[i]);
  }
#endif
  self->rxbuf_size = x.len;
  ret = pic_transfer(self, spi, &x);
#if VERIFY_WRITES
  if (ret == 0) {
    bptr = (pic_value *)buf;
    for (i = 0; i < num_regs; i++) {
      pic_value expected = *bptr++;
      pic_value actual = self->rxbuf[num_regs+i].value;
      if (actual != expected) {
        dev_err(&spi->dev, "attempted to write value %d to register %d but read back %d", expected, first_reg+i, actual);
        ret = -EIO;
        break;
      }
    }
  }
#endif
  mutex_unlock(&self->lock);
  return (ret == 0) ? count : ret;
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
  struct spi_transfer x = {0};
  int ret;

  if (count % sizeof(struct pic_transaction) != 0) { return -EINVAL; }
  if (count > MAX_REGISTERS_PER_TRANSFER*sizeof(struct pic_transaction)) { return -E2BIG; }

  x.len = count;
  x.word_delay.value = TRANSFER_DELAY_USECS;
  x.word_delay.unit = SPI_DELAY_UNIT_USECS;
  x.delay.value = TRANSFER_DELAY_USECS;
  x.delay.unit = SPI_DELAY_UNIT_USECS;
  x.tx_buf = self->txbuf;
  x.rx_buf = self->rxbuf;

  mutex_lock(&self->lock);
  memcpy(self->txbuf, buf, count);
  self->rxbuf_size = count;
  ret = pic_transfer(self, spi, &x);
  pic_user_reply_take(self->user_rx, &self->user_rx_size, self->rxbuf, count, ret);
  mutex_unlock(&self->lock);
  return ret;
}


/* Deadman switch trip notification */
static void pic_make_safe(struct spi_device *spi)
{
  /* Zero out everything */
  static pic_value zeros[PIC_NUM_OUTPUT_REGISTERS] = {0};
  pic_write_register_range(spi, PIC_FIRST_OUTPUT_REGISTER, PIC_LAST_OUTPUT_REGISTER, (char *)zeros, sizeof(zeros));
  dev_err(&spi->dev, "making safe");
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
  spi_set_drvdata(spi, self);
  pic_sampler_init(spi);

#if ENABLE_DEVICE_DETECTION
  /* Detect the device. The frames are read here, not through
   * pic_read_one_register, so a wrong ID word is named in the log: the
   * single read answers only -EIO for it. */
  {
    struct pic_transaction rx[PIC_SINGLE_READ_FRAMES];

    ret = pic_read_frames(spi, PIC_REG_DUMMY, rx);
    if (ret < 0) {
      dev_err(&spi->dev, "failed to communicate with device, error %d", ret);
      goto failed_pic_detect;
    }
    if (!pic_reply_counts(rx[0].value)) {
      dev_err(&spi->dev, "failed to detect device: returned ID %04hx (then %04hx), expected %04hx",
              rx[0].value, rx[1].value, PIC_MAGIC_NUMBER);
      ret = -ENODEV;
      goto failed_pic_detect;
    }
    dev_dbg(&spi->dev, "found device, ID=%04hx", rx[0].value);
  }
#endif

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

  /* Set initial values */
  pic_write_data(spi, initial_values, sizeof(initial_values));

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
  pic_sampler_stop(spi);
  pic_make_safe(spi);
  dms_notifier_chain_unregister(&dms_notifier_list, &self->dms_notifier);
  sysfs_remove_link(glowforge_kobj, PIC_GROUP_NAME);
  sysfs_remove_group(&spi->dev.kobj, &pic_attr_group);
  pic_unregister_leds(spi);
  mutex_destroy(&self->lock);
  dev_info(&spi->dev, "%s: done", __func__);
  return;
}
