// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * sound.c
 *
 * The speaker: PWM3 as an 8-bit DAC behind the board's amplifier.
 *
 * A writer puts unsigned 8-bit mono samples into the sound device; the
 * PWM's own FIFO interrupt moves them into the sample register's FIFO, a
 * few at a time, and each plays for eight PWM periods. No timer and no
 * SDMA channel is used: the pulse ring stays the SDMA's only client.
 *
 * A sound and a run never play together (sound_gate.h). The sound starts
 * and ends through the engine's gate (cnc_sound_start, cnc_sound_end), and
 * a run's commit silences it from inside the engine's lock.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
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

#include "sound.h"
#include "cnc.h"
#include "sound_gate.h"
#include "uapi/glowforge.h"

#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

extern struct kobject *glowforge_kobj;

/** Module parameters */
extern int sound_enabled;

/* The PWM's registers. */
#define PWMCR                 0x00
#define PWMSR                 0x04
#define PWMIR                 0x08
#define PWMSAR                0x0c
#define PWMPR                 0x10

/* The FIFO interrupt's mark: raised while @empty or more slots are empty. */
#define PWMCR_FWM(empty)      ((((empty) - 1) & 0x3) << 26)
#define PWMCR_DOZEN           BIT(24)
#define PWMCR_WAITEN          BIT(23)
#define PWMCR_DBGEN           BIT(22)
#define PWMCR_CLKSRC_IPG_HIGH (2 << 16)
#define PWMCR_PRESCALER(x)    ((((x) - 1) & 0xFFF) << 4)
#define PWMCR_SWR             BIT(3)
#define PWMCR_REPEAT_8        (3 << 1)
#define PWMCR_EN              BIT(0)

#define PWMSR_FWE             BIT(6)
#define PWMSR_CMP             BIT(5)
#define PWMSR_ROV             BIT(4)
#define PWMSR_FE              BIT(3)

#define PWMIR_FIE             BIT(0)

/* The interrupt comes while two or more slots are empty: two samples of
 * margin before the FIFO runs dry and the PWM holds its last one. */
#define SOUND_FIFO_MARK       2
/* Samples the queue holds; a power of two. */
#define SOUND_QUEUE_BYTES     16384
/* The largest piece of a write copied in at once. */
#define SOUND_CHUNK_BYTES     1024
/* From an empty queue to the sound's end: the FIFO's last samples play out,
 * and a writer that comes back inside it plays on without a gap in the
 * amplifier's enable. */
#define SOUND_END_DELAY_MS    20
/* How long a software reset may take, microseconds. */
#define SOUND_RESET_US        100

struct sound {
  struct device *dev;
  void __iomem *base;
  struct clk *clk_ipg;
  struct clk *clk_per;
  /** The per clock's rate, read once at the probe: the sound's start runs
   *  under the engine's status_lock, where the clock framework's own lock
   *  cannot be taken. */
  unsigned long per_hz;
  /** The amplifier's enable. */
  struct gpio_desc *amp;
  struct miscdevice miscdev;
  /** One file at a time (bit 0). */
  unsigned long opened;
  /** One write at a time; guards the piece buffer. */
  struct mutex write_lock;
  u8 *piece;
  /**
   * The hardware, the queue and what follows, taken with interrupts off.
   * The gate's calls take it inside the engine's status_lock; nothing
   * that holds it asks the gate.
   */
  spinlock_t lock;
  /** The sound plays: the PWM runs. Changed only by the gate's calls. */
  bool on;
  /** The FIFO interrupt is enabled: the queue had more at the last feed. */
  bool fed;
  struct sound_feed feed;
  DECLARE_KFIFO_PTR(queue, u8);
  /** The clock divider, the lead and the settle in force at the next
   *  start. */
  unsigned int prescale;
  unsigned int lead_ms;
  unsigned int settle_ms;
  /** Sounds a run silenced, and interrupts that found the FIFO dry with
   *  more queued. */
  u32 cuts;
  u32 starved;
  /** Moved by every silence and every cut. */
  unsigned int cut_gen;
  /** Writers waiting for room, and waiters for the sound's end. */
  wait_queue_head_t room;
  wait_queue_head_t idle;
  struct delayed_work end_work;
};


static bool sound_feed_take(void *ctx, u8 *sample)
{
  struct sound *self = ctx;
  return kfifo_get(&self->queue, sample) != 0;
}

static void sound_feed_put(void *ctx, u8 sample)
{
  struct sound *self = ctx;
  writel(sample, self->base + PWMSAR);
}

static void sound_feed_amp_on(void *ctx)
{
  struct sound *self = ctx;
  gpiod_set_value(self->amp, 1);
}

static const struct sound_feed_ops sound_feed_ops = {
  .take = sound_feed_take,
  .put = sound_feed_put,
  .amp_on = sound_feed_amp_on,
};

static unsigned int sound_rate(struct sound *self)
{
  return sound_rate_hz(self->per_hz, self->prescale);
}

/* The PWM from reset to running, the lead's first samples in its FIFO.
 * Called with the lock held. */
static void sound_hw_start(struct sound *self)
{
  u32 cr = PWMCR_FWM(SOUND_FIFO_MARK) | PWMCR_DOZEN | PWMCR_WAITEN | PWMCR_DBGEN |
           PWMCR_CLKSRC_IPG_HIGH | PWMCR_PRESCALER(self->prescale) | PWMCR_REPEAT_8;
  int i;

  BUILD_BUG_ON(SOUND_REPEAT != 8);
  writel(PWMCR_SWR, self->base + PWMCR);
  for (i = 0; i < SOUND_RESET_US && (readl(self->base + PWMCR) & PWMCR_SWR); i++) {
    udelay(1);
  }
  writel(cr, self->base + PWMCR);
  writel(SOUND_PERIOD_REG, self->base + PWMPR);
  sound_feed_init(&self->feed, sound_ms_samples(sound_rate(self), self->lead_ms),
                  sound_ms_samples(sound_rate(self), self->settle_ms));
  /* One slot short of full: a write to a full FIFO before the enable is a
   * write error that holds the PWM off. */
  sound_feed(&self->feed, &sound_feed_ops, self, SOUND_FIFO_DEPTH - 1);
  writel(PWMSR_FWE | PWMSR_CMP | PWMSR_ROV | PWMSR_FE, self->base + PWMSR);
  writel(cr | PWMCR_EN, self->base + PWMCR);
  writel(PWMIR_FIE, self->base + PWMIR);
  self->fed = true;
  self->on = true;
}

/* The amplifier off, the interrupt off, the output low. Called with the
 * lock held. */
static void sound_hw_stop(struct sound *self)
{
  gpiod_set_value(self->amp, 0);
  writel(0, self->base + PWMIR);
  writel(0, self->base + PWMCR);
  self->fed = false;
  self->on = false;
}

/* The FIFO filled from the queue; with the queue empty, the interrupt off
 * and the sound's end asked. Called with the lock held and the sound on. */
static void sound_service(struct sound *self)
{
  unsigned int room = sound_fifo_room(readl(self->base + PWMSR));
  bool more;

  if (self->fed && room == SOUND_FIFO_DEPTH && !kfifo_is_empty(&self->queue)) {
    self->starved++;
  }
  more = sound_feed(&self->feed, &sound_feed_ops, self, room);
  writel(PWMSR_FE, self->base + PWMSR);
  if (more && !self->fed) {
    writel(PWMIR_FIE, self->base + PWMIR);
    self->fed = true;
  } else if (!more) {
    writel(0, self->base + PWMIR);
    self->fed = false;
    mod_delayed_work(system_wq, &self->end_work, msecs_to_jiffies(SOUND_END_DELAY_MS) + 1);
  }
}

static irqreturn_t sound_irq(int irq, void *data)
{
  struct sound *self = data;
  unsigned long flags;

  spin_lock_irqsave(&self->lock, flags);
  if (self->on) {
    sound_service(self);
  } else {
    writel(0, self->base + PWMIR);
  }
  spin_unlock_irqrestore(&self->lock, flags);
  wake_up(&self->room);
  return IRQ_HANDLED;
}


/* The gate's calls: each under the engine's status_lock. */

static void sound_gate_op_start(void *ctx)
{
  struct sound *self = ctx;
  unsigned long flags;

  spin_lock_irqsave(&self->lock, flags);
  sound_hw_start(self);
  spin_unlock_irqrestore(&self->lock, flags);
}

/* The hardware off and the queue dropped. Called with the lock held. */
static void sound_cut(struct sound *self)
{
  sound_hw_stop(self);
  kfifo_reset(&self->queue);
  self->cut_gen++;
}

static void sound_gate_op_silence(void *ctx)
{
  struct sound *self = ctx;
  unsigned long flags;

  spin_lock_irqsave(&self->lock, flags);
  if (self->on) {
    sound_cut(self);
    self->cuts++;
  }
  spin_unlock_irqrestore(&self->lock, flags);
  wake_up_all(&self->room);
  wake_up_all(&self->idle);
}

static bool sound_gate_op_finish(void *ctx, bool cut)
{
  struct sound *self = ctx;
  unsigned long flags;
  bool stopped = true;

  spin_lock_irqsave(&self->lock, flags);
  if (self->on && cut) {
    sound_cut(self);
  } else if (self->on && !self->fed && kfifo_is_empty(&self->queue)) {
    sound_hw_stop(self);
  } else if (self->on) {
    stopped = false;
  }
  spin_unlock_irqrestore(&self->lock, flags);
  if (stopped) {
    wake_up_all(&self->room);
    wake_up_all(&self->idle);
  }
  return stopped;
}

static const struct sound_gate_ops sound_gate_ops = {
  .start = sound_gate_op_start,
  .silence = sound_gate_op_silence,
  .finish = sound_gate_op_finish,
};

static void sound_end_work(struct work_struct *work)
{
  struct sound *self = container_of(to_delayed_work(work), struct sound, end_work);
  cnc_sound_end(self, false);
}


#pragma mark - The sound device

#define SOUND_FROM_FILP(filp) \
  container_of((struct miscdevice *)(filp)->private_data, struct sound, miscdev)

static int sound_open(struct inode *inode, struct file *filp)
{
  struct sound *self = SOUND_FROM_FILP(filp);

  if (test_and_set_bit(0, &self->opened)) {
    return -EBUSY;
  }
  return 0;
}

/* A close leaves the sound to play out what is queued. */
static int sound_release(struct inode *inode, struct file *filp)
{
  struct sound *self = SOUND_FROM_FILP(filp);

  clear_bit(0, &self->opened);
  return 0;
}

/**
 * Samples into the queue, the sound started through the gate if none
 * plays. Blocks while the queue is full unless the file is non-blocking.
 * -EBUSY: a run plays or is starting, or the sound was silenced or
 * stopped during this write; what was queued is dropped. -ENODEV: no
 * engine.
 */
static ssize_t sound_write(struct file *filp, const char __user *buf, size_t count, loff_t *off)
{
  struct sound *self = SOUND_FROM_FILP(filp);
  unsigned int gen;
  unsigned long flags;
  ssize_t done = 0;
  int ret;

  ret = mutex_lock_interruptible(&self->write_lock);
  if (ret) {
    return ret;
  }
  gen = READ_ONCE(self->cut_gen);
  while (count && !ret) {
    size_t n = min_t(size_t, count, SOUND_CHUNK_BYTES);
    unsigned int put;
    bool on;

    if (copy_from_user(self->piece, buf, n)) {
      ret = -EFAULT;
      break;
    }
    spin_lock_irqsave(&self->lock, flags);
    if (self->cut_gen != gen) {
      spin_unlock_irqrestore(&self->lock, flags);
      ret = -EBUSY;
      break;
    }
    put = kfifo_in(&self->queue, self->piece, n);
    on = self->on;
    if (on && put && !self->fed) {
      sound_service(self);
    }
    spin_unlock_irqrestore(&self->lock, flags);
    if (!on) {
      ret = cnc_sound_start(&sound_gate_ops, self);
      if (ret) {
        spin_lock_irqsave(&self->lock, flags);
        if (!self->on) {
          kfifo_reset(&self->queue);
        }
        spin_unlock_irqrestore(&self->lock, flags);
        break;
      }
    }
    buf += put;
    count -= put;
    done += put;
    if (!put) {
      if (filp->f_flags & O_NONBLOCK) {
        ret = -EAGAIN;
        break;
      }
      ret = wait_event_interruptible(self->room, !kfifo_is_full(&self->queue) ||
                                                 READ_ONCE(self->cut_gen) != gen);
    }
  }
  mutex_unlock(&self->write_lock);
  return done ? done : ret;
}

/* Returns when the sound has ended. */
static int sound_fsync(struct file *filp, loff_t start, loff_t end, int datasync)
{
  struct sound *self = SOUND_FROM_FILP(filp);

  return wait_event_interruptible(self->idle, !READ_ONCE(self->on));
}

static const struct file_operations sound_fops = {
  .owner = THIS_MODULE,
  .open = sound_open,
  .release = sound_release,
  .write = sound_write,
  .fsync = sound_fsync,
  .llseek = noop_llseek,
};


#pragma mark - Sysfs

static ssize_t rate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", sound_rate(self));
}
static DEVICE_ATTR_RO(rate);

static ssize_t playing_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%d\n", READ_ONCE(self->on) ? 1 : 0);
}
static DEVICE_ATTR_RO(playing);

static ssize_t cuts_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", READ_ONCE(self->cuts));
}
static DEVICE_ATTR_RO(cuts);

static ssize_t starved_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", READ_ONCE(self->starved));
}
static DEVICE_ATTR_RO(starved);

/* A setting that holds for a whole sound: taken while none plays. */
static ssize_t sound_setting_store(struct sound *self, unsigned int *setting, unsigned int lo,
                                   unsigned int hi, const char *buf, size_t count)
{
  unsigned long flags;
  unsigned int value;
  int ret = kstrtouint(buf, 10, &value);

  if (ret) {
    return ret;
  }
  if (value < lo || value > hi) {
    return -EINVAL;
  }
  spin_lock_irqsave(&self->lock, flags);
  if (self->on) {
    ret = -EBUSY;
  } else {
    *setting = value;
  }
  spin_unlock_irqrestore(&self->lock, flags);
  return ret ? ret : count;
}

static ssize_t prescale_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", READ_ONCE(self->prescale));
}

static ssize_t prescale_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct sound *self = dev_get_drvdata(dev);
  return sound_setting_store(self, &self->prescale, SOUND_PRESCALE_MIN, SOUND_PRESCALE_MAX, buf, count);
}
static DEVICE_ATTR_RW(prescale);

static ssize_t lead_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", READ_ONCE(self->lead_ms));
}

static ssize_t lead_ms_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct sound *self = dev_get_drvdata(dev);
  return sound_setting_store(self, &self->lead_ms, 0, SOUND_LEAD_MS_MAX, buf, count);
}
static DEVICE_ATTR_RW(lead_ms);

static ssize_t settle_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct sound *self = dev_get_drvdata(dev);
  return sysfs_emit(buf, "%u\n", READ_ONCE(self->settle_ms));
}

static ssize_t settle_ms_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct sound *self = dev_get_drvdata(dev);
  return sound_setting_store(self, &self->settle_ms, 0, SOUND_SETTLE_MS_MAX, buf, count);
}
static DEVICE_ATTR_RW(settle_ms);

/* Any write stops the sound now and drops what is queued. */
static ssize_t stop_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct sound *self = dev_get_drvdata(dev);
  cnc_sound_end(self, true);
  return count;
}
static DEVICE_ATTR_WO(stop);

static struct attribute *sound_attrs[] = {
  &dev_attr_rate.attr,
  &dev_attr_playing.attr,
  &dev_attr_cuts.attr,
  &dev_attr_starved.attr,
  &dev_attr_prescale.attr,
  &dev_attr_lead_ms.attr,
  &dev_attr_settle_ms.attr,
  &dev_attr_stop.attr,
  NULL
};

static const struct attribute_group sound_attr_group = {
  .attrs = sound_attrs,
};


#pragma mark - Probe, remove, shutdown

int sound_probe(struct platform_device *pdev)
{
  struct sound *self;
  u8 *queue;
  int irq;
  int ret;

  if (!sound_enabled) { dev_info(&pdev->dev, "%s: disabled, skipping", __func__); return 0; }
  dev_info(&pdev->dev, "%s: started", __func__);

  self = devm_kzalloc(&pdev->dev, sizeof(*self), GFP_KERNEL);
  queue = devm_kmalloc(&pdev->dev, SOUND_QUEUE_BYTES, GFP_KERNEL);
  if (!self || !queue) {
    return -ENOMEM;
  }
  self->piece = devm_kmalloc(&pdev->dev, SOUND_CHUNK_BYTES, GFP_KERNEL);
  if (!self->piece) {
    return -ENOMEM;
  }
  self->dev = &pdev->dev;
  spin_lock_init(&self->lock);
  mutex_init(&self->write_lock);
  init_waitqueue_head(&self->room);
  init_waitqueue_head(&self->idle);
  INIT_DELAYED_WORK(&self->end_work, sound_end_work);
  ret = kfifo_init(&self->queue, queue, SOUND_QUEUE_BYTES);
  if (ret) {
    return ret;
  }
  self->prescale = SOUND_PRESCALE_DEFAULT;
  self->lead_ms = SOUND_LEAD_MS_DEFAULT;
  self->settle_ms = SOUND_SETTLE_MS_DEFAULT;

  self->base = devm_platform_ioremap_resource(pdev, 0);
  if (IS_ERR(self->base)) {
    return PTR_ERR(self->base);
  }
  irq = platform_get_irq(pdev, 0);
  if (irq < 0) {
    return irq;
  }
  self->clk_ipg = devm_clk_get_enabled(&pdev->dev, "ipg");
  if (IS_ERR(self->clk_ipg)) {
    return dev_err_probe(&pdev->dev, PTR_ERR(self->clk_ipg), "no ipg clock");
  }
  self->clk_per = devm_clk_get_enabled(&pdev->dev, "per");
  if (IS_ERR(self->clk_per)) {
    return dev_err_probe(&pdev->dev, PTR_ERR(self->clk_per), "no per clock");
  }
  self->per_hz = clk_get_rate(self->clk_per);
  /* The amplifier off from here on, until a sound's lead is spent. */
  self->amp = devm_gpiod_get(&pdev->dev, "enable", GPIOD_OUT_LOW);
  if (IS_ERR(self->amp)) {
    return dev_err_probe(&pdev->dev, PTR_ERR(self->amp), "no amplifier enable");
  }
  /* The PWM quiet before its interrupt has a handler. */
  writel(0, self->base + PWMIR);
  writel(0, self->base + PWMCR);
  ret = devm_request_irq(&pdev->dev, irq, sound_irq, 0, "glowforge_sound", self);
  if (ret) {
    return ret;
  }
  platform_set_drvdata(pdev, self);

  ret = sysfs_create_group(&pdev->dev.kobj, &sound_attr_group);
  if (ret) {
    goto failed_create_group;
  }
  ret = sysfs_create_link(glowforge_kobj, &pdev->dev.kobj, SOUND_GROUP_NAME);
  if (ret) {
    goto failed_create_link;
  }
  /* The device last: nothing is undone under an open file. */
  self->miscdev.minor = MISC_DYNAMIC_MINOR;
  self->miscdev.name = SOUND_DEVICE_NAME;
  self->miscdev.fops = &sound_fops;
  self->miscdev.parent = &pdev->dev;
  ret = misc_register(&self->miscdev);
  if (ret) {
    goto failed_misc_register;
  }
  dev_info(&pdev->dev, "%s: done, %u samples a second", __func__, sound_rate(self));
  return 0;

failed_misc_register:
  sysfs_remove_link(glowforge_kobj, SOUND_GROUP_NAME);
failed_create_link:
  sysfs_remove_group(&pdev->dev.kobj, &sound_attr_group);
failed_create_group:
  platform_set_drvdata(pdev, NULL);
  return ret;
}


void sound_remove(struct platform_device *pdev)
{
  struct sound *self = platform_get_drvdata(pdev);

  if (!sound_enabled || !self) { return; }
  dev_info(&pdev->dev, "%s: started", __func__);
  misc_deregister(&self->miscdev);
  sysfs_remove_link(glowforge_kobj, SOUND_GROUP_NAME);
  sysfs_remove_group(&pdev->dev.kobj, &sound_attr_group);
  cnc_sound_end(self, true);
  cancel_delayed_work_sync(&self->end_work);
  dev_info(&pdev->dev, "%s: done", __func__);
}


/** Halt, power-off and reboot: the sound stops and the amplifier goes off. */
void sound_shutdown(struct platform_device *pdev)
{
  struct sound *self = platform_get_drvdata(pdev);

  if (!sound_enabled || !self) { return; }
  cnc_sound_end(self, true);
}
