// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * pic_leds.c
 *
 * Linux LED class interface.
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
#include "ledtrig_smooth.h"

#include <linux/workqueue.h>

/* LED PWMs have 10 bits of resolution */
#define PIC_LED_MAX_BRIGHTNESS  1023

/* Each LED's brightness write is its own work item (struct pic_led_write)
 * on the driver's ordered queue: a set stores the latest value and queues
 * the item, which does nothing while it is already queued, and the work
 * writes the value it finds. A burst of sets is one write of the last
 * value, with nothing allocated, so no set is dropped. */
#define CONFIGURE_LED_CLASSDEV(self, led, preg) do { \
  INIT_WORK(&self->led##_write.work, pic_led_set_work); \
  self->led##_write.self = self; \
  self->led##_write.reg = preg; \
  atomic_set(&self->led##_write.value, 0); \
  self->led.name = #led; \
  self->led.default_trigger = "smooth"; \
  self->led.brightness_get = led##_get; \
  self->led.brightness_set = led##_set; \
  self->led.max_brightness = PIC_LED_MAX_BRIGHTNESS; } while (0)

#define REGISTER_LED_CLASSDEV(self, led) do { \
  ret = led_classdev_register(self->dev, &self->led); \
  if (ret) { \
    dev_err(self->dev, "failed to register " #led); \
    goto failed_register_led; \
  } } while (0)

#define UNREGISTER_LED_CLASSDEV(self, led) \
  if (!IS_ERR_OR_NULL(self->led.dev)) { \
    led_classdev_unregister(&self->led); \
  }

#define DEFINE_LED_CALLBACKS(led, reg) \
  static void led##_set(struct led_classdev *led_cdev, enum led_brightness brightness) { \
    struct pic *self = container_of(led_cdev, struct pic, led); \
    pic_led_set(self, &self->led##_write, brightness); } \
  static enum led_brightness led##_get(struct led_classdev *led_cdev) { \
    struct pic *self = container_of(led_cdev, struct pic, led); \
    struct spi_device *spi = to_spi_device(self->dev); \
    return pic_led_get(spi, reg); }


static void pic_led_set_work(struct work_struct *work)
{
  struct pic_led_write *w = container_of(work, struct pic_led_write, work);
  pic_write_one_register(to_spi_device(w->self->dev), w->reg, (pic_value)atomic_read(&w->value));
}


/* May be called from atomic context (the trigger's timer). */
static void pic_led_set(struct pic *self, struct pic_led_write *w, enum led_brightness brightness)
{
  if (brightness > PIC_LED_MAX_BRIGHTNESS) { brightness = PIC_LED_MAX_BRIGHTNESS; }

  if (!self->led_wq) { return; }

  atomic_set(&w->value, brightness);
  queue_work(self->led_wq, &w->work);
}


static enum led_brightness pic_led_get(struct spi_device *spi, enum pic_register reg)
{
  return pic_read_one_register(spi, reg);
}


DEFINE_LED_CALLBACKS(lid_led, PIC_REG_LID_LED)
DEFINE_LED_CALLBACKS(button_led_1, PIC_REG_BUTTON_LED1)
DEFINE_LED_CALLBACKS(button_led_2, PIC_REG_BUTTON_LED2)
DEFINE_LED_CALLBACKS(button_led_3, PIC_REG_BUTTON_LED3)


int pic_register_leds(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  int ret;

  ret = ledtrig_smooth_init();
  if (ret) {
    return ret;
  }

  /* Brightness writes are SPI transfers, so they run from a work queue. It is
   * this driver's own, ordered: the system-wide queue must not be flushed at
   * teardown, and ordering keeps a burst of writes to one LED landing in the
   * order they were requested. */
  self->led_wq = alloc_ordered_workqueue("glowforge_led", 0);
  if (!self->led_wq) {
    ledtrig_smooth_remove();
    return -ENOMEM;
  }

  CONFIGURE_LED_CLASSDEV(self, lid_led, PIC_REG_LID_LED);
  CONFIGURE_LED_CLASSDEV(self, button_led_1, PIC_REG_BUTTON_LED1);
  CONFIGURE_LED_CLASSDEV(self, button_led_2, PIC_REG_BUTTON_LED2);
  CONFIGURE_LED_CLASSDEV(self, button_led_3, PIC_REG_BUTTON_LED3);
  REGISTER_LED_CLASSDEV(self, lid_led);
  REGISTER_LED_CLASSDEV(self, button_led_1);
  REGISTER_LED_CLASSDEV(self, button_led_2);
  REGISTER_LED_CLASSDEV(self, button_led_3);
  return 0;

failed_register_led:
  pic_unregister_leds(spi);
  return ret;
}


void pic_unregister_leds(struct spi_device *spi)
{
  struct pic *self = spi_get_drvdata(spi);
  ledtrig_smooth_remove();
  UNREGISTER_LED_CLASSDEV(self, lid_led);
  UNREGISTER_LED_CLASSDEV(self, button_led_1);
  UNREGISTER_LED_CLASSDEV(self, button_led_2);
  UNREGISTER_LED_CLASSDEV(self, button_led_3);
  /* No classdev can queue any more work; drain what is left and drop the
   * queue (destroy_workqueue flushes first). */
  if (self->led_wq) {
    destroy_workqueue(self->led_wq);
    self->led_wq = NULL;
  }
}
