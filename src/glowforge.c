// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * Glowforge kernel module
 *
 * Copyright 2020-2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 * Copyright (C) 2015-2021 Glowforge, Inc. <opensource@glowforge.com>
 * Written by Matt Sarnoff with contributions from Taylor Vaughn.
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
 *
 * "Please, don't think of yourself as a computer scientist who happens to
 * be a human being. Think of yourself as a human being who happens to have
 * the tremendous, precious, rare skills of a computer scientist--
 * with which you can help all the other human beings."
 *   Dr. Randy Pausch (1960-2008)
 *   Carnegie Mellon University School of Computer Science Commencement speech
 *   May 18, 2008
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/notifier.h>

#include "io.h"
#include "pic.h"
#include "cnc.h"
#include "head.h"
#include "thermal.h"
#include "sound.h"
#include "heater_lease.h"
#include "pic_sampler_policy.h"
#include "uapi/glowforge.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Scott Wiederhold <s.e.wiederhold@gmail.com>");
MODULE_AUTHOR("Glowforge, Inc. <opensource@glowforge.com>");
MODULE_DESCRIPTION("Glowforge Driver");
MODULE_VERSION(GF_MODULE_VERSION); /* the module's Makefile */

/** Module parameters */
int cnc_enabled = 1;
int pic_enabled = 1;
int thermal_enabled = 1;
int head_enabled = 1;
int sound_enabled = 1;
/** How long the CPU stays busy before every sensor-PIC transaction, in
 *  microseconds (pic.c); 0 turns it off, more than PIC_SETTLE_MAX_US is
 *  taken as that. Root may write it at run time: a write is held to the
 *  bound as it lands (pic_settle_set), and the PIC driver's probe holds
 *  the value it finds the same way, so it always reads back as held. */
unsigned int pic_settle_us = 500;
/** Reads a second the PIC sampler makes of every register (pic_sampler.c);
 *  0 turns it off, more than 200 is taken as 200 (pic_sampler_rate). Fixed
 *  at load; the PIC driver's probe stores the rate it holds it to here, so
 *  it reads back as held. */
unsigned int pic_sampler_hz = PIC_SAMPLER_DEFAULT_HZ;
/** How long a heater write above zero holds, milliseconds (heater_lease.h);
 *  held to 2000..60000. Fixed at load; the thermal driver's probe stores
 *  the lease in use here, so it reads back as held.
 *  The TEC's lease is this one too (thermal/tec_on). */
unsigned int heater_lease_ms = HEATER_LEASE_MS_DEFAULT;

module_param(cnc_enabled, int, 0);
module_param(pic_enabled, int, 0);
module_param(thermal_enabled, int, 0);
module_param(head_enabled, int, 0);
module_param(sound_enabled, int, 0);
/* A write of pic_settle_us, at load or at run time: read whole and held to
 * PIC_SETTLE_MAX_US (pic_settle_parse), then stored for the next PIC
 * transaction, which reads it once (pic.c). Anything but a decimal count
 * is refused and changes nothing. */
static int pic_settle_set(const char *val, const struct kernel_param *kp)
{
  unsigned int us;
  int ret = pic_settle_parse(val, &us);
  if (ret) {
    return ret;
  }
  WRITE_ONCE(pic_settle_us, us);
  return 0;
}

static const struct kernel_param_ops pic_settle_ops = {
  .set = pic_settle_set,
  .get = param_get_uint,
};

module_param_cb(pic_settle_us, &pic_settle_ops, &pic_settle_us, 0644);
MODULE_PARM_DESC(pic_settle_us, "CPU kept busy before every sensor-PIC transaction, microseconds (0 = none, at most 2000; more is held to 2000)");
module_param(pic_sampler_hz, uint, 0444);
MODULE_PARM_DESC(pic_sampler_hz, "PIC sampler reads per second of every register, 1 to 200 (0 = no sampler)");
module_param(heater_lease_ms, uint, 0444);
MODULE_PARM_DESC(heater_lease_ms, "how long a loop heater write above zero holds without another, milliseconds (2000 to 60000)");

/** kobject that provides /sys/glowforge */
struct kobject *glowforge_kobj;

BLOCKING_NOTIFIER_HEAD(dms_notifier_list);

static const struct of_device_id head_dt_ids[] = {
  { .compatible = "glowforge,head" },
  {},
};

/* Every driver has a shutdown hook (halt, power-off and reboot, orderly or
 * forced): the stepper driver's stops the engine (its reboot notifier
 * stops it earlier still, before any hook runs), the head's and the PIC's
 * make their outputs safe, the thermal driver's takes the heat sources
 * off. No driver can be unbound by hand (suppress_bind_attrs) and the module
 * is held while any file is open, so a driver's data outlives every open
 * file and attribute access. Root can still unbind a driver one of these
 * depends on (the 40 V regulator's), which runs the stepper driver's remove
 * under an open pulse device file: the remove stops the engine and parks
 * FIRE first, and the file keeps the driver data, not the hardware, its
 * operations answering -ENODEV until its final close frees the data
 * (cnc_life.h). */
static struct i2c_driver head = {
  .probe =  head_probe,
  .remove = head_remove,
  .shutdown = head_shutdown,
  .driver = {
    .name =   "glowforge_head",
    .suppress_bind_attrs = true,
    .of_match_table = of_match_ptr(head_dt_ids),
  },
};

static const struct of_device_id pic_dt_ids[] = {
  { .compatible = "glowforge,pic" },
  {},
};

/* The SPI core matches the device-name half of the compatible ("pic") against
 * this table as well as the OF table and warns at probe when it is missing. */
static const struct spi_device_id pic_spi_ids[] = {
  { "pic", 0 },
  {},
};
MODULE_DEVICE_TABLE(spi, pic_spi_ids);


static struct spi_driver pic_driver = {
  .probe =  pic_probe,
  .remove = pic_remove,
  .shutdown = pic_shutdown,
  .id_table = pic_spi_ids,
  .driver = {
    .name =   "glowforge_pic",
    .suppress_bind_attrs = true,
    .of_match_table = of_match_ptr(pic_dt_ids),
  },
};


static struct of_device_id cnc_dt_ids[] = {
  { .compatible = "glowforge,cnc" },
  {}
};


static struct platform_driver cnc = {
  .probe  = cnc_probe,
  .remove = cnc_remove,
  .shutdown = cnc_shutdown,
  .driver = {
    .name = "glowforge_cnc",
    .suppress_bind_attrs = true,
    .of_match_table = of_match_ptr(cnc_dt_ids)
  }
};


static struct of_device_id thermal_dt_ids[] = {
  { .compatible = "glowforge,thermal" },
  {}
};


static struct platform_driver thermal = {
  .probe  = thermal_probe,
  .remove = thermal_remove,
  .shutdown = thermal_shutdown,
  .driver = {
    .name = "glowforge_thermal",
    .suppress_bind_attrs = true,
    .of_match_table = of_match_ptr(thermal_dt_ids)
  }
};


static struct of_device_id sound_dt_ids[] = {
  { .compatible = "glowforge,sound" },
  {}
};

static struct platform_driver sound = {
  .probe  = sound_probe,
  .remove = sound_remove,
  .shutdown = sound_shutdown,
  .driver = {
    .name = "glowforge_sound",
    .suppress_bind_attrs = true,
    .of_match_table = of_match_ptr(sound_dt_ids)
  }
};

static int __init glowforge_init(void)
{
  int status = 0;

  pr_info("%s: started\n", __func__);

  /* Create /sys/glowforge */
  glowforge_kobj = kobject_create_and_add(ROOT_KOBJ_NAME, NULL);
  if (!glowforge_kobj) {
    return -ENOMEM;
  }

  /* Initialize the PIC */
  status = spi_register_driver(&pic_driver);
  if (status < 0) {
    pr_err("failed to initialize PIC driver\n");
    goto failed_pic_init;
  }

  /* Initialize the head */
  status = i2c_add_driver(&head);
  if (status < 0) {
    pr_err("failed to initialize head\n");
    goto failed_head_init;
  }

  /* Initialize the thermal subsystem */
  status = platform_driver_register(&thermal);
  if (status < 0) {
    pr_err("failed to initialize thermal controller\n");
    goto failed_thermal_init;
  }

  /* Initialize the stepper driver */
  status = platform_driver_register(&cnc);
  if (status < 0) {
    pr_err("failed to initialize stepper driver\n");
    goto failed_cnc_init;
  }

  /* Initialize the speaker, after the engine whose gate it plays under */
  status = platform_driver_register(&sound);
  if (status < 0) {
    pr_err("failed to initialize sound driver\n");
    goto failed_sound_init;
  }

  pr_info("%s: done\n", __func__);
  return 0;

failed_sound_init:
  platform_driver_unregister(&cnc);
failed_cnc_init:
  platform_driver_unregister(&thermal);
failed_thermal_init:
  i2c_del_driver(&head);
failed_head_init:
  spi_unregister_driver(&pic_driver);
failed_pic_init:
  kobject_put(glowforge_kobj);
  return status;
}
module_init(glowforge_init);


static void __exit glowforge_exit(void)
{
  pr_info("%s: started\n", __func__);
  platform_driver_unregister(&sound);
  platform_driver_unregister(&cnc);
  platform_driver_unregister(&thermal);
  i2c_del_driver(&head);
  spi_unregister_driver(&pic_driver);
  kobject_put(glowforge_kobj);
  pr_info("%s: done\n", __func__);
}
module_exit(glowforge_exit);


/** For autoloading */
static struct of_device_id glowforge_dt_ids[] = {
  { .compatible = "glowforge,cnc" },
  { .compatible = "glowforge,head" },
  { .compatible = "glowforge,pic" },
  { .compatible = "glowforge,sound" },
  { .compatible = "glowforge,thermal" },
  {}
};
MODULE_DEVICE_TABLE(of, glowforge_dt_ids);
