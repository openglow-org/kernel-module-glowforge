// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * io.c
 *
 * I/O port and PWM configuration.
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
#include "io.h"
#include "pwm_duty.h"

#include <linux/io.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>

void io_release_gpios(int *gpios, size_t ngpios)
{
  int i;
  for (i = 0; i < ngpios; i++) {
    int gpio = gpios[i];
    if (gpio >= 0) {
      gpio_free(gpio);
      gpios[i] = -1; /* idempotent: double release must not double-free */
    }
  }
}


int io_init_gpios(struct device_node *of_node, const struct pin_config *pin_configs, int *gpios, size_t ngpios)
{
  int err = 0;
  int i;

  /* Read the pin mapping from the device tree node */
  for (i = 0; i < ngpios; i++) {
    const struct pin_config *pin = &pin_configs[i];
    int gpio = of_get_named_gpio(of_node, pin->name, 0);
    if (unlikely(gpio < 0)) {
      pr_err("no definition for GPIO pin \"%s\": %d\n", pin->name, gpio);
      err = gpio;
    }
    gpios[i] = gpio;
  }
  if (unlikely(err < 0)) {
    goto failed_devtree_lookup;
  }

  /* Request each gpio */
  for (i = 0; i < ngpios; i++) {
    const struct pin_config *pin = &pin_configs[i];
    int ret = gpio_request_one(gpios[i], pin->flags, pin->name);
    if (unlikely(ret < 0)) {
      pr_err("unable to request gpio%d (\"%s\"): %d\n", gpios[i], pin->name, ret);
      err = ret;
      gpios[i] = -1; /* so it doesn't get passed to gpio_free() */
    }
  }

  if (err == 0) {
    return 0;
  } else {
    io_release_gpios(gpios, ngpios);
  }

failed_devtree_lookup:
  return err;
}


u32 io_base_address(int *gpios, size_t ngpios, pin_set pin_bits)
{
  int i;
  u64 mask = 1;
  u32 min_addr = 0xFFFFFFFF;
  for (i = 0; i < ngpios; i++, mask <<= 1) {
    if (pin_bits & mask) {
      u32 addr = GPIO_BASE_ADDRESS(GPIO_BANK_FROM_PIN_NUMBER(gpios[i]));
      if (addr < min_addr) {
        min_addr = addr;
      }
    }
  }
  return min_addr;
}


void io_verify_base_address(struct device *dev, struct device_node *of_node,
  const struct pin_config *pin_configs, int *gpios, size_t ngpios,
  pin_set pin_bits, u32 base_addr)
{
  int i;
  u64 mask = 1;
  for (i = 0; i < ngpios; i++, mask <<= 1) {
    struct of_phandle_args args;
    struct resource res;
    u32 derived;
    if (!(pin_bits & mask) || gpios[i] < 0) {
      continue;
    }
    derived = GPIO_BASE_ADDRESS(GPIO_BANK_FROM_PIN_NUMBER(gpios[i]));
    if (derived != base_addr) {
      dev_warn(dev, "\"%s\" (gpio%d) is in the bank at %#x, but the pin set is "
        "written through %#x\n", pin_configs[i].name, gpios[i], derived, base_addr);
    }
    if (of_parse_phandle_with_args(of_node, pin_configs[i].name, "#gpio-cells",
        0, &args) != 0) {
      continue;
    }
    if (of_address_to_resource(args.np, 0, &res) == 0 &&
        res.start != (resource_size_t)derived) {
      dev_warn(dev, "\"%s\" (gpio%d): controller is at %pa, bank math derives "
        "%#x - GPIO numbering is not the static alias layout this driver "
        "assumes\n", pin_configs[i].name, gpios[i], &res.start, derived);
    }
    of_node_put(args.np);
  }
}


void io_change_pins(int *gpios, size_t ngpios, const struct pin_change_set *change_set)
{
  int i;
  const struct pin_change *changes = change_set->changes;
  for (i = 0; i < change_set->len; i++) {
    pin_id pid = changes[i].pid;
    if (likely(pid >= 0 && pid < ngpios)) {
      u8 value = changes[i].value;
      if (likely(value != HI_Z)) {
        gpio_direction_output(gpios[pid], value);
      } else {
        gpio_direction_input(gpios[pid]);
      }
    } else {
      pr_err("Pin ID %d out of range\n", pid);
    }
  }
}


void io_release_pwms(struct pwm_channel *pwm_channels, size_t npwms)
{
  int i;
  for (i = 0; i < npwms; i++) {
    struct pwm_device *pwmdev = pwm_channels[i].pwmdev;
    if (likely(pwmdev)) {
      pwm_disable(pwmdev);
      pwm_put(pwmdev);
      pwm_channels[i].pwmdev = NULL; /* idempotent: double release must not double-put */
    }
  }
}


int io_init_pwms(struct device *dev, const struct pwm_channel_config *pwm_configs, struct pwm_channel *pwm_channels, size_t npwms)
{
  int i;
  int ret;

  memset(pwm_channels, 0, npwms*sizeof(struct pwm_channel));
  for (i = 0; i < npwms; i++) {
    const struct pwm_channel_config *config = &pwm_configs[i];
    const char *name = config->name;
    struct pwm_channel *ch = &pwm_channels[i];
    struct pwm_device *pwmdev;

    if (unlikely(config->period == 0)) {
      pr_err("period must be nonzero for PWM channel \"%s\"\n", name);
      ret = -EINVAL;
      goto fail;
    }
    ch->period = config->period;

    pwmdev = pwm_get(dev, config->name);
    if (unlikely(IS_ERR(pwmdev))) {
      /* The PWM's own error, so a provider not bound yet (-EPROBE_DEFER)
       * has the driver core probe again later. */
      ret = dev_err_probe(dev, PTR_ERR(pwmdev), "failed to request PWM \"%s\"\n", name);
      ch->pwmdev = NULL;
      goto fail;
    } else {
      ch->pwmdev = pwmdev;
    }
  }

  /*
   * Enable and initialize all channels with their designated frequencies,
   * but set their duty cycles to 0.
   */
  for (i = 0; i < npwms; i++) {
    struct pwm_channel *ch = &pwm_channels[i];
    if (!ch->pwmdev) { continue; }
    if ((ret = pwm_config(ch->pwmdev, 0, ch->period))) {
      pr_err("unable to set period of PWM channel %d\n", i);
      goto fail;
    }
    if ((ret = pwm_enable(ch->pwmdev))) {
      pr_err("unable to enable PWM channel %d\n", i);
      goto fail;
    }
  }

  return 0;

fail:
  io_release_pwms(pwm_channels, npwms);
  return ret;
}


static int io_pwm_apply(void *ctx, uint32_t duty_ns, uint32_t period_ns)
{
  return pwm_config(ctx, duty_ns, period_ns);
}


int io_pwm_set_duty_cycle(struct pwm_channel *pwm_channel, u16 duty)
{
  /* 0 is 0 %, and [1,65535] map to [0.003 %,100 %] (pwm_duty_ns). The
   * stored duty, which the channel's attribute reads back, changes only
   * when the PWM took the new one (pwm_duty_set). */
  struct pwm_device *pwmdev = pwm_channel->pwmdev;
  if (!pwmdev) {
    return -ENODEV;
  }
  return pwm_duty_set(&pwm_channel->duty_fraction, pwm_channel->period, duty, io_pwm_apply, pwmdev);
}


u16 io_pwm_get_duty_cycle(struct pwm_channel *pwm_channel)
{
  return pwm_channel->duty_fraction;
}


u32 io_pwm_sample_register_address(struct pwm_channel *pwm_channel)
{
  /* Get base register address */
  struct pwm_device *pwmdev = pwm_channel->pwmdev;
  if (pwmdev) {
    struct device *dev = pwmdev->chip->dev.parent;
    struct platform_device *pdev = container_of(dev, struct platform_device, dev);
    struct resource *res = pdev->resource;
    /* PWMSAR is 12 bytes past the base address */
    return res->start + 0xc;
  } else {
    return 0;
  }
}


int io_pwm_map_sample(struct device *dev, struct pwm_channel *pwm_channel)
{
  /* The PWM driver holds the register block's region; this is a second
   * mapping of the one register, as the SDMA script's own address is. */
  u32 phys = io_pwm_sample_register_address(pwm_channel);
  if (!phys) {
    return -ENODEV;
  }
  pwm_channel->sample_reg = devm_ioremap(dev, phys, sizeof(u32));
  return pwm_channel->sample_reg ? 0 : -ENOMEM;
}


void io_pwm_write_sample(struct pwm_channel *pwm_channel, u32 sample)
{
  writel(sample, pwm_channel->sample_reg);
}
