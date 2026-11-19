/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/pwm.h
 *
 * The host's stand-in for what src/io.h and src/io.c take from
 * <linux/pwm.h>: the PWM device as far as io.c reads it, and the PWM calls,
 * which find no PWM and do nothing (no host test drives a PWM through
 * io.c); the error-pointer tests and the probe's error log beside them.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_PWM_H_
#define TESTS_HOSTINC_LINUX_PWM_H_

#include <linux/of.h>

struct pwm_chip {
  struct device dev;
};

struct pwm_device {
  struct pwm_chip *chip;
};

#define IS_ERR(p)  ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((int)(intptr_t)(p))

static inline int dev_err_probe(const struct device *dev, int err, const char *fmt, ...)
{
  (void)dev;
  (void)fmt;
  return err;
}

static inline struct pwm_device *pwm_get(struct device *dev, const char *con_id)
{
  (void)dev;
  (void)con_id;
  return (struct pwm_device *)(intptr_t)-ENODEV;
}

static inline void pwm_put(struct pwm_device *pwm) { (void)pwm; }
static inline void pwm_disable(struct pwm_device *pwm) { (void)pwm; }
static inline int pwm_enable(struct pwm_device *pwm) { (void)pwm; return 0; }

static inline int pwm_config(struct pwm_device *pwm, int duty_ns, int period_ns)
{
  (void)pwm;
  (void)duty_ns;
  (void)period_ns;
  return 0;
}

#endif
