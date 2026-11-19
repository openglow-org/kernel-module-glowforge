/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/of_gpio.h
 *
 * The host's stand-in for what src/io.c takes from <linux/of_gpio.h>: the
 * named GPIO lookup, which finds nothing.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_OF_GPIO_H_
#define TESTS_HOSTINC_LINUX_OF_GPIO_H_

#include <linux/of.h>

static inline int of_get_named_gpio(const struct device_node *np, const char *propname, int index)
{
  (void)np;
  (void)propname;
  (void)index;
  return -ENOENT;
}

#endif
