/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/of_address.h
 *
 * The host's stand-in for what src/io.c takes from <linux/of_address.h>:
 * a resource's start, and the node's address lookup, which finds nothing.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_OF_ADDRESS_H_
#define TESTS_HOSTINC_LINUX_OF_ADDRESS_H_

#include <linux/of.h>

struct resource {
  uintptr_t start;
};

static inline int of_address_to_resource(struct device_node *dev, int index, struct resource *r)
{
  (void)dev;
  (void)index;
  (void)r;
  return -ENOENT;
}

#endif
