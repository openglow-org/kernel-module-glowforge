/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/of.h
 *
 * The host's stand-in for what src/io.h and src/io.c take from
 * <linux/of.h>: the device tree node, named in prototypes only; the device,
 * as far as io.c reads it; and the phandle lookup, which finds nothing (no
 * host test reads a tree through io.c).
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_OF_H_
#define TESTS_HOSTINC_LINUX_OF_H_

#include <errno.h>
#include <stdint.h>

struct device_node;
struct device {
  struct device *parent;
};

struct of_phandle_args {
  struct device_node *np;
  int args_count;
  uint32_t args[16];
};

static inline int of_parse_phandle_with_args(const struct device_node *np, const char *list_name,
                                             const char *cells_name, int index,
                                             struct of_phandle_args *out_args)
{
  (void)np;
  (void)list_name;
  (void)cells_name;
  (void)index;
  (void)out_args;
  return -ENOENT;
}

static inline void of_node_put(struct device_node *node) { (void)node; }

#endif
