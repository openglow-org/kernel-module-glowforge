/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/io.h
 *
 * The host's stand-in for what src/io.c takes from <linux/io.h>: the
 * register mapping, which maps nothing, and the register write, which
 * writes nothing (no host test reaches a register through io.c).
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_IO_H_
#define TESTS_HOSTINC_LINUX_IO_H_

#include <linux/gpio.h>
#include <linux/of.h>

static inline void *devm_ioremap(struct device *dev, uintptr_t offset, size_t size)
{
  (void)dev;
  (void)offset;
  (void)size;
  return NULL;
}

static inline void writel(u32 value, void *addr)
{
  (void)value;
  (void)addr;
}

#endif
