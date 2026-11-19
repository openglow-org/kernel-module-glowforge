/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/platform_device.h
 *
 * The host's stand-in for what src/io.c takes from
 * <linux/platform_device.h>: the platform device as far as io.c reads it,
 * and container_of.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_PLATFORM_DEVICE_H_
#define TESTS_HOSTINC_LINUX_PLATFORM_DEVICE_H_

#include <stddef.h>
#include <linux/of.h>
#include <linux/of_address.h>

struct platform_device {
  struct device dev;
  struct resource *resource;
};

#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))

#endif
