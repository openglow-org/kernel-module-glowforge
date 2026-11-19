/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * tests/hostinc/linux/gpio.h
 *
 * The host's stand-in for what src/io.h takes from <linux/gpio.h>, so the
 * pin tables (src/cnc_pins.c, src/thermal_pins.c) build in the host test:
 * the kernel's fixed-width types and the request flags, with the values
 * linux-fslc 6.12 gives them (include/linux/gpio.h), and the I/O address
 * space annotation, empty outside sparse (include/linux/compiler_types.h).
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef TESTS_HOSTINC_LINUX_GPIO_H_
#define TESTS_HOSTINC_LINUX_GPIO_H_

#include <stddef.h>
#include <stdint.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define GPIOF_IN            ((1 << 0))
#define GPIOF_OUT_INIT_LOW  ((0 << 0) | (0 << 1))
#define GPIOF_OUT_INIT_HIGH ((0 << 0) | (1 << 1))

#define __iomem

#endif
