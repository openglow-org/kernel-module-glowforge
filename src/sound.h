/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * sound.h
 *
 * The speaker's driver (sound.c).
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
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

#ifndef KERNEL_SRC_SOUND_H_
#define KERNEL_SRC_SOUND_H_

#include <linux/platform_device.h>

int sound_probe(struct platform_device *pdev);

void sound_remove(struct platform_device *pdev);

void sound_shutdown(struct platform_device *pdev);

#endif
