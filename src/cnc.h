/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc.h
 *
 * Drives the stepper motors and laser.
 *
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
 *
 * The step, direction, and laser enable pins are controlled by an SDMA script;
 * this subsystem is responsible for overseeing the operation of
 * the SDMA engine, the periodic interval timer (EPIT) that drives it,
 * and the GPIO port settings.
 */

#ifndef KERNEL_SRC_CNC_H_
#define KERNEL_SRC_CNC_H_

#include <linux/platform_device.h>

int cnc_probe(struct platform_device *pdev);

void cnc_remove(struct platform_device *pdev);

void cnc_shutdown(struct platform_device *pdev);

struct sound_gate_ops;

/**
 * A sound's start, through the engine's gate (sound_gate.h): 0 with the
 * sound's hardware started by @ops->start, -EBUSY while a run plays or a
 * run start holds the claim, -ENODEV with no engine probed. A sound plays
 * only under a probed engine, whose run starts silence it.
 */
int cnc_sound_start(const struct sound_gate_ops *ops, void *ctx);

/**
 * The sound's own end: @ops->finish runs under the gate, and the gate opens
 * when it says the hardware stopped. With @cut the sound stops now.
 */
void cnc_sound_end(void *ctx, bool cut);

#endif
