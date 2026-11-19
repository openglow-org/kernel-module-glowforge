/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * thermal_pins.h
 *
 * The thermal driver's GPIO pins: each one's device tree name and the
 * direction and level it is requested with, and the pin changes of the
 * safe state. The tables build on the host too, for the pin-table test.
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
#ifndef KERNEL_SRC_THERMAL_PINS_H_
#define KERNEL_SRC_THERMAL_PINS_H_

#include "io.h"

enum {
  PIN_WATER_PUMP,
  PIN_WATER_HEATER,
  PIN_TEC,
  PIN_INTAKE1_TACH,
  PIN_INTAKE2_TACH,
  PIN_EXHAUST_TACH,
  THERMAL_NUM_GPIO_PINS
};

/** Each pin's device tree name, and its direction and level at the
 *  request. */
extern const struct pin_config thermal_pin_configs[THERMAL_NUM_GPIO_PINS];

/** The safe state's pin changes: the heat sources de-energized. */
extern const struct pin_change_set *thermal_safe_pin_changes;

#endif
