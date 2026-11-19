// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * thermal_pins.c
 *
 * The thermal driver's pin tables (thermal_pins.h).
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
#include "thermal_pins.h"

const struct pin_config thermal_pin_configs[THERMAL_NUM_GPIO_PINS] = {
  [PIN_WATER_PUMP]      = {"water-pump-gpio",      GPIOF_OUT_INIT_HIGH}, /* pump should be on at start */
  [PIN_WATER_HEATER]    = {"water-heater-gpio",    GPIOF_OUT_INIT_LOW},
  [PIN_TEC]             = {"tec-gpio",             GPIOF_OUT_INIT_LOW},
  [PIN_INTAKE1_TACH]    = {"intake1-tach-gpio",    GPIOF_IN},
  [PIN_INTAKE2_TACH]    = {"intake2-tach-gpio",    GPIOF_IN},
  [PIN_EXHAUST_TACH]    = {"exhaust-tach-gpio",    GPIOF_IN},
};

DEFINE_PIN_CHANGE_SET(thermal_safe_pin_changes,
  {PIN_WATER_HEATER, 0},
  {PIN_TEC, 0},
);
