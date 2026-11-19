// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * pin_tables_test.c
 *
 * Host-side test for the pin tables that define every safe state
 * (src/cnc_pins.c, src/thermal_pins.c), built against the host stand-ins
 * in hostinc/:
 *
 *   - the stop set and the shutdown set (the shutdown set is also the
 *     panic, die, disable and reboot set) each park FIRE high-impedance
 *     and drive LASER_ON_HEAD, CHG_PUMP and every STEP low;
 *   - the shutdown set also asserts the laser latch reset and takes the
 *     stepper drivers into reset and sleep with every enable off;
 *   - no set drives FIRE: only a run with the latch unlocked does;
 *   - the thermal safe set takes the heater and the TEC low and leaves the
 *     pump alone;
 *   - every safety pin is requested at its safe level (FIRE an input, the
 *     latch resets set, CHG_PUMP, LASER_ON_HEAD, the heater and the TEC
 *     low, the drivers off), and the pump on, as U-Boot leaves it: the
 *     pump runs whenever the machine is on.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "cnc_pins.h"
#include "thermal_pins.h"

#include <stdio.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

#define ABSENT (-1)

/* The level a set leaves on @pid (io_change_pins applies the entries in
 * order, so the last entry for a pin wins): 0, 1, HI_Z, or ABSENT. */
static int set_value(const struct pin_change_set *s, pin_id pid)
{
  int v = ABSENT;
  size_t i;
  for (i = 0; i < s->len; i++) {
    if (s->changes[i].pid == pid) {
      v = s->changes[i].value;
    }
  }
  return v;
}

static const pin_id steps[] = { PIN_X_STEP, PIN_Y1_STEP, PIN_Y2_STEP, PIN_Z_STEP };

/* What a stop and a shutdown both leave: FIRE parked, the head's laser
 * signal and the charge pump low, no step edge. */
static void check_parks_emission(const struct pin_change_set *s)
{
  size_t i;
  CHECK(set_value(s, PIN_LASER_ON) == HI_Z);
  CHECK(set_value(s, PIN_LASER_ON_HEAD) == 0);
  CHECK(set_value(s, PIN_CHARGE_PUMP) == 0);
  for (i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
    CHECK(set_value(s, steps[i]) == 0);
  }
}

static void test_stop_and_shutdown(void)
{
  check_parks_emission(cnc_stop_pin_changes);
  check_parks_emission(cnc_shutdown_pin_changes);

  /* The shutdown set adds the latch reset (1: the button latch set) and
   * the drivers off: in reset, asleep, every enable off (X and Y active
   * low, Z active high). */
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_LASER_LATCH_RESET) == 1);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_STEP_RESET) == 0);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_STEP_SLEEP) == 0);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_X_ENABLE) == 1);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_Y1_ENABLE) == 1);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_Y2_ENABLE) == 1);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_Z_ENABLE) == 0);
}

/* FIRE is driven only by a run with the latch unlocked: no set gives it a
 * level, the startup set included. */
static void test_no_set_drives_fire(void)
{
  CHECK(set_value(cnc_startup_pin_changes, PIN_LASER_ON) == ABSENT);
  CHECK(set_value(cnc_stop_pin_changes, PIN_LASER_ON) == HI_Z);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_LASER_ON) == HI_Z);
}

static void test_thermal_safe(void)
{
  CHECK(set_value(thermal_safe_pin_changes, PIN_WATER_HEATER) == 0);
  CHECK(set_value(thermal_safe_pin_changes, PIN_TEC) == 0);
  CHECK(set_value(thermal_safe_pin_changes, PIN_WATER_PUMP) == ABSENT);
}

/* The level each safety pin has from its request to the first change. */
static void test_requested_levels(void)
{
  CHECK(pin_configs[PIN_LASER_ON].flags == GPIOF_IN);
  CHECK(pin_configs[PIN_LASER_ON_HEAD].flags == GPIOF_OUT_INIT_LOW);
  CHECK(pin_configs[PIN_CHARGE_PUMP].flags == GPIOF_OUT_INIT_LOW);
  CHECK(pin_configs[PIN_LASER_LATCH_RESET].flags == GPIOF_OUT_INIT_HIGH);
  CHECK(pin_configs[PIN_INTERLOCK_LATCH_RESET].flags == GPIOF_OUT_INIT_HIGH);
  CHECK(pin_configs[PIN_STEP_RESET].flags == GPIOF_OUT_INIT_LOW);
  CHECK(pin_configs[PIN_STEP_SLEEP].flags == GPIOF_OUT_INIT_LOW);
  CHECK(pin_configs[PIN_X_ENABLE].flags == GPIOF_OUT_INIT_HIGH);
  CHECK(pin_configs[PIN_Y1_ENABLE].flags == GPIOF_OUT_INIT_HIGH);
  CHECK(pin_configs[PIN_Y2_ENABLE].flags == GPIOF_OUT_INIT_HIGH);
  CHECK(pin_configs[PIN_Z_ENABLE].flags == GPIOF_OUT_INIT_LOW);
  CHECK(thermal_pin_configs[PIN_WATER_HEATER].flags == GPIOF_OUT_INIT_LOW);
  CHECK(thermal_pin_configs[PIN_TEC].flags == GPIOF_OUT_INIT_LOW);
  CHECK(thermal_pin_configs[PIN_WATER_PUMP].flags == GPIOF_OUT_INIT_HIGH);
}

int main(void)
{
  test_stop_and_shutdown();
  test_no_set_drives_fire();
  test_thermal_safe();
  test_requested_levels();

  if (failures) {
    fprintf(stderr, "pin_tables_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("pin_tables_test: all passed\n");
  return 0;
}
