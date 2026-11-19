// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * pin_tables_test.c
 *
 * Host-side test for the pin tables that define every safe state
 * (src/cnc_pins.c, src/thermal_pins.c) and for what applies them
 * (io_change_pins, src/io.c), built against the host stand-ins in
 * hostinc/:
 *
 *   - a set is applied entry by entry, in order: a HI_Z entry makes its
 *     line an input and never drives it, any other drives its line to its
 *     level;
 *   - each stepper fault is read on its own driver's fault line;
 *   - the stop set and the shutdown set (the shutdown set is also the
 *     panic, die, disable and reboot set) each park FIRE high-impedance
 *     and drive LASER_ON_HEAD, CHG_PUMP and every STEP low;
 *   - the shutdown set also asserts the laser latch reset and takes the
 *     stepper drivers into reset and sleep with every enable off;
 *   - the startup set takes the drivers out of reset and sleep with every
 *     enable on, and the stop set leaves those lines and the latch reset
 *     alone: idle keeps the drivers an enable gave it;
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

/* The lines that take the stepper drivers out of reset or back into it,
 * and the laser latch's reset beside them. */
static const pin_id driver_pins[] = {
  PIN_STEP_RESET, PIN_STEP_SLEEP, PIN_X_ENABLE, PIN_Y1_ENABLE, PIN_Y2_ENABLE, PIN_Z_ENABLE,
  PIN_LASER_LATCH_RESET
};

/* Idle has the stepper drivers out of reset: the startup set, which an
 * enable's power-on applies and no run start does, takes them out of reset
 * and sleep with every enable on (X and Y active low, Z active high), and
 * the stop set, which every stop but a disable's takes, leaves each of
 * those lines and the latch reset alone. A stop set that reset the drivers
 * would leave idle unable to move, and would reset a driver that latched a
 * fault. The startup set leaves the latch reset alone as well. */
static void test_idle_keeps_the_drivers(void)
{
  size_t i;

  CHECK(set_value(cnc_startup_pin_changes, PIN_STEP_RESET) == 1);
  CHECK(set_value(cnc_startup_pin_changes, PIN_STEP_SLEEP) == 1);
  CHECK(set_value(cnc_startup_pin_changes, PIN_X_ENABLE) == 0);
  CHECK(set_value(cnc_startup_pin_changes, PIN_Y1_ENABLE) == 0);
  CHECK(set_value(cnc_startup_pin_changes, PIN_Y2_ENABLE) == 0);
  CHECK(set_value(cnc_startup_pin_changes, PIN_Z_ENABLE) == 1);
  /* The charge pump's line stays low: an edge on it would feed the HV
   * watchdog's one-shot once. */
  CHECK(set_value(cnc_startup_pin_changes, PIN_CHARGE_PUMP) == 0);
  CHECK(set_value(cnc_startup_pin_changes, PIN_LASER_LATCH_RESET) == ABSENT);
  for (i = 0; i < sizeof(driver_pins) / sizeof(driver_pins[0]); i++) {
    CHECK(set_value(cnc_stop_pin_changes, driver_pins[i]) == ABSENT);
  }
}

/* FIRE is driven only by a run with the latch unlocked: no set gives it a
 * level, the startup set included. */
static void test_no_set_drives_fire(void)
{
  CHECK(set_value(cnc_startup_pin_changes, PIN_LASER_ON) == ABSENT);
  CHECK(set_value(cnc_stop_pin_changes, PIN_LASER_ON) == HI_Z);
  CHECK(set_value(cnc_shutdown_pin_changes, PIN_LASER_ON) == HI_Z);
}

/* What io_change_pins (src/io.c, built here whole) does to the lines,
 * through the host's two GPIO direction calls: each line as the last call
 * left it, and the calls in order. The GPIO numbers are not the pin
 * indices, so a line reached by its index is seen. */
enum { LINE_UNTOUCHED = -2, LINE_INPUT = -1 };
#define GPIO_OF(pid) (NUM_GPIO_PINS - 1 - (pid))
static int gpios[NUM_GPIO_PINS];
static int line[NUM_GPIO_PINS];   /* by GPIO number: LINE_UNTOUCHED, LINE_INPUT, or the level driven */
static unsigned called[64];
static size_t calls;

static void line_call(unsigned gpio, int state)
{
  if (gpio < NUM_GPIO_PINS) {
    line[gpio] = state;
  }
  if (calls < sizeof(called) / sizeof(called[0])) {
    called[calls] = gpio;
  }
  calls++;
}
int gpio_direction_output(unsigned gpio, int value) { line_call(gpio, value); return 0; }
int gpio_direction_input(unsigned gpio) { line_call(gpio, LINE_INPUT); return 0; }

static void apply(const struct pin_change_set *s)
{
  int i;
  for (i = 0; i < NUM_GPIO_PINS; i++) {
    gpios[i] = GPIO_OF(i);
    line[i] = LINE_UNTOUCHED;
  }
  calls = 0;
  io_change_pins(gpios, NUM_GPIO_PINS, s);
}

/* A set as io_change_pins applies it: one call per entry, in the set's
 * order, each on its pin's GPIO; a HI_Z entry makes its line an input and
 * never drives it, any other entry drives its line to its level, and a
 * line the set does not name is not touched. */
static void check_applied(const struct pin_change_set *s)
{
  size_t i;
  int pid;

  apply(s);
  CHECK(calls == s->len);
  for (i = 0; i < s->len && i < calls; i++) {
    CHECK(called[i] == (unsigned)GPIO_OF(s->changes[i].pid));
  }
  for (pid = 0; pid < NUM_GPIO_PINS; pid++) {
    int v = set_value(s, pid);
    CHECK(line[GPIO_OF(pid)] == (v == ABSENT ? LINE_UNTOUCHED : v == HI_Z ? LINE_INPUT : v));
  }
}

/* Every pin set ends in io_change_pins. The three sets land whole: a stop
 * leaves FIRE an input and the drivers' reset untouched; an enable's
 * startup set drives reset high; the shutdown set drives it low and leaves
 * FIRE an input. An entry whose pin is out of range is skipped, and the
 * entries after it still land. */
static void test_sets_reach_the_lines(void)
{
  static const struct pin_change stray[] = {
    {NUM_GPIO_PINS, 1}, {-1, 1}, {PIN_CHARGE_PUMP, 0}
  };
  static const struct pin_change_set stray_set = { stray, sizeof(stray) / sizeof(stray[0]) };

  check_applied(cnc_stop_pin_changes);
  CHECK(line[GPIO_OF(PIN_LASER_ON)] == LINE_INPUT);
  CHECK(line[GPIO_OF(PIN_STEP_RESET)] == LINE_UNTOUCHED);
  check_applied(cnc_startup_pin_changes);
  CHECK(line[GPIO_OF(PIN_STEP_RESET)] == 1);
  CHECK(line[GPIO_OF(PIN_LASER_ON)] == LINE_UNTOUCHED);
  check_applied(cnc_shutdown_pin_changes);
  CHECK(line[GPIO_OF(PIN_STEP_RESET)] == 0);
  CHECK(line[GPIO_OF(PIN_LASER_ON)] == LINE_INPUT);

  apply(&stray_set);
  CHECK(calls == 1 && called[0] == (unsigned)GPIO_OF(PIN_CHARGE_PUMP));
  CHECK(line[GPIO_OF(PIN_CHARGE_PUMP)] == 0);
}

/* The fault line each stepper fault is read on. */
static void test_fault_lines(void)
{
  CHECK(NUM_STEPPER_FAULT_SIGNALS == NUM_FAULT_CONDITIONS);
  CHECK(stepper_fault_gpios[FAULT_X] == PIN_X_FAULT);
  CHECK(stepper_fault_gpios[FAULT_Y1] == PIN_Y1_FAULT);
  CHECK(stepper_fault_gpios[FAULT_Y2] == PIN_Y2_FAULT);
  CHECK(pin_configs[PIN_X_FAULT].flags == GPIOF_IN);
  CHECK(pin_configs[PIN_Y1_FAULT].flags == GPIOF_IN);
  CHECK(pin_configs[PIN_Y2_FAULT].flags == GPIOF_IN);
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

/* The script's pins: the table names each pin of the SDMA pin set once,
 * at a distinct bit; the probe's check takes the bank only when every
 * line sits on one controller at the script's bit, by its tree offset and
 * by its GPIO number, and names the first line that does not. */
static void test_sdma_pins(void)
{
  struct cnc_sdma_slot s[CNC_SDMA_NUM_PINS];
  pin_set seen = 0;
  uint32_t bits = 0, bank = 0;
  unsigned int i, bad = 99;

  for (i = 0; i < CNC_SDMA_NUM_PINS; i++) {
    CHECK(!(seen & (1ULL << cnc_sdma_pins[i].pid)));
    CHECK(!(bits & (1u << cnc_sdma_pins[i].bit)));
    seen |= 1ULL << cnc_sdma_pins[i].pid;
    bits |= 1u << cnc_sdma_pins[i].bit;
    s[i].bank = 0x0209c000u + 0x4000u;
    s[i].offset = s[i].gpio_bit = s[i].want = cnc_sdma_pins[i].bit;
  }
  CHECK(seen == cnc_sdma_pin_set);
  CHECK(cnc_sdma_slots_errno(s, CNC_SDMA_NUM_PINS, &bank, &bad) == 0 && bank == 0x020a0000u);

  s[3].bank = 0x020a4000u;
  CHECK(cnc_sdma_slots_errno(s, CNC_SDMA_NUM_PINS, &bank, &bad) == -EINVAL && bad == 3);
  s[3].bank = s[0].bank;
  s[5].offset = s[5].want + 1u;
  CHECK(cnc_sdma_slots_errno(s, CNC_SDMA_NUM_PINS, &bank, &bad) == -EINVAL && bad == 5);
  s[5].offset = s[5].want;
  s[8].gpio_bit = s[8].want - 1u;
  CHECK(cnc_sdma_slots_errno(s, CNC_SDMA_NUM_PINS, &bank, &bad) == -EINVAL && bad == 8);
  CHECK(cnc_sdma_slots_errno(s, 0, &bank, &bad) == -EINVAL);
}

int main(void)
{
  test_sdma_pins();
  test_stop_and_shutdown();
  test_idle_keeps_the_drivers();
  test_no_set_drives_fire();
  test_sets_reach_the_lines();
  test_fault_lines();
  test_thermal_safe();
  test_requested_levels();

  if (failures) {
    fprintf(stderr, "pin_tables_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("pin_tables_test: all passed\n");
  return 0;
}
