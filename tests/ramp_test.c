// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ramp_test.c
 *
 * Host-side test for the controlled acceleration and deceleration and the
 * resume's lead (src/cnc_ramp.h). The ramp timer applies these step
 * functions, and the resume refusal uses the length they give. The cases
 * pin:
 *
 *   - a deceleration never falls below the floor (a saturating step, never
 *     an unsigned underflow);
 *   - an acceleration never passes the step frequency, and ends there;
 *   - the bytes an acceleration plays below the step frequency, at the
 *     ticks and ramps the machine runs: a 10 kHz print and a 28160 Hz print
 *     at the kernel's default ramp and at the fastest one;
 *   - a resume whose lead ends inside that acceleration is refused, and a
 *     lead of 0 (forward with the laser off) never is;
 *   - the bytes a deceleration plays, as the ramp timer plays it: the step
 *     frequency's interval, each saturating step's, and the floor's;
 *   - a controlled stop's start: a stop during the acceleration starts the
 *     deceleration from where the ramp is, a stop at speed from the step
 *     frequency, and a stop during a deceleration changes nothing;
 *   - a ramp's age: 0 while one is under way, none before the first one
 *     ends, the time since the last end otherwise, never negative or
 *     wrapped.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "cnc_ramp.h"

#include <stdio.h>
#include <stdlib.h>

/* The ramp rate over the updates per second: the per-update delta. */
#define DEFAULT_DELTA (125000u / CNC_RAMP_UPDATES_PER_SEC)   /* 1250 Hz */
#define FASTEST_DELTA (500000u / CNC_RAMP_UPDATES_PER_SEC)   /* 5000 Hz */

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* From 10 kHz at the default ramp: 8750 ... 1250, then the floor, never
 * below it, whatever is left of the last step. */
static void test_decel_saturates_at_the_floor(void)
{
  uint32_t f = 10000u;
  unsigned updates = 0;

  while (f > CNC_RAMP_MIN_HZ && updates < 100u) {
    f = cnc_ramp_decel_next(f, DEFAULT_DELTA);
    updates++;
    CHECK(f >= CNC_RAMP_MIN_HZ);
  }
  CHECK(f == CNC_RAMP_MIN_HZ);
  CHECK(updates == 8u);
  CHECK(cnc_ramp_decel_next(1000u, FASTEST_DELTA) == CNC_RAMP_MIN_HZ);
  CHECK(cnc_ramp_decel_next(CNC_RAMP_MIN_HZ, FASTEST_DELTA) == CNC_RAMP_MIN_HZ);
}

/* The last step lands on the step frequency and ends the acceleration;
 * the one before it does neither. */
static void test_accel_is_clamped_at_the_step_frequency(void)
{
  bool done = true;

  CHECK(cnc_ramp_accel_next(8400u, DEFAULT_DELTA, 10000u, &done) == 9650u);
  CHECK(!done);
  CHECK(cnc_ramp_accel_next(9650u, DEFAULT_DELTA, 10000u, &done) == 10000u);
  CHECK(done);
}

/* 900, 2150, ... 9650 Hz for 10 ms each, each interval counted whole:
 * 424 bytes to 10 kHz; 3091 to the captured 28160 Hz print tick, where the
 * shipped lead of 1950 ends at 22150 Hz; 68 and 804 at the fastest ramp. */
static void test_accel_length(void)
{
  CHECK(cnc_ramp_accel_bytes(10000u, DEFAULT_DELTA) == 424u);
  CHECK(cnc_ramp_accel_bytes(28160u, DEFAULT_DELTA) == 3091u);
  CHECK(cnc_ramp_accel_bytes(10000u, FASTEST_DELTA) == 68u);
  CHECK(cnc_ramp_accel_bytes(28160u, FASTEST_DELTA) == 804u);
  /* No ramp reaches any step frequency: no lead covers it. */
  CHECK(cnc_ramp_accel_bytes(10000u, 0u) == ~(uint32_t)0u);
}

/* A lead that ends inside the acceleration is refused; one that covers it,
 * and a lead of 0, run. */
static void test_a_short_lead_is_refused(void)
{
  CHECK(cnc_resume_lead_errno(423u, 10000u, DEFAULT_DELTA) == -ERANGE);
  CHECK(cnc_resume_lead_errno(424u, 10000u, DEFAULT_DELTA) == 0);
  CHECK(cnc_resume_lead_errno(1u, 10000u, DEFAULT_DELTA) == -ERANGE);
  CHECK(cnc_resume_lead_errno(1950u, 28160u, DEFAULT_DELTA) == -ERANGE);
  CHECK(cnc_resume_lead_errno(1950u, 28160u, FASTEST_DELTA) == 0);
  CHECK(cnc_resume_lead_errno(0u, 28160u, DEFAULT_DELTA) == 0);
  CHECK(cnc_resume_lead_errno(0u, 10000u, 0u) == 0);
  CHECK(cnc_resume_lead_errno(30000u, 10000u, 0u) == -ERANGE);
}

/* From 10 kHz at the default ramp: 10000, 8750, ... 1250 Hz, then the
 * floor, 10 ms each, each interval counted whole: 461 bytes (459 played
 * exactly). From the captured 28160 Hz tick, 3331; from the slowest step
 * frequency, its own interval and the floor's, 19. No ramp never reaches
 * the floor: no history covers it. */
static void test_decel_length(void)
{
  CHECK(cnc_ramp_decel_bytes(10000u, DEFAULT_DELTA) == 461u);
  CHECK(cnc_ramp_decel_bytes(28160u, DEFAULT_DELTA) == 3331u);
  CHECK(cnc_ramp_decel_bytes(1000u, FASTEST_DELTA) == 19u);
  CHECK(cnc_ramp_decel_bytes(10000u, 0u) == ~(uint32_t)0u);
}

/* A stop during the acceleration ramp starts the deceleration there, from
 * the frequency the ramp reached; a stop at speed from the step frequency;
 * a stop during a deceleration changes nothing. */
static void test_decel_start(void)
{
  CHECK(cnc_decel_from(true, false) == CNC_DECEL_FROM_RAMP);
  CHECK(cnc_decel_from(false, false) == CNC_DECEL_FROM_STEP);
  CHECK(cnc_decel_from(false, true) == CNC_DECEL_UNDER_WAY);
}

/* The ramp's age: 0 while one is under way whatever the last end was,
 * none before the first end, the time since the end otherwise, held to
 * 0 .. none. */
static void test_ramp_age(void)
{
  CHECK(cnc_ramp_age_ms(true, true, 5000) == 0u);
  CHECK(cnc_ramp_age_ms(true, false, 0) == 0u);
  CHECK(cnc_ramp_age_ms(false, false, 0) == CNC_RAMP_AGE_NONE);
  CHECK(cnc_ramp_age_ms(false, true, 250) == 250u);
  CHECK(cnc_ramp_age_ms(false, true, 0) == 0u);
  CHECK(cnc_ramp_age_ms(false, true, -3) == 0u);
  CHECK(cnc_ramp_age_ms(false, true, (int64_t)1 << 40) == CNC_RAMP_AGE_NONE);
}

int main(void)
{
  test_ramp_age();
  test_decel_start();
  test_decel_saturates_at_the_floor();
  test_accel_is_clamped_at_the_step_frequency();
  test_accel_length();
  test_a_short_lead_is_refused();
  test_decel_length();

  if (failures) {
    fprintf(stderr, "ramp_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("ramp_test: all checks passed\n");
  return EXIT_SUCCESS;
}
