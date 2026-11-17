// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * pwm_duty_test.c
 *
 * Host-side test for a PWM channel's duty (src/pwm_duty.h): the high time
 * of a duty fraction at the module's periods, the laser's 1,925 ns and the
 * fans' 40,000 ns, and at 100,000 ns, past the 65,536 ns where a 32-bit
 * product overflows at full duty; and the stored duty, which the channel's
 * attribute reads back, changing only when the PWM took the new one.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "pwm_duty.h"

#include <errno.h>
#include <stdio.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* 0 is off, 65535 the whole period, 32767 half of it, 1 the smallest step
 * over zero, at each period. */
static void test_duty_ns(void)
{
  static const uint32_t periods[3] = { 1925, 40000, 100000 };
  unsigned int i;

  for (i = 0; i < 3; i++) {
    uint32_t p = periods[i];
    CHECK(pwm_duty_ns(p, 0) == 0);
    CHECK(pwm_duty_ns(p, 65535) == p);
    CHECK(pwm_duty_ns(p, 32767) == p / 2);
    CHECK(pwm_duty_ns(p, 1) == (uint32_t)(((uint64_t)p * 2u) >> 16));
  }
  /* at 100,000 ns a 32-bit product would wrap: 100000 * 65536 is over 2^32 */
  CHECK(pwm_duty_ns(100000, 65535) == 100000);
  CHECK(pwm_duty_ns(100000, 49151) == 75000);
}

/* A fake PWM: it records what it was given, and answers as told. */
struct fake_pwm {
  int answer;
  int calls;
  uint32_t duty_ns, period_ns;
};

static int fake_apply(void *ctx, uint32_t duty_ns, uint32_t period_ns)
{
  struct fake_pwm *f = ctx;
  f->calls++;
  f->duty_ns = duty_ns;
  f->period_ns = period_ns;
  return f->answer;
}

/* The PWM is given the high time and the period; the duty is stored when it
 * took it, and a refusal leaves the duty in force as it was and is answered
 * with the PWM's own error. */
static void test_commit(void)
{
  struct fake_pwm f = { 0, 0, 0, 0 };
  uint16_t stored = 0;

  CHECK(pwm_duty_set(&stored, 40000, 32767, fake_apply, &f) == 0);
  CHECK(f.calls == 1 && f.duty_ns == 20000 && f.period_ns == 40000 && stored == 32767);
  f.answer = -EIO;
  CHECK(pwm_duty_set(&stored, 40000, 65535, fake_apply, &f) == -EIO);
  CHECK(f.calls == 2 && f.duty_ns == 40000 && stored == 32767);
  f.answer = 0;
  CHECK(pwm_duty_set(&stored, 40000, 0, fake_apply, &f) == 0);
  CHECK(f.duty_ns == 0 && stored == 0);
}

int main(void)
{
  test_duty_ns();
  test_commit();
  if (failures) {
    fprintf(stderr, "pwm_duty_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("pwm_duty_test: all passed\n");
  return 0;
}
