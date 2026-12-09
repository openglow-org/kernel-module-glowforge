// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ledtrig_smooth_test.c
 *
 * Host-side test for the "smooth" LED trigger's fade
 * (src/ledtrig_smooth_fade.h): a settled LED's target reads back the level
 * that was written and the LED stands on it. Every button pattern the
 * machine's writers use (forgectrl's, the GRBL controller's, the cloud
 * client's), put out at every step of its cycle, settles dark with its target
 * at 0; a fade from dark to any level at any of their speeds settles on that
 * level, 255 included. The attribute writes are replayed in the writers'
 * order, each followed by the step its store handler takes. A step whose
 * corrected brightness equals the last one sent sends nothing
 * (smooth_send_due). A pulse swings between the written target and 0: the
 * target reads back as written at every step, no channel rises past it, and
 * the channels of the breathing white keep the proportions of their targets.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "ledtrig_smooth_fade.h"

#include <stdio.h>

static int failures = 0;

#define CHECK(cond, ...) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
    fprintf(stderr, __VA_ARGS__); \
    fprintf(stderr, "\n"); \
    failures++; \
  } \
} while (0)

/* One LED as the driver runs it: the fade, whether its timer is armed, and
 * the level it shows. */
struct led {
  struct smooth_fade f;
  bool timer;
  int level;
};

static void step(struct led *l)
{
  l->timer = smooth_step(&l->f, &l->level);
}

/* The store handlers: each write, then the step it takes. */
static void wr_target(struct led *l, unsigned int v) { smooth_set_target(&l->f, v); step(l); }
static void wr_speed(struct led *l, unsigned int v) { smooth_set_speed(&l->f, v); step(l); }
static void wr_pulse_on(struct led *l, int ms)
{
  if (smooth_set_pulse_periods(&l->f, ms / SMOOTH_MSECS_PER_UPDATE, l->f.pulse_off_count))
    step(l);
}
static void wr_pulse_off(struct led *l, int ms)
{
  if (smooth_set_pulse_periods(&l->f, l->f.pulse_on_count, ms / SMOOTH_MSECS_PER_UPDATE))
    step(l);
}

/* A pattern as every writer puts it on one LED: the pulse stopped, the speed,
 * the target, then the pulse when there is one. */
static void pattern(struct led *l, unsigned int level, int on_ms, int off_ms, unsigned int speed)
{
  wr_pulse_on(l, 0);
  wr_pulse_off(l, 0);
  wr_speed(l, speed);
  wr_target(l, level);
  if (on_ms && level) {
    wr_pulse_on(l, on_ms);
    wr_pulse_off(l, off_ms);
  }
}

/* The timer's steps: n of them, or until it stops. */
static void run(struct led *l, int n)
{
  for (int i = 0; i < n && l->timer; i++)
    step(l);
}

/* Steps until the fade settles; false if it does not within 60 s. */
static bool settle(struct led *l)
{
  run(l, 60000 / SMOOTH_MSECS_PER_UPDATE);
  return !l->timer;
}

/* The patterns on one LED channel: forgectrl's (led.c), the GRBL
 * controller's (glowforge_laser.c button_lamp), the cloud client's
 * (gfhardware/leds.py). */
static const struct { const char *name; unsigned int level; int on, off; unsigned int speed; } patterns[] = {
  { "amber, red",          255,  350,  350, 160 },
  { "amber, green",        110,  350,  350, 160 },
  { "red flash",           255, 1000, 1000, 160 },
  { "teal, green",         180, 1400, 1400,  16 },
  { "teal, blue",          200, 1400, 1400,  16 },
  { "breathing white, red", 200, 1800, 1800, 12 },
  { "breathing white, green and blue", 255, 1800, 1800, 12 },
  { "solid white",         255,    0,    0,  64 },
  { "solid green, blue",    40,    0,    0,  64 },
};

/* Any pattern, put out at any step of its cycle, settles dark: target 0,
 * nothing shown. Replaced at any step by a solid light, the dark stretch of
 * a pulse included, it settles on that light. */
static void test_put_out_reads_zero(void)
{
  for (unsigned int p = 0; p < sizeof(patterns) / sizeof(patterns[0]); p++) {
    int cycle = (patterns[p].on + patterns[p].off) / SMOOTH_MSECS_PER_UPDATE;
    int steps = cycle ? cycle : 100;
    int bad = 0, bad_solid = 0;
    for (int at = 0; at < steps; at++) {
      struct led l;
      smooth_fade_rest(&l.f, 0);
      l.timer = false;
      pattern(&l, patterns[p].level, patterns[p].on, patterns[p].off, patterns[p].speed);
      run(&l, 2 * steps + at);              /* a cycle and more, then the put-out */
      pattern(&l, 0, 0, 0, 64);
      bool settled = settle(&l);
      if (!settled || smooth_target(&l.f) != 0 || l.level != 0) {
        if (!bad++)
          fprintf(stderr, "  %s put out at step %d: settled %d, target %d, level %d\n",
                  patterns[p].name, at, settled, smooth_target(&l.f), l.level);
      }
      smooth_fade_rest(&l.f, 0);
      l.timer = false;
      pattern(&l, patterns[p].level, patterns[p].on, patterns[p].off, patterns[p].speed);
      run(&l, 2 * steps + at);
      pattern(&l, 255, 0, 0, 64);
      settled = settle(&l);
      if (!settled || smooth_target(&l.f) != 255 || l.level != 255) {
        if (!bad_solid++)
          fprintf(stderr, "  %s made solid at step %d: settled %d, target %d, level %d\n",
                  patterns[p].name, at, settled, smooth_target(&l.f), l.level);
      }
    }
    CHECK(bad == 0, "%s: %d of %d put-outs did not settle at target 0", patterns[p].name, bad, steps);
    CHECK(bad_solid == 0, "%s: %d of %d changes to a solid light did not settle on it", patterns[p].name,
          bad_solid, steps);
  }
}

/* A fade from dark to any level, at any writer's speed, settles on that
 * level: the target reads back as written and the LED shows it. */
static void test_fade_settles_on_its_level(void)
{
  static const unsigned int speeds[] = { 12, 16, 64, 160 };
  for (unsigned int s = 0; s < sizeof(speeds) / sizeof(speeds[0]); s++) {
    int bad = 0, first = -1, got_t = 0, got_l = 0;
    for (unsigned int v = 0; v <= 255; v++) {
      struct led l;
      smooth_fade_rest(&l.f, 0);
      l.timer = false;
      pattern(&l, v, 0, 0, speeds[s]);
      bool settled = settle(&l);
      if (!settled || smooth_target(&l.f) != (int)v || l.level != (int)v) {
        if (first < 0) { first = (int)v; got_t = smooth_target(&l.f); got_l = l.level; }
        bad++;
      }
    }
    CHECK(bad == 0, "speed %u: %d levels did not settle on themselves (first %d: target %d, level %d)",
          speeds[s], bad, first, got_t, got_l);
  }
}

/* A pulse's slow stretches send nothing twice: over two cycles of the
 * breathing pattern (patterns[5]), a step is sent only when the brightness
 * it corrects to (smooth_correction, as the module sends it) differs from
 * the last one sent, the first step always. */
static void test_same_level_not_sent(void)
{
  struct led l;
  struct smooth_sent sent;
  int cycle = (patterns[5].on + patterns[5].off) / SMOOTH_MSECS_PER_UPDATE;
  int sends = 0, last = -1, repeat = 0;

  smooth_fade_rest(&l.f, 0);
  l.timer = false;
  smooth_sent_reset(&sent);
  pattern(&l, patterns[5].level, patterns[5].on, patterns[5].off, patterns[5].speed);
  for (int i = 0; i < 2 * cycle; i++) {
    step(&l);
    if (smooth_send_due(&sent, (int)smooth_correction[l.level])) {
      repeat += ((int)smooth_correction[l.level] == last);
      last = (int)smooth_correction[l.level];
      sends++;
    }
  }
  CHECK(sends > 0 && sends < 2 * cycle && repeat == 0,
        "%d sends over %d steps, %d repeated", sends, 2 * cycle, repeat);
}

/* A pulse swings between the written target and 0. Every pulsing pattern,
 * over its third cycle: the target reads back as written at every step and
 * the level never passes it; a pattern at speed 160 comes within four
 * counts of its target and of 0. The breathing white's two levels (patterns[5] and [6]), stepped
 * together, keep the proportion of their targets to within a count. */
static void test_pulse_swings_to_its_target(void)
{
  for (unsigned int p = 0; p < sizeof(patterns) / sizeof(patterns[0]); p++) {
    int cycle = (patterns[p].on + patterns[p].off) / SMOOTH_MSECS_PER_UPDATE;
    int want = (int)patterns[p].level, hi = -1, lo = 256, misread = 0;
    struct led l;
    if (!cycle)
      continue;
    smooth_fade_rest(&l.f, 0);
    l.timer = false;
    pattern(&l, patterns[p].level, patterns[p].on, patterns[p].off, patterns[p].speed);
    run(&l, 2 * cycle);
    for (int i = 0; i < cycle; i++) {
      step(&l);
      misread += (smooth_target(&l.f) != want);
      if (l.level > hi) hi = l.level;
      if (l.level < lo) lo = l.level;
    }
    CHECK(misread == 0 && l.timer, "%s: target misread at %d of %d steps, timer %d",
          patterns[p].name, misread, cycle, l.timer);
    CHECK(hi <= want && hi > lo, "%s: swings %d to %d, target %d", patterns[p].name, lo, hi, want);
    if (patterns[p].speed == 160)
      CHECK(hi > want - 4 && lo < 4, "%s: swings %d to %d, target %d", patterns[p].name, lo, hi, want);
  }

  struct led r, g;
  int cycle = (patterns[5].on + patterns[5].off) / SMOOTH_MSECS_PER_UPDATE;
  int worst = 0, peak = 0;
  smooth_fade_rest(&r.f, 0);
  smooth_fade_rest(&g.f, 0);
  r.timer = g.timer = false;
  pattern(&r, patterns[5].level, patterns[5].on, patterns[5].off, patterns[5].speed);
  pattern(&g, patterns[6].level, patterns[6].on, patterns[6].off, patterns[6].speed);
  for (int i = 0; i < 3 * cycle; i++) {
    step(&r);
    step(&g);
    int off = r.level * (int)patterns[6].level - g.level * (int)patterns[5].level;
    if (off < 0) off = -off;
    if (off > worst) worst = off;
    if (g.level > peak) peak = g.level;
  }
  CHECK(worst < 2 * (int)patterns[6].level && peak > 128,
        "breathing white: red off its proportion of green by %d (a count is %d), green peaks at %d",
        worst, (int)patterns[6].level, peak);
}

int main(void)
{
  test_pulse_swings_to_its_target();
  test_put_out_reads_zero();
  test_fade_settles_on_its_level();
  test_same_level_not_sent();
  if (failures) {
    fprintf(stderr, "ledtrig_smooth_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("ledtrig_smooth_test: ok\n");
  return 0;
}
