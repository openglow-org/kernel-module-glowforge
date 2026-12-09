// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * sound_test.c
 *
 * Host tests for the speaker's rules (src/sound_gate.h): the gate between
 * a run and a sound, and the feed of the PWM's sample FIFO.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 */
#include "sound_gate.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* A sound as the gate sees it: what it was asked, in order. */
struct fake_sound {
  char log[64];
  bool finish_answer;
};

static void note(struct fake_sound *s, const char *what)
{
  strncat(s->log, what, sizeof(s->log) - strlen(s->log) - 1);
}

static void fake_start(void *ctx) { note(ctx, "start;"); }
static void fake_silence(void *ctx) { note(ctx, "silence;"); }
static bool fake_finish(void *ctx, bool cut)
{
  struct fake_sound *s = ctx;
  note(s, cut ? "finish-cut;" : "finish;");
  return s->finish_answer;
}

static const struct sound_gate_ops fake_ops = {
  .start = fake_start,
  .silence = fake_silence,
  .finish = fake_finish,
};

/* No sound starts while a run plays or a run start holds the claim. */
static void test_start_refused_under_a_run(void)
{
  struct sound_gate g = { 0 };
  struct fake_sound s = { 0 };

  CHECK(sound_gate_start(&g, true, false, &fake_ops, &s) == -EBUSY);
  CHECK(sound_gate_start(&g, false, true, &fake_ops, &s) == -EBUSY);
  CHECK(sound_gate_start(&g, true, true, &fake_ops, &s) == -EBUSY);
  CHECK(!g.playing);
  CHECK(strcmp(s.log, "") == 0);
}

/* With no run, the sound's hardware starts inside the gate, once. */
static void test_start_starts_once(void)
{
  struct sound_gate g = { 0 };
  struct fake_sound s = { 0 };

  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  CHECK(g.playing);
  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  CHECK(strcmp(s.log, "start;") == 0);
}

/* A run's commit silences a playing sound, and the gate is open again
 * after; with no sound it asks nothing. */
static void test_motion_silences(void)
{
  struct sound_gate g = { 0 };
  struct fake_sound s = { 0 };

  sound_gate_motion(&g);
  CHECK(strcmp(s.log, "") == 0);
  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  sound_gate_motion(&g);
  CHECK(!g.playing);
  sound_gate_motion(&g);
  CHECK(strcmp(s.log, "start;silence;") == 0);
  /* The run plays: no sound until it ends. */
  CHECK(sound_gate_start(&g, true, false, &fake_ops, &s) == -EBUSY);
  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  CHECK(strcmp(s.log, "start;silence;start;") == 0);
}

/* The sound's own end: the gate opens when the sound says it stopped, and
 * stays held while it plays on; a cut reaches the sound as one. */
static void test_end(void)
{
  struct sound_gate g = { 0 };
  struct fake_sound s = { 0 };
  struct fake_sound other = { 0 };

  /* Nothing plays: nothing is asked. */
  sound_gate_end(&g, &s, false);
  CHECK(strcmp(s.log, "") == 0);

  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  /* Another sound's end is not this one's. */
  sound_gate_end(&g, &other, true);
  CHECK(g.playing);
  CHECK(strcmp(other.log, "") == 0);
  /* More was queued: it plays on. */
  s.finish_answer = false;
  sound_gate_end(&g, &s, false);
  CHECK(g.playing);
  s.finish_answer = true;
  sound_gate_end(&g, &s, false);
  CHECK(!g.playing);
  CHECK(strcmp(s.log, "start;finish;finish;") == 0);

  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  sound_gate_end(&g, &s, true);
  CHECK(!g.playing);
  CHECK(strcmp(s.log, "start;finish;finish;start;finish-cut;") == 0);
  /* A sound a run silenced is not asked to end. */
  CHECK(sound_gate_start(&g, false, false, &fake_ops, &s) == 0);
  sound_gate_motion(&g);
  s.log[0] = 0;
  sound_gate_end(&g, &s, false);
  CHECK(strcmp(s.log, "") == 0);
}

/* The rate from the PWM's clock, and a time in samples at it. */
static void test_rate(void)
{
  CHECK(sound_rate_hz(66000000UL, 1) == 32226);
  CHECK(sound_rate_hz(66000000UL, 2) == 16113);
  CHECK(sound_rate_hz(66000000UL, 4) == 8056);
  CHECK(sound_ms_samples(16113, 50) == 805);
  CHECK(sound_ms_samples(16113, 0) == 0);
  CHECK(sound_ms_samples(32226, SOUND_LEAD_MS_MAX) == 16113);
  CHECK(sound_ms_samples(16113, SOUND_SETTLE_MS_DEFAULT) == 2416);
  CHECK(SOUND_PERIOD_REG == 254);
}

/* The FIFO's room from the status register's count. */
static void test_fifo_room(void)
{
  CHECK(sound_fifo_room(0) == 4);
  CHECK(sound_fifo_room(1) == 3);
  CHECK(sound_fifo_room(3) == 1);
  CHECK(sound_fifo_room(4) == 0);
  CHECK(sound_fifo_room(7) == 0);
  /* The status bits above the count are not the count. */
  CHECK(sound_fifo_room(0x78 | 2) == 2);
}

/* A driver as the feed sees it: a queue, the FIFO's writes and the
 * amplifier, in order. */
struct fake_feed {
  uint8_t queue[8];
  unsigned int queued, taken;
  char log[128];
};

static bool feed_take(void *ctx, uint8_t *sample)
{
  struct fake_feed *f = ctx;
  if (f->taken == f->queued) {
    return false;
  }
  *sample = f->queue[f->taken++];
  return true;
}

static void feed_put(void *ctx, uint8_t sample)
{
  struct fake_feed *f = ctx;
  char one[8];
  snprintf(one, sizeof(one), "%u;", sample);
  strncat(f->log, one, sizeof(f->log) - strlen(f->log) - 1);
}

static void feed_amp_on(void *ctx)
{
  struct fake_feed *f = ctx;
  strncat(f->log, "amp;", sizeof(f->log) - strlen(f->log) - 1);
}

static const struct sound_feed_ops feed_ops = {
  .take = feed_take,
  .put = feed_put,
  .amp_on = feed_amp_on,
};

/* The lead plays at mid level with the amplifier off; the amplifier comes
 * on once, when the lead is spent, ahead of the queue's first sample; an
 * empty queue puts nothing and says so. */
static void test_feed(void)
{
  struct fake_feed d = { .queue = { 10, 20, 30 }, .queued = 3 };
  struct sound_feed f;

  sound_feed_init(&f, 2, 0);
  CHECK(sound_feed(&f, &feed_ops, &d, 1));
  CHECK(strcmp(d.log, "128;") == 0);
  CHECK(sound_feed(&f, &feed_ops, &d, 3));
  CHECK(strcmp(d.log, "128;128;amp;10;20;") == 0);
  CHECK(sound_feed(&f, &feed_ops, &d, 0));
  CHECK(!sound_feed(&f, &feed_ops, &d, 4));
  CHECK(strcmp(d.log, "128;128;amp;10;20;30;") == 0);
  /* More is queued: the feed goes on, the amplifier as it is. */
  d.queue[3] = 40;
  d.queued = 4;
  CHECK(sound_feed(&f, &feed_ops, &d, 1));
  CHECK(strcmp(d.log, "128;128;amp;10;20;30;40;") == 0);
}

/* With no lead the amplifier is on before the first sample. */
static void test_feed_no_lead(void)
{
  struct fake_feed d = { .queue = { 7 }, .queued = 1 };
  struct sound_feed f;

  sound_feed_init(&f, 0, 0);
  CHECK(!sound_feed(&f, &feed_ops, &d, 3));
  CHECK(strcmp(d.log, "amp;7;") == 0);
}

/* The settle plays at mid level with the amplifier on, between the lead and
 * the queue's first sample, and takes nothing from the queue. */
static void test_feed_settle(void)
{
  struct fake_feed d = { .queue = { 10, 20 }, .queued = 2 };
  struct sound_feed f;

  sound_feed_init(&f, 1, 3);
  CHECK(sound_feed(&f, &feed_ops, &d, 3));
  CHECK(strcmp(d.log, "128;amp;128;128;") == 0);
  CHECK(d.taken == 0);
  CHECK(sound_feed(&f, &feed_ops, &d, 2));
  CHECK(strcmp(d.log, "128;amp;128;128;128;10;") == 0);
  CHECK(!sound_feed(&f, &feed_ops, &d, 2));
  CHECK(strcmp(d.log, "128;amp;128;128;128;10;20;") == 0);
}

int main(void)
{
  test_start_refused_under_a_run();
  test_start_starts_once();
  test_motion_silences();
  test_end();
  test_rate();
  test_fifo_room();
  test_feed();
  test_feed_no_lead();
  test_feed_settle();
  if (failures) {
    fprintf(stderr, "sound_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("sound_test: ok\n");
  return 0;
}
