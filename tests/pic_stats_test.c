// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * pic_stats_test.c
 *
 * Host-side test for the PIC sampler's rolling statistics
 * (src/pic_stats.c): a window's mean, minimum, maximum and count are exact
 * across the ring's wrap, a window not yet full reports what it holds, the
 * short and long windows disagree on a step as they should, a mean in
 * thousandths of a count rounds half up, and a cleared window starts over.
 * Also the sampler's judgments about time (src/pic_sampler_policy.h): a
 * run of reads broken by a gap, the age past which a read is stale, and
 * what a reader is refused (a stale read, no read yet, a sampler that is
 * off). And the sampler's work (src/pic_sampler_core.h) against a faked
 * kernel side: which reads count, the read's time, the tick grid, the
 * readers' lock, the means text and the snapshot's bytes, and its start
 * and stop. And the PIC's frames (src/pic_frame.h): every read frame's
 * value bytes zero, a single register's read with register 0 in the same
 * transfer, the ID words taken and the rule a reply is judged by against
 * the latched one, the sampler's own; the phase an out-of-step PIC shows,
 * and the output writes a transfer carries. And the PIC's bus
 * (src/pic_bus.h), against a faked PIC that decodes the bytes it is sent:
 * a transfer refused once the bus is closed and its output writes taken
 * before it goes out; the ID latched once; the resync, in buffers that
 * held writes (in step, one and two bytes out, garbage, a write it was
 * part way through, another firmware build's ID); a recovery that writes
 * nothing to a PIC it did not bring back. And what the sampler does about a run of failed reads
 * (reported once a run, recovered at most once a second, the failed reads
 * readable), and the shutdown's order.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "pic_stats.h"
#include "pic_sampler_policy.h"
#include "pic_sampler_core.h"
#include "pic_bus.h"

#include <stdio.h>
#include <string.h>

/* The PIC's ID word on the bench reference ("MS"), and another firmware
 * build's, seen on a newer Basic. */
#define PIC_ID_BENCH 0x4d53
#define PIC_ID_NEWER 0x4dac

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

static void push1(struct pic_stats *st, uint16_t a, uint16_t b)
{
  uint16_t v[2] = { a, b };
  pic_stats_push(st, v);
}

/* A window not yet full reports only what it holds. */
static void test_partial(void)
{
  uint16_t ring[2 * 10];
  struct pic_stats st;
  struct pic_stats_summary s;

  CHECK(pic_stats_init(&st, 2, 4, 10, ring) == 0);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.n_short == 0 && s.n_long == 0 && s.mean_short_milli == 0 && s.min_short == 0 && s.max_short == 0);
  push1(&st, 700, 10);
  push1(&st, 704, 20);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.n_short == 2 && s.n_long == 2);
  CHECK(s.mean_short_milli == 702000 && s.mean_long_milli == 702000);
  CHECK(s.min_short == 700 && s.max_short == 704);
  pic_stats_summarize(&st, 1, &s);
  CHECK(s.mean_short_milli == 15000 && s.min_short == 10 && s.max_short == 20);
}

/* Across many wraps the windows hold exactly the newest samples: checked
 * against a direct computation over the pushed sequence. */
static void test_wrap_exact(void)
{
  enum { NS = 3, NL = 7, PUSHES = 40 };
  uint16_t ring[2 * NL];
  uint16_t seq[PUSHES];
  struct pic_stats st;
  struct pic_stats_summary s;
  int i;

  CHECK(pic_stats_init(&st, 2, NS, NL, ring) == 0);
  for (i = 0; i < PUSHES; i++) {
    seq[i] = (uint16_t)(500 + (i * 37) % 23);
    push1(&st, seq[i], (uint16_t)(1000 - seq[i]));
  }
  {
    uint64_t sum_s = 0, sum_l = 0;
    uint16_t mn = 0xffff, mx = 0;
    for (i = PUSHES - NS; i < PUSHES; i++) {
      sum_s += seq[i];
      if (seq[i] < mn) mn = seq[i];
      if (seq[i] > mx) mx = seq[i];
    }
    for (i = PUSHES - NL; i < PUSHES; i++) {
      sum_l += seq[i];
    }
    pic_stats_summarize(&st, 0, &s);
    CHECK(s.n_short == NS && s.n_long == NL);
    CHECK(s.mean_short_milli == (sum_s * 1000 + NS / 2) / NS);
    CHECK(s.mean_long_milli == (sum_l * 1000 + NL / 2) / NL);
    CHECK(s.min_short == mn && s.max_short == mx);
    /* the second channel is kept apart from the first */
    pic_stats_summarize(&st, 1, &s);
    CHECK(s.mean_long_milli == ((uint64_t)NL * 1000 * 1000 - sum_l * 1000 + NL / 2) / NL);
  }
}

/* A step: the short window has moved to the new level while the long one
 * still averages both. */
static void test_step(void)
{
  uint16_t ring[2 * 10];
  struct pic_stats st;
  struct pic_stats_summary s;
  int i;

  CHECK(pic_stats_init(&st, 2, 2, 10, ring) == 0);
  for (i = 0; i < 10; i++) {
    push1(&st, 700, 0);
  }
  push1(&st, 720, 0);
  push1(&st, 720, 0);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.mean_short_milli == 720000);
  CHECK(s.mean_long_milli == 704000);   /* 8 x 700 + 2 x 720 over 10 */
  CHECK(s.min_short == 720 && s.max_short == 720);
}

/* Thousandths round half up: 1 + 0 over 2 is 0.5 -> 500; 2 over 3 is
 * 666.67 -> 667; 1 over 3 is 333.33 -> 333. */
static void test_rounding(void)
{
  uint16_t ring[2 * 3];
  struct pic_stats st;
  struct pic_stats_summary s;

  CHECK(pic_stats_init(&st, 2, 3, 3, ring) == 0);
  push1(&st, 1, 0);
  push1(&st, 0, 1);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.mean_short_milli == 500);
  push1(&st, 1, 0);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.mean_short_milli == 667);
  pic_stats_summarize(&st, 1, &s);
  CHECK(s.mean_short_milli == 333);
}

/* Sizes that cannot work are refused. */
static void test_init_refuses(void)
{
  uint16_t ring[4];
  struct pic_stats st;

  CHECK(pic_stats_init(&st, 0, 1, 2, ring) == -1);
  CHECK(pic_stats_init(&st, PIC_STATS_MAX_CHANNELS + 1, 1, 2, ring) == -1);
  CHECK(pic_stats_init(&st, 1, 0, 2, ring) == -1);
  CHECK(pic_stats_init(&st, 1, 3, 2, ring) == -1);
  CHECK(pic_stats_init(&st, 1, 1, 2, NULL) == -1);
  CHECK(pic_stats_ring_len(10, 500) == 5000);
}

/* A cleared window holds nothing of the run before it: the old level is
 * gone from both means, and the counts start again. */
static void test_clear(void)
{
  uint16_t ring[2 * 10];
  struct pic_stats st;
  struct pic_stats_summary s;
  int i;

  CHECK(pic_stats_init(&st, 2, 4, 10, ring) == 0);
  for (i = 0; i < 12; i++) {
    push1(&st, 700, 5);
  }
  pic_stats_clear(&st);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.n_short == 0 && s.n_long == 0 && s.mean_short_milli == 0);
  push1(&st, 900, 7);
  pic_stats_summarize(&st, 0, &s);
  CHECK(s.n_short == 1 && s.n_long == 1);
  CHECK(s.mean_short_milli == 900000 && s.mean_long_milli == 900000);
  CHECK(s.min_short == 900 && s.max_short == 900);
}

/* A gap of more than two periods breaks the run; reads on time, or the
 * first read, do not. The stale age is one second, or two periods under
 * 2 Hz, so a read on time at 1 Hz is never refused. */
static void test_policy(void)
{
  const long long s = PIC_SAMPLER_NS_PER_S;

  CHECK(!pic_sampler_run_broken(0, 5 * s, 50));
  CHECK(!pic_sampler_run_broken(s, s + s / 50, 50));
  CHECK(!pic_sampler_run_broken(s, s + 2 * (s / 50), 50));
  CHECK(pic_sampler_run_broken(s, s + 2 * (s / 50) + 1, 50));
  CHECK(pic_sampler_run_broken(s, 10 * s, 50));
  CHECK(!pic_sampler_run_broken(s, 2 * s, 1));
  CHECK(pic_sampler_run_broken(s, 3 * s + 1, 1));
  CHECK(pic_sampler_stale_ns(50) == s);
  CHECK(pic_sampler_stale_ns(200) == s);
  CHECK(pic_sampler_stale_ns(1) == 2 * s);
  CHECK(pic_sampler_stale_ns(0) == 2 * s);
  /* the rate asked for, held to the most the sampler makes */
  CHECK(pic_sampler_rate(0) == 0);
  CHECK(pic_sampler_rate(1) == 1);
  CHECK(pic_sampler_rate(50) == 50);
  CHECK(pic_sampler_rate(PIC_SAMPLER_MAX_HZ) == PIC_SAMPLER_MAX_HZ);
  CHECK(pic_sampler_rate(PIC_SAMPLER_MAX_HZ + 1) == PIC_SAMPLER_MAX_HZ);
  CHECK(pic_sampler_rate(4000000000u) == PIC_SAMPLER_MAX_HZ);
  CHECK(PIC_SAMPLER_MAX_HZ == 200);
  /* the module parameter: 50 unless asked otherwise; a rate over the most
   * is held and stored back, so the parameter reads back as the rate in use */
  {
    unsigned int param = 201;
    CHECK(PIC_SAMPLER_DEFAULT_HZ == 50);
    CHECK(pic_sampler_rate_take(&param) == 200 && param == 200);
  }
  /* the settle before every transaction: held to its bound and stored
   * back; 0 (off) and the default stand as asked */
  {
    unsigned int us = 0;
    CHECK(pic_settle_take(&us) == 0 && us == 0);
    us = 500;
    CHECK(pic_settle_take(&us) == 500 && us == 500);
    us = PIC_SETTLE_MAX_US;
    CHECK(pic_settle_take(&us) == PIC_SETTLE_MAX_US && us == PIC_SETTLE_MAX_US);
    us = PIC_SETTLE_MAX_US + 1u;
    CHECK(pic_settle_take(&us) == PIC_SETTLE_MAX_US && us == PIC_SETTLE_MAX_US);
  }
  /* a write of the parameter, at load or at run time (pic_settle_set):
   * a count past the bound is held to it, 0 stands, and text that is no
   * count is refused with the value left as it was */
  {
    unsigned int us = 500;
    CHECK(pic_settle_parse("4000\n", &us) == 0 && us == PIC_SETTLE_MAX_US);
    CHECK(pic_settle_parse("0", &us) == 0 && us == 0);
    us = 500;
    CHECK(pic_settle_parse("12abc", &us) == -EINVAL && us == 500);
    CHECK(pic_settle_parse("", &us) == -EINVAL && us == 500);
  }
}

/* A reader gets the newest read up to the stale age and not past it, and
 * gets nothing before the first read or with the sampler off. */
static void test_fresh(void)
{
  const long long s = PIC_SAMPLER_NS_PER_S;
  const long long read = 100 * s;

  CHECK(pic_sampler_fresh(1, read, read, 50));
  CHECK(pic_sampler_fresh(1, read, read + s / 50, 50));
  CHECK(pic_sampler_fresh(1, read, read + s, 50));
  CHECK(!pic_sampler_fresh(1, read, read + s + 1, 50));
  CHECK(!pic_sampler_fresh(1, read, read + 3600 * s, 50));
  /* at 1 Hz a read on time, a full period old, is still reported */
  CHECK(pic_sampler_fresh(1, read, read + s + 1, 1));
  CHECK(!pic_sampler_fresh(1, read, read + 2 * s + 1, 1));
  /* no read yet: refused even inside the first second of the clock */
  CHECK(!pic_sampler_fresh(1, 0, s / 2, 50));
  /* the sampler off: refused whatever it last held */
  CHECK(!pic_sampler_fresh(0, read, read, 50));
}

/* The kernel's side of the sampler (src/pic_sampler_core.h), faked: a clock
 * the transfer advances, the transfer's registers and result, the lock,
 * the ring's memory and the thread, with the steps in the order taken. */
#define MS 1000000LL

struct fake {
  struct pic_sampler_core *core;
  long long clock;
  long long read_cost;
  int read_ret;
  pic_value regs[PIC_NUM_REGISTERS];
  /** The ID the sampler's id op answers: the latched one. */
  pic_value id;
  int locked;
  int clock_locked;
  int alloc_fails;
  int thread_err;
  int running_at_free;
  uint16_t ring[10 * 10 * 50];
  char steps[16];
  int nsteps;
  /* The recovery: what a resync answers, and the calls and reports made. */
  int resync_ret;
  int n_resync;
  int n_restore;
  int rep[4];
  int last_pads;
  uint64_t last_failed;
};

static void f_step(struct fake *f, char c)
{
  if (f->nsteps < (int)sizeof(f->steps) - 1) {
    f->steps[f->nsteps++] = c;
    f->steps[f->nsteps] = '\0';
  }
}

static void f_steps_reset(struct fake *f)
{
  f->nsteps = 0;
  f->steps[0] = '\0';
}

static long long f_now(void *ctx)
{
  struct fake *f = ctx;
  f->clock_locked = f->locked;
  return f->clock;
}

static int f_read(void *ctx, pic_value *regs)
{
  struct fake *f = ctx;
  f->clock += f->read_cost;
  memcpy(regs, f->regs, sizeof(f->regs));
  return f->read_ret;
}

static pic_value f_id(void *ctx)
{
  struct fake *f = ctx;
  return f->id;
}

static void f_lock(void *ctx)
{
  struct fake *f = ctx;
  f->locked = 1;
  f_step(f, 'L');
}

static void f_unlock(void *ctx)
{
  struct fake *f = ctx;
  f->locked = 0;
  f_step(f, 'U');
}

static uint16_t *f_alloc_ring(void *ctx, size_t len)
{
  struct fake *f = ctx;
  f_step(f, 'A');
  return f->alloc_fails || len > sizeof(f->ring) / sizeof(f->ring[0]) ? NULL : f->ring;
}

static void f_free_ring(void *ctx, uint16_t *ring)
{
  struct fake *f = ctx;
  (void)ring;
  f->running_at_free = f->core->running;
  f_step(f, 'F');
}

static int f_thread_start(void *ctx)
{
  struct fake *f = ctx;
  f_step(f, 'S');
  return f->thread_err;
}

static void f_thread_stop(void *ctx)
{
  struct fake *f = ctx;
  f_step(f, 'T');
}

static int f_resync(void *ctx)
{
  struct fake *f = ctx;
  f->n_resync++;
  return f->resync_ret;
}

static void f_restore(void *ctx)
{
  struct fake *f = ctx;
  f->n_restore++;
}

static void f_report(void *ctx, enum pic_sampler_report what, int pads, uint64_t failed)
{
  struct fake *f = ctx;
  f->rep[what]++;
  f->last_pads = pads;
  f->last_failed = failed;
}

static const struct pic_sampler_ops fake_ops = {
  .now = f_now,
  .read = f_read,
  .id = f_id,
  .lock = f_lock,
  .unlock = f_unlock,
  .alloc_ring = f_alloc_ring,
  .free_ring = f_free_ring,
  .thread_start = f_thread_start,
  .thread_stop = f_thread_stop,
  .resync = f_resync,
  .restore = f_restore,
  .report = f_report,
};

/* A sampler started at 50 Hz on the fake, whose transfer reads every
 * register: register 0 the PIC's ID, register r otherwise 100 r + 7. */
static void fake_up(struct fake *f, struct pic_sampler_core *c)
{
  unsigned int r;
  int err;

  memset(f, 0, sizeof(*f));
  memset(c, 0, sizeof(*c));
  f->core = c;
  f->read_ret = (int)sizeof(f->regs);
  f->regs[0] = PIC_ID_BENCH;
  f->id = PIC_ID_BENCH;
  for (r = 1; r < PIC_NUM_REGISTERS; r++) {
    f->regs[r] = (pic_value)(100 * r + 7);
  }
  CHECK(pic_sampler_start_core(c, &fake_ops, f, 50, &err) == PIC_SAMPLER_STARTED && err == 0);
}

/* A read counts only with every register and the PIC's ID word in it; any
 * other read is an error that empties the windows and leaves the newest
 * good read as it was. A good read more than two periods after the last
 * good one empties the windows before it joins them. */
static void test_take(void)
{
  struct fake f;
  struct pic_sampler_core c;
  struct pic_stats_summary s;
  pic_value dead[PIC_NUM_REGISTERS];

  fake_up(&f, &c);
  CHECK(pic_sampler_take(&c, 1000 * MS, f.read_ret, f.regs, f.id) == 0);
  CHECK(pic_sampler_take(&c, 1020 * MS, f.read_ret, f.regs, f.id) == 0);
  /* every register, but no ID word: a dead PIC reads zeros, or all ones */
  memset(dead, 0, sizeof(dead));
  CHECK(pic_sampler_take(&c, 1040 * MS, f.read_ret, dead, f.id) == -1);
  pic_stats_summarize(&c.stats, 0, &s);
  CHECK(c.reads == 2 && c.errors == 1 && s.n_long == 0);
  CHECK(c.read_ns == 1020 * MS && c.regs[0] == PIC_ID_BENCH);
  memset(dead, 0xff, sizeof(dead));
  CHECK(pic_sampler_take(&c, 1045 * MS, f.read_ret, dead, f.id) == -1);
  CHECK(c.reads == 2 && c.errors == 2 && c.read_ns == 1020 * MS);
  /* the ID word, but a short transfer */
  CHECK(pic_sampler_take(&c, 1060 * MS, f.read_ret, f.regs, f.id) == 0);
  CHECK(pic_sampler_take(&c, 1080 * MS, 20, f.regs, f.id) == -1);
  pic_stats_summarize(&c.stats, 0, &s);
  CHECK(c.reads == 3 && c.errors == 3 && c.read_ns == 1060 * MS && s.n_long == 0);

  /* two periods (40 ms) after the last good read keeps the run; a
   * nanosecond more starts it over, holding only the new read */
  CHECK(pic_sampler_take(&c, 1100 * MS, f.read_ret, f.regs, f.id) == 0);
  CHECK(pic_sampler_take(&c, 1140 * MS, f.read_ret, f.regs, f.id) == 0);
  pic_stats_summarize(&c.stats, 0, &s);
  CHECK(s.n_long == 2);
  CHECK(pic_sampler_take(&c, 1180 * MS + 1, f.read_ret, f.regs, f.id) == 0);
  pic_stats_summarize(&c.stats, 0, &s);
  CHECK(s.n_long == 1);

  /* Another firmware build's machine, its ID latched: its own word counts
   * and the bench reference's does not, the cycle judging by the word its
   * id op answers; with no ID latched no read counts. */
  fake_up(&f, &c);
  f.id = PIC_ID_NEWER;
  f.regs[0] = PIC_ID_NEWER;
  f.clock = 1000 * MS;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
  f.regs[0] = PIC_ID_BENCH;
  f.clock += 20 * MS;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
  CHECK(c.reads == 1 && c.errors == 1 && c.regs[0] == PIC_ID_NEWER);
  f.regs[0] = PIC_ID_NEWER;
  CHECK(pic_sampler_take(&c, 1040 * MS, f.read_ret, f.regs, 0) == -1);
}

/* Every frame that reads carries zero value bytes, over a buffer that held
 * anything before (src/pic_frame.h): out of step, the PIC takes a value
 * byte as its next command, and a zero byte is a read of register 0, never
 * a write. A single register's read reads register 0 first, the ID word
 * its reply is judged by. */
static void test_frames(void)
{
  struct pic_transaction tx[2 * PIC_NUM_REGISTERS];
  static const pic_value vals[3] = { 0x0123, 0x0045, 0x03ff };
  int zero = 1;
  unsigned int i;

  memset(tx, 0xff, sizeof(tx));
  pic_frame_single_read(tx, PIC_REG_WATER_THERM2);
  CHECK(tx[0].cmd == REGISTER_READ_COMMAND(PIC_REG_DUMMY) && tx[0].value == 0);
  CHECK(tx[1].cmd == REGISTER_READ_COMMAND(PIC_REG_WATER_THERM2) && tx[1].value == 0);
  CHECK(PIC_SINGLE_READ_FRAMES * sizeof(struct pic_transaction) == 6);

  /* a range read, every register in one transfer as the sampler reads them */
  memset(tx, 0xff, sizeof(tx));
  pic_frame_read_range(tx, PIC_FIRST_REGISTER, PIC_NUM_REGISTERS);
  for (i = 0; i < PIC_NUM_REGISTERS; i++) {
    zero &= tx[i].cmd == REGISTER_READ_COMMAND(i) && tx[i].value == 0;
  }
  CHECK(zero);

  /* a verified write: the writes with their values, then a read of each */
  memset(tx, 0xff, sizeof(tx));
  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, vals, 3);
  zero = 1;
  for (i = 0; i < 3; i++) {
    zero &= tx[i].cmd == REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_X + i) && tx[i].value == vals[i];
    zero &= tx[3 + i].cmd == REGISTER_READ_COMMAND(PIC_REG_STEP_DAC_X + i) && tx[3 + i].value == 0;
  }
  CHECK(zero);
}

/* A single register's read answers its value only when register 0 read the
 * PIC's ID; a dead or reset PIC (all zeros, all ones) is -EIO, and a failed
 * transfer keeps its own error. */
static void test_single_read(void)
{
  struct pic_transaction rx[PIC_SINGLE_READ_FRAMES];

  rx[0].value = PIC_ID_BENCH;
  rx[1].value = 568;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_BENCH) == 568);
  CHECK(pic_single_read_result(rx, -110, PIC_ID_BENCH) == -110);
  rx[0].value = 0;
  rx[1].value = 0;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_BENCH) == -EIO);
  rx[0].value = 0xffff;
  rx[1].value = 0xffff;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_BENCH) == -EIO);
  /* out of step: plausible data in both words, no ID */
  rx[0].value = 0x5300;
  rx[1].value = 600;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_BENCH) == -EIO);
  CHECK(pic_reply_counts(PIC_ID_BENCH, PIC_ID_BENCH) && !pic_reply_counts(0, PIC_ID_BENCH) &&
        !pic_reply_counts(0xffff, PIC_ID_BENCH));

  /* The reply counts only with the latched ID: another build's word does
   * not, on either machine, and with none latched nothing counts. */
  rx[0].value = PIC_ID_NEWER;
  rx[1].value = 568;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_NEWER) == 568);
  CHECK(pic_single_read_result(rx, 0, PIC_ID_BENCH) == -EIO);
  rx[0].value = PIC_ID_BENCH;
  CHECK(pic_single_read_result(rx, 0, PIC_ID_NEWER) == -EIO);
  CHECK(pic_single_read_result(rx, 0, 0) == -EIO);
  CHECK(!pic_reply_counts(0, 0));
}

/* The ID words the probe takes (src/pic_frame.h): the high byte 0x4d and
 * a low byte other than 0x00 and 0x4d, the same in both reads, and the
 * latched word once there is one. A PIC one byte out of step reads its
 * low byte as the high byte over a zero filler byte (0x5300 on the bench
 * reference), so a build whose low byte is 0x4d would read 0x4d00: refused. */
static void test_id(void)
{
  CHECK(pic_id_acceptable(PIC_ID_BENCH) && pic_id_acceptable(PIC_ID_NEWER) && pic_id_acceptable(0x4d01));
  CHECK(!pic_id_acceptable(0x4d00) && !pic_id_acceptable(0x4d4d));
  CHECK(!pic_id_acceptable(0x5300) && !pic_id_acceptable(0x0000) && !pic_id_acceptable(0xffff));
  CHECK(!pic_id_acceptable(0x4c53) && !pic_id_acceptable(0x4e53) && !pic_id_acceptable(0x534d));
  CHECK(pic_frame_id_of(PIC_ID_NEWER, PIC_ID_NEWER, 0) == PIC_ID_NEWER);
  CHECK(pic_frame_id_of(PIC_ID_BENCH, PIC_ID_BENCH, 0) == PIC_ID_BENCH);
  CHECK(pic_frame_id_of(PIC_ID_BENCH, PIC_ID_NEWER, 0) == 0);
  CHECK(pic_frame_id_of(0x4d00, 0x4d00, 0) == 0 && pic_frame_id_of(0x4d4d, 0x4d4d, 0) == 0);
  CHECK(pic_frame_id_of(PIC_ID_NEWER, PIC_ID_NEWER, PIC_ID_NEWER) == PIC_ID_NEWER);
  CHECK(pic_frame_id_of(PIC_ID_BENCH, PIC_ID_BENCH, PIC_ID_NEWER) == 0);
}

/* A read's time is the clock before its transfer, so a slow transfer never
 * makes the read look newer than it is. */
static void test_cycle(void)
{
  struct fake f;
  struct pic_sampler_core c;

  fake_up(&f, &c);
  f.clock = 5000 * MS;
  f.read_cost = 30 * MS;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
  CHECK(c.read_ns == 5000 * MS && f.clock == 5030 * MS);
}

/* The thread's ticks: one period on from the last tick while on time;
 * after an overrun, one period on from now, never the missed ticks back
 * to back. */
static void test_tick(void)
{
  const long long period = pic_sampler_period_ns(50);

  CHECK(period == 20 * MS);
  CHECK(pic_sampler_next_tick(1000 * MS, 1005 * MS, period) == 1020 * MS);
  CHECK(pic_sampler_next_tick(1000 * MS, 1065 * MS, period) == 1085 * MS);
}

/* The means and the snapshot read the clock under the lock, and refuse a
 * newest read more than a second old. */
static void test_readers(void)
{
  struct fake f;
  struct pic_sampler_core c;
  struct pic_sampler_means m;
  struct pic_sampler_snapshot snap;

  fake_up(&f, &c);
  f.clock = 2000 * MS;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
  f.clock_locked = 0;
  CHECK(pic_sampler_means_read(&c, &fake_ops, &f, &m) == 0 && f.clock_locked);
  f.clock_locked = 0;
  CHECK(pic_sampler_snapshot_read(&c, &fake_ops, &f, &snap) == 0 && f.clock_locked);
  f.clock += PIC_SAMPLER_NS_PER_S + 1;
  CHECK(pic_sampler_means_read(&c, &fake_ops, &f, &m) == -1);
  CHECK(pic_sampler_snapshot_read(&c, &fake_ops, &f, &snap) == -1);
}

/* The means text, exactly: it is a contract, forgectrl's flowrun.c parses
 * it. Every register holds a value of its own, so each channel's line
 * shows the register it was taken from. */
static void test_means_text(void)
{
  static const char want[] =
    "hz 50 age_ms 12 reads 1000 errors 0\n"
    "water_temp_1 702.000 702.000 700 704 50 500\n"
    "water_temp_2 207.500 207.500 207 208 50 500\n"
    "tec_temp 307.020 307.020 307 308 50 500\n"
    "pwr_temp 407.000 407.000 407 407 50 500\n"
    "lid_ir_1 507.000 507.000 507 507 50 500\n"
    "lid_ir_2 607.000 607.000 607 607 50 500\n"
    "lid_ir_3 707.000 707.000 707 707 50 500\n"
    "lid_ir_4 807.000 807.000 807 807 50 500\n"
    "hv_current 1507.000 1507.000 1507 1507 50 500\n"
    "hv_voltage 1607.000 1607.000 1607 1607 50 500\n";
  struct fake f;
  struct pic_sampler_core c;
  struct pic_sampler_means m;
  char buf[4096];
  int i, len;

  fake_up(&f, &c);
  f.clock = 1000 * MS;
  for (i = 0; i < 1000; i++) {
    f.regs[PIC_REG_WATER_THERM1] = (pic_value)(i % 2 ? 704 : 700);
    f.regs[PIC_REG_WATER_THERM2] = (pic_value)(i % 2 ? 208 : 207);
    f.regs[PIC_REG_TEC_THERM] = (pic_value)(i % 50 ? 307 : 308);
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
    f.clock += 20 * MS;
  }
  /* 12.9 ms after the last read */
  f.clock += 12900000LL - 20 * MS;
  CHECK(pic_sampler_means_read(&c, &fake_ops, &f, &m) == 0);
  len = pic_sampler_means_format(buf, sizeof(buf), &m);
  CHECK(len == (int)strlen(want) && strcmp(buf, want) == 0);
  if (strcmp(buf, want) != 0) {
    fprintf(stderr, "means text:\n%s", buf);
  }
}

/* The snapshot's 42 bytes: the read's time as a little-endian 64-bit word,
 * then every register in register order as little-endian 16-bit words. */
static void test_snapshot(void)
{
  struct pic_sampler_snapshot snap;
  unsigned char out[64];
  unsigned int i;
  int laid_out = 1;

  snap.read_ns = 0x0102030405060708LL;
  snap.regs[0] = PIC_ID_BENCH;
  for (i = 1; i < PIC_NUM_REGISTERS; i++) {
    snap.regs[i] = (pic_value)(0x1100 + i);
  }
  CHECK(pic_sampler_snapshot_pack(out, &snap) == 42);
  for (i = 0; i < 8; i++) {
    laid_out &= out[i] == 8 - i;
  }
  laid_out &= out[8] == 0x53 && out[9] == 0x4d;
  for (i = 1; i < PIC_NUM_REGISTERS; i++) {
    laid_out &= out[8 + 2 * i] == i && out[9 + 2 * i] == 0x11;
  }
  CHECK(laid_out);
}

/* A start that fails leaves no sampler running and nothing allocated, so
 * the means and the snapshot refuse. A stop ends the thread first, then
 * clears running under the lock, and only then frees the ring. */
static void test_start_stop(void)
{
  struct fake f;
  struct pic_sampler_core c;
  int err;

  memset(&f, 0, sizeof(f));
  memset(&c, 0, sizeof(c));
  f.core = &c;
  CHECK(pic_sampler_start_core(&c, &fake_ops, &f, 0, &err) == PIC_SAMPLER_OFF && f.nsteps == 0);
  f.alloc_fails = 1;
  CHECK(pic_sampler_start_core(&c, &fake_ops, &f, 50, &err) == PIC_SAMPLER_NO_MEMORY && !c.running);
  /* statistics that do not initialize: a rate whose ten-second window
   * wraps to fewer reads than its one-second window */
  f.alloc_fails = 0;
  f_steps_reset(&f);
  CHECK(pic_sampler_start_core(&c, &fake_ops, &f, 429496730u, &err) == PIC_SAMPLER_NO_STATS);
  CHECK(!c.running && strcmp(f.steps, "AF") == 0);
  f.thread_err = -11;
  f.running_at_free = 1;
  CHECK(pic_sampler_start_core(&c, &fake_ops, &f, 50, &err) == PIC_SAMPLER_NO_THREAD && err == -11);
  CHECK(!c.running && c.ring == NULL && f.running_at_free == 0);

  f.thread_err = 0;
  CHECK(pic_sampler_start_core(&c, &fake_ops, &f, 50, &err) == PIC_SAMPLER_STARTED);
  CHECK(c.running && c.hz == 50 && c.ring == f.ring);
  f_steps_reset(&f);
  f.running_at_free = 1;
  pic_sampler_stop_core(&c, &fake_ops, &f);
  CHECK(strcmp(f.steps, "TLUF") == 0 && f.running_at_free == 0 && !c.running && c.ring == NULL);
}

/* The phase a read of nine zero bytes shows (src/pic_frame.h): where two
 * whole replies of one ID word land, its low byte then its high byte, all
 * four bytes, and the latched word once there is one. Whatever the PIC
 * sends while it takes a command, no other phase shows. */
static void test_phase(void)
{
  static const uint8_t step0[9] = { 0x00, 0x53, 0x4d, 0x00, 0x53, 0x4d, 0x00, 0x53, 0x4d };
  static const uint8_t step1[9] = { 0x4d, 0x00, 0x53, 0x4d, 0x00, 0x53, 0x4d, 0x00, 0x53 };
  static const uint8_t step2[9] = { 0x53, 0x4d, 0x00, 0x53, 0x4d, 0x00, 0x53, 0x4d, 0x00 };
  /* the byte sent while a command is taken is the ID's low byte itself */
  static const uint8_t lo_idle[9] = { 0x53, 0x53, 0x4d, 0x53, 0x53, 0x4d, 0x53, 0x53, 0x4d };
  /* one whole reply only */
  static const uint8_t once[9] = { 0x00, 0x53, 0x4d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
  /* the second reply's high byte wrong */
  static const uint8_t hi2[9] = { 0x00, 0x53, 0x4d, 0x00, 0x53, 0x00, 0x00, 0x00, 0x00 };
  /* the first reply's low byte and the second's high byte, nothing between */
  static const uint8_t split[9] = { 0x00, 0x53, 0x00, 0x00, 0x00, 0x4d, 0x00, 0x00, 0x00 };
  uint8_t flat[9];

  CHECK(pic_frame_phase(step0, 0) == 0);
  CHECK(pic_frame_phase(step1, 0) == 1);
  CHECK(pic_frame_phase(step2, 0) == 2);
  CHECK(pic_frame_phase(lo_idle, 0) == 0);
  CHECK(pic_frame_phase(once, 0) == -1);
  CHECK(pic_frame_phase(hi2, 0) == -1);
  CHECK(pic_frame_phase(split, 0) == -1);
  memset(flat, 0, sizeof(flat));
  CHECK(pic_frame_phase(flat, 0) == -1);
  memset(flat, 0xff, sizeof(flat));
  CHECK(pic_frame_phase(flat, 0) == -1);
  /* the bench reference's ID latched: the same phases */
  CHECK(pic_frame_phase(step0, PIC_ID_BENCH) == 0 && pic_frame_phase(step1, PIC_ID_BENCH) == 1 &&
        pic_frame_phase(step2, PIC_ID_BENCH) == 2);

  /* Another firmware build's ID, 0x4dac: with none latched its phases
   * show, in step and one and two bytes out; with the bench reference's
   * latched none does, and with its own latched they do. */
  {
    static const uint8_t n0[9] = { 0x00, 0xac, 0x4d, 0x00, 0xac, 0x4d, 0x00, 0xac, 0x4d };
    static const uint8_t n1[9] = { 0x4d, 0x00, 0xac, 0x4d, 0x00, 0xac, 0x4d, 0x00, 0xac };
    static const uint8_t n2[9] = { 0xac, 0x4d, 0x00, 0xac, 0x4d, 0x00, 0xac, 0x4d, 0x00 };
    /* two builds' words in one reply: no phase */
    static const uint8_t mixed[9] = { 0x00, 0xac, 0x4d, 0x00, 0x53, 0x4d, 0x00, 0xac, 0x4d };
    /* a build whose low byte were 0x4d: refused, so no two phases match */
    static const uint8_t mm[9] = { 0x00, 0x4d, 0x4d, 0x00, 0x4d, 0x4d, 0x00, 0x4d, 0x4d };

    CHECK(pic_frame_phase(n0, 0) == 0 && pic_frame_phase(n1, 0) == 1 && pic_frame_phase(n2, 0) == 2);
    CHECK(pic_frame_phase(n0, PIC_ID_BENCH) == -1 && pic_frame_phase(n1, PIC_ID_BENCH) == -1 &&
          pic_frame_phase(n2, PIC_ID_BENCH) == -1);
    CHECK(pic_frame_phase(n1, PIC_ID_NEWER) == 1 && pic_frame_phase(step1, PIC_ID_NEWER) == -1);
    CHECK(pic_frame_phase(mixed, 0) == -1);
    CHECK(pic_frame_phase(mm, 0) == -1);
  }
}

/* The outputs a transfer sent (src/pic_frame.h): every write frame to an
 * output register, and nothing else: no read (whatever its value bytes),
 * no other register, no length that is not whole frames. */
static void test_outputs(void)
{
  pic_value out[PIC_NUM_OUTPUT_REGISTERS + 2];
  struct pic_transaction tx[4];
  static const pic_value x_run = 135;
  unsigned int i;
  int kept = 1;

  for (i = 0; i < PIC_NUM_OUTPUT_REGISTERS + 2; i++) {
    out[i] = 0x1111;
  }
  /* a verified write: the write, then its read */
  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, &x_run, 1);
  pic_outputs_take(out, tx, 2 * sizeof(tx[0]));
  CHECK(out[0] == 135);
  pic_frame_write(&tx[0], PIC_REG_BUTTON_LED3, 0x3ff);
  pic_outputs_take(out, tx, sizeof(tx[0]));
  CHECK(out[PIC_REG_BUTTON_LED3 - PIC_FIRST_OUTPUT_REGISTER] == 0x3ff);

  /* a read of an output with value bytes set, a write past the outputs, a
   * write to a sensor, a write to a register the PIC does not have (0x3b,
   * a raw 0xf6) */
  tx[0].cmd = REGISTER_READ_COMMAND(PIC_REG_STEP_DAC_Y);
  tx[0].value = 0x0222;
  pic_frame_write(&tx[1], PIC_REG_HV_ISENSE, 0x0bad);
  pic_frame_write(&tx[2], PIC_REG_WATER_THERM1, 0x0bad);
  tx[3].cmd = 0xf6;
  tx[3].value = 0x0bad;
  pic_outputs_take(out, tx, sizeof(tx));
  /* a write frame with one byte more: not whole frames */
  pic_frame_write(&tx[0], PIC_REG_STEP_DAC_Y, 0x0bad);
  pic_outputs_take(out, tx, sizeof(tx[0]) + 1);
  for (i = 1; i < PIC_NUM_OUTPUT_REGISTERS + 2; i++) {
    if (i != PIC_REG_BUTTON_LED3 - PIC_FIRST_OUTPUT_REGISTER) {
      kept &= out[i] == 0x1111;
    }
  }
  CHECK(kept && out[0] == 135);
}

/* A PIC on its bus, as the bus's rules meet them (src/pic_bus.h). The PIC
 * decodes the bytes it is actually sent: it counts them, three to a
 * transaction, and answers a read of register r on the transaction's
 * second and third bytes; while it takes a command it sends 0. A write's
 * command and low byte come back as they went (nothing is loaded to send).
 * The bus around it: the lock, the transfers (failing on request), the
 * rewrite of the outputs, and the steps in the order taken. */
struct fake_pic {
  int pend;                 /* bytes of its transaction taken (0: a command is next) */
  uint8_t cmd, lo, out1, out2;
  pic_value regs[PIC_NUM_REGISTERS];
  int garbage;              /* 1: answers 0xff to every byte and takes none */
  size_t garbage_from;      /* answers 0xff to bytes garbage_from to garbage_to */
  size_t garbage_to;        /* (counted from 1), taking none; 0: none */
  int fail;                 /* a failing transfer's errno, after half its bytes went out */
  int fail_at;              /* only that transfer fails (counted from 1); 0: every one */
  size_t sent;
  int xfers;
  int phase_reads;
  int writes;               /* writes the PIC carried out */
  int host_writes;          /* write commands it took from a byte it was sent */
  int nonzero;              /* bytes it was sent that were not zero */
  pic_value regs0_confirm;  /* register 0 during every in-step ID read (a transfer of a
                               single read's frames); 0: regs[0] throughout */
  struct pic_bus *bus;
  int locked;
  int closed_at_lock, closed_at_unlock;
  int restore_ret;
  int restores;
  int restored_locked;
  int pre_ret;
  int pre_runs;
  int pre_locked, closed_at_pre;
  char steps[64];
  int nsteps;
};

static void fp_step(struct fake_pic *p, char c)
{
  if (p->nsteps < (int)sizeof(p->steps) - 1) {
    p->steps[p->nsteps++] = c;
    p->steps[p->nsteps] = '\0';
  }
}

static int fp_count(const struct fake_pic *p, char c)
{
  int i, n = 0;

  for (i = 0; i < p->nsteps; i++) {
    n += p->steps[i] == c;
  }
  return n;
}

static uint8_t fp_byte(struct fake_pic *p, uint8_t in)
{
  uint8_t out = 0;

  p->sent++;
  p->nonzero += in != 0;
  if (p->garbage || (p->garbage_from && p->sent >= p->garbage_from && p->sent <= p->garbage_to)) {
    return 0xff;
  }
  switch (p->pend) {
  case 0:
    p->cmd = in;
    if (in & 0x80) {
      p->host_writes++;
      p->out1 = in;
    } else {
      pic_value v = (in >> 1) < PIC_NUM_REGISTERS ? p->regs[in >> 1] : 0;
      p->out1 = (uint8_t)(v & 0xff);
      p->out2 = (uint8_t)(v >> 8);
    }
    p->pend = 1;
    break;
  case 1:
    out = p->out1;
    p->lo = in;
    if (p->cmd & 0x80) {
      p->out2 = in;
    }
    p->pend = 2;
    break;
  default:
    out = p->out2;
    if (p->cmd & 0x80) {
      unsigned int reg = (p->cmd & 0x7f) >> 1;
      if (reg < PIC_NUM_REGISTERS) {
        p->regs[reg] = (pic_value)(p->lo | in << 8);
      }
      p->writes++;
    }
    p->pend = 0;
    break;
  }
  return out;
}

static void fp_lock(void *ctx)
{
  struct fake_pic *p = ctx;
  p->locked = 1;
  p->closed_at_lock = p->bus ? p->bus->closed : 0;
  fp_step(p, 'L');
}

static void fp_unlock(void *ctx)
{
  struct fake_pic *p = ctx;
  p->locked = 0;
  p->closed_at_unlock = p->bus ? p->bus->closed : 0;
  fp_step(p, 'U');
}

static int fp_xfer(void *ctx, const void *tx, void *rx, size_t len)
{
  struct fake_pic *p = ctx;
  const uint8_t *t = tx;
  uint8_t *r = rx;
  size_t i;
  pic_value reg0 = p->regs[0];
  int confirm = p->regs0_confirm && len == PIC_SINGLE_READ_FRAMES * PIC_FRAME_BYTES;

  p->xfers++;
  fp_step(p, 'X');
  if (p->fail && (p->fail_at == 0 || p->xfers == p->fail_at)) {
    /* part of it goes out before the error */
    for (i = 0; i < len / 2; i++) {
      fp_byte(p, t ? t[i] : 0);
    }
    return p->fail;
  }
  if (len == PIC_PHASE_READ_BYTES) {
    p->phase_reads++;
  }
  if (confirm) {
    p->regs[0] = p->regs0_confirm;
  }
  for (i = 0; i < len; i++) {
    uint8_t out = fp_byte(p, t ? t[i] : 0);
    if (r) {
      r[i] = out;
    }
  }
  if (confirm) {
    p->regs[0] = reg0;
  }
  return 0;
}

static int fp_restore(void *ctx)
{
  struct fake_pic *p = ctx;
  p->restores++;
  p->restored_locked = p->locked;
  fp_step(p, 'R');
  return p->restore_ret;
}

static const struct pic_bus_ops fp_ops = {
  .lock = fp_lock,
  .unlock = fp_unlock,
  .xfer = fp_xfer,
  .restore = fp_restore,
};

static int fp_pre(void *ctx)
{
  struct fake_pic *p = ctx;
  p->pre_runs++;
  p->pre_locked = p->locked;
  p->closed_at_pre = p->bus->closed;
  fp_step(p, 'P');
  return p->pre_ret;
}

/* The same bus with a pre-close op. */
static const struct pic_bus_ops fp_ops_pre = {
  .lock = fp_lock,
  .unlock = fp_unlock,
  .xfer = fp_xfer,
  .restore = fp_restore,
  .pre_close = fp_pre,
};

/* The driver's pre-close (pic.c's pic_bus_op_zero): every output written
 * zero in one write, read back, through the bus's transfer. */
static int fp_zero_outputs(void *ctx)
{
  static const pic_value zeros[PIC_NUM_OUTPUT_REGISTERS] = {0};
  struct fake_pic *p = ctx;
  struct pic_transaction tx[2 * PIC_NUM_OUTPUT_REGISTERS];
  uint8_t rx[sizeof(tx)];

  p->pre_runs++;
  p->pre_locked = p->locked;
  p->closed_at_pre = p->bus->closed;
  fp_step(p, 'Z');
  pic_frame_verified_write(tx, PIC_FIRST_OUTPUT_REGISTER, zeros, PIC_NUM_OUTPUT_REGISTERS);
  return pic_bus_transfer(p->bus, &fp_ops, p, tx, rx, sizeof(tx));
}

static const struct pic_bus_ops fp_ops_zero = {
  .lock = fp_lock,
  .unlock = fp_unlock,
  .xfer = fp_xfer,
  .restore = fp_restore,
  .pre_close = fp_zero_outputs,
};

/* A fake PIC @pend bytes into a transaction whose command was @cmd, on the
 * open bus @b. */
static void fp_up(struct fake_pic *p, struct pic_bus *b, int pend, uint8_t cmd)
{
  unsigned int r;

  memset(p, 0, sizeof(*p));
  memset(b, 0, sizeof(*b));
  p->bus = b;
  p->regs[0] = PIC_ID_BENCH;
  for (r = 1; r < PIC_NUM_REGISTERS; r++) {
    p->regs[r] = (pic_value)(100 * r + 7);
  }
  p->pend = pend;
  p->cmd = cmd;
  if (!(cmd & 0x80) && (cmd >> 1) < PIC_NUM_REGISTERS) {
    /* a read under way has its reply loaded */
    p->out1 = (uint8_t)(p->regs[cmd >> 1] & 0xff);
    p->out2 = (uint8_t)(p->regs[cmd >> 1] >> 8);
  }
}

/* Whether a single read of register 0 now reads the ID in both frames. */
static int fp_in_step(struct fake_pic *p)
{
  uint8_t tx[PIC_SINGLE_READ_FRAMES * PIC_FRAME_BYTES] = { 0 };
  uint8_t rx[PIC_SINGLE_READ_FRAMES * PIC_FRAME_BYTES];

  return fp_xfer(p, tx, rx, sizeof(tx)) == 0 && pic_frame_id_twice(rx, p->regs[0]) != 0;
}

/* Buffers as the driver hands them to a resync: the transfer buffer still
 * holds the last frames sent, here writes, every byte with its top bit
 * set. */
static void fp_buffers(uint8_t *tx, uint8_t *rx)
{
  static const uint8_t last[3] = { REGISTER_WRITE_COMMAND(PIC_REG_LID_LED), 0x94, 0x92 };
  unsigned int i;

  for (i = 0; i < PIC_PHASE_READ_BYTES; i++) {
    tx[i] = last[i % 3];
    rx[i] = 0xee;
  }
}

static int fp_resync(struct fake_pic *p, struct pic_bus *b)
{
  uint8_t tx[PIC_PHASE_READ_BYTES], rx[PIC_PHASE_READ_BYTES];

  fp_buffers(tx, rx);
  return pic_resync(b, &fp_ops, p, tx, rx);
}

/* The bus (src/pic_bus.h). The probe's bus: open, no resync, the outputs
 * its writes carry and every other one 0; the outputs read back as kept. A
 * transfer's output writes are taken before it goes out, a failed one's
 * included, since part of it may have landed. The close sets the flag
 * under the lock; a pre-close op runs in the same hold, before the flag,
 * and the flag is set even when the op fails. A closed bus sends nothing
 * and takes nothing. */
static void test_bus(void)
{
  struct fake_pic p;
  struct pic_bus b;
  struct pic_transaction tx[2];
  uint8_t rx[sizeof(tx)];
  pic_value got[PIC_NUM_OUTPUT_REGISTERS];
  static const pic_value x_run = 135, zero = 0;
  static const pic_value probe[PIC_NUM_OUTPUT_REGISTERS] = { 33, 5, 0, 0, 0, 0 };
  int xfers;

  fp_up(&p, &b, 0, 0);
  memset(&b, 0x5a, sizeof(b));
  pic_frame_write(&tx[0], PIC_REG_STEP_DAC_X, 33);
  pic_frame_write(&tx[1], PIC_REG_STEP_DAC_Y, 5);
  pic_bus_init(&b, tx, sizeof(tx));
  memset(got, 0x5a, sizeof(got));
  pic_bus_outputs(&b, got);
  CHECK(!b.closed && pic_bus_resyncs(&b) == 0 && memcmp(got, probe, sizeof(got)) == 0);
  CHECK(pic_bus_id(&b) == 0);

  /* The ID latched once, from two frames that show one word: not from a
   * word that is no ID or from frames that disagree, and a later word
   * never replaces it. */
  CHECK(pic_bus_id_latch(&b, 0x4d00, 0x4d00) == 0 && pic_bus_id(&b) == 0);
  CHECK(pic_bus_id_latch(&b, PIC_ID_NEWER, PIC_ID_BENCH) == 0 && pic_bus_id(&b) == 0);
  CHECK(pic_bus_id_latch(&b, PIC_ID_NEWER, PIC_ID_NEWER) == PIC_ID_NEWER);
  CHECK(pic_bus_id_latch(&b, PIC_ID_BENCH, PIC_ID_BENCH) == PIC_ID_NEWER && pic_bus_id(&b) == PIC_ID_NEWER);

  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, &x_run, 1);
  CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == 0 && p.xfers == 1);
  CHECK(b.outputs[0] == 135 && p.regs[PIC_REG_STEP_DAC_X] == 135);
  p.fail = -110;
  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, &zero, 1);
  CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == -110 && b.outputs[0] == 0);

  p.fail = 0;
  CHECK(pic_bus_close(&b, &fp_ops, &p) == 0);
  CHECK(b.closed && p.closed_at_lock == 0 && p.closed_at_unlock == 1);
  xfers = p.xfers;
  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, &x_run, 1);
  CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == -ESHUTDOWN);
  CHECK(p.xfers == xfers && b.outputs[0] == 0);

  /* a pre-close op that fails */
  fp_up(&p, &b, 0, 0);
  p.pre_ret = -5;
  CHECK(pic_bus_close(&b, &fp_ops_pre, &p) == -5 && b.closed && strcmp(p.steps, "LPU") == 0);
  CHECK(p.pre_runs == 1 && p.pre_locked && p.closed_at_pre == 0);

  /* The driver's zero as the pre-close: its frames go out in the close's
   * hold, on the open bus, before the flag; the PIC's outputs and the
   * bus's record of them are zero after it, and nothing is sent after. */
  fp_up(&p, &b, 0, 0);
  pic_frame_verified_write(tx, PIC_REG_STEP_DAC_X, &x_run, 1);
  CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == 0 && p.regs[PIC_REG_STEP_DAC_X] == 135);
  p.nsteps = 0;
  CHECK(pic_bus_close(&b, &fp_ops_zero, &p) == 0 && b.closed && strcmp(p.steps, "LZXU") == 0);
  CHECK(p.pre_runs == 1 && p.pre_locked && p.closed_at_pre == 0);
  {
    pic_value outs[PIC_NUM_OUTPUT_REGISTERS];
    int r, nonzero = 0;
    pic_bus_outputs(&b, outs);
    for (r = 0; r < PIC_NUM_OUTPUT_REGISTERS; r++) {
      nonzero += p.regs[PIC_FIRST_OUTPUT_REGISTER + r] != 0 || outs[r] != 0;
    }
    CHECK(nonzero == 0);
  }
  xfers = p.xfers;
  CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == -ESHUTDOWN && p.xfers == xfers);
}

/* The resync (src/pic_bus.h), handed a transfer buffer that holds writes:
 * every byte it sends is zero, so no byte sent is taken as a write. A PIC
 * in step is left as it is; one or two bytes out of step it gets that many
 * zero bytes and is in step again. A write it was part way through
 * completes with zero bytes: as zero after only its command, as its low
 * byte after that too. A PIC that shows no phase gets nothing but the
 * phase reads, two of them, and is refused; a phase with no ID after it is
 * refused, and so is one whose ID read shows another word, and an ID read
 * whose first frame is garbage; a phase that
 * shows only on the second try is taken; padding on both tries is counted
 * whole. A transfer's error ends it at once, and a closed bus sends
 * nothing. */
static void test_resync(void)
{
  struct fake_pic p;
  struct pic_bus b;

  fp_up(&p, &b, 0, 0);
  CHECK(fp_resync(&p, &b) == 0 && p.sent == 15 && p.nonzero == 0 && p.host_writes == 0 && fp_in_step(&p));
  CHECK(pic_bus_id(&b) == PIC_ID_BENCH);
  /* Another firmware build's PIC (ID 0x4dac), none latched: in step, one
   * and two bytes out, it is brought back and its word latched. */
  {
    static const struct { int pend; int pads; } at[] = { { 0, 0 }, { 2, 1 }, { 1, 2 } };
    unsigned int k;

    for (k = 0; k < sizeof(at) / sizeof(at[0]); k++) {
      fp_up(&p, &b, at[k].pend, 0);
      p.regs[0] = PIC_ID_NEWER;
      CHECK(fp_resync(&p, &b) == at[k].pads && p.nonzero == 0 && fp_in_step(&p));
      CHECK(pic_bus_id(&b) == PIC_ID_NEWER);
    }
  }
  /* the bench reference's ID latched, the PIC answering another build's:
   * no phase shows, nothing but the phase reads is sent, and the latched
   * ID stays */
  fp_up(&p, &b, 2, 0);
  p.regs[0] = PIC_ID_NEWER;
  b.id = PIC_ID_BENCH;
  CHECK(fp_resync(&p, &b) == -ENODEV && p.phase_reads == 2 && p.sent == 18 && pic_bus_id(&b) == PIC_ID_BENCH);
  /* its own ID latched, one byte out: brought back */
  fp_up(&p, &b, 2, 0);
  p.regs[0] = PIC_ID_NEWER;
  b.id = PIC_ID_NEWER;
  CHECK(fp_resync(&p, &b) == 1 && fp_in_step(&p) && pic_bus_id(&b) == PIC_ID_NEWER);
  /* register 0 changes between the phase and the confirming read (the
   * phase shows 0x4dac, the confirming read 0x4d53 in both frames): no try
   * confirms, and nothing is latched, with none latched yet (the probe's
   * resync) or with the phase's word latched */
  fp_up(&p, &b, 0, 0);
  p.regs[0] = PIC_ID_NEWER;
  p.regs0_confirm = PIC_ID_BENCH;
  CHECK(fp_resync(&p, &b) == -ENODEV && p.phase_reads == 2 && p.sent == 30 && pic_bus_id(&b) == 0);
  fp_up(&p, &b, 0, 0);
  p.regs[0] = PIC_ID_NEWER;
  p.regs0_confirm = PIC_ID_BENCH;
  b.id = PIC_ID_NEWER;
  CHECK(fp_resync(&p, &b) == -ENODEV && p.phase_reads == 2 && p.sent == 30 && pic_bus_id(&b) == PIC_ID_NEWER);
  /* The probe's order (pic.c): register 0 read in both frames of one
   * transfer, the latch, and a recovery when the read showed no ID. A
   * 0x4dac PIC in step is latched by the read; one byte out its read shows
   * the low byte over the filler (0xac00), nothing is latched, and the
   * resync brings it back and latches its word. */
  {
    struct pic_transaction tx[PIC_SINGLE_READ_FRAMES], rx[PIC_SINGLE_READ_FRAMES];
    uint8_t ptx[PIC_PHASE_READ_BYTES], prx[PIC_PHASE_READ_BYTES];
    int restored;

    fp_up(&p, &b, 0, 0);
    p.regs[0] = PIC_ID_NEWER;
    pic_frame_single_read(tx, PIC_REG_DUMMY);
    CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == 0);
    CHECK(pic_bus_id_latch(&b, rx[0].value, rx[1].value) == PIC_ID_NEWER);

    fp_up(&p, &b, 2, 0);
    p.regs[0] = PIC_ID_NEWER;
    pic_frame_single_read(tx, PIC_REG_DUMMY);
    CHECK(pic_bus_transfer(&b, &fp_ops, &p, tx, rx, sizeof(tx)) == 0);
    CHECK(rx[0].value == 0xac00 && pic_bus_id_latch(&b, rx[0].value, rx[1].value) == 0);
    fp_buffers(ptx, prx);
    CHECK(pic_bus_recover(&b, &fp_ops, &p, ptx, prx, &restored) >= 0 && fp_in_step(&p));
    CHECK(pic_bus_id(&b) == PIC_ID_NEWER);
  }
  fp_up(&p, &b, 2, REGISTER_READ_COMMAND(PIC_REG_LID_LED));
  CHECK(fp_resync(&p, &b) == 1 && p.nonzero == 0 && fp_in_step(&p) && p.writes == 0 && p.host_writes == 0);
  fp_up(&p, &b, 1, REGISTER_READ_COMMAND(PIC_REG_LID_LED));
  CHECK(fp_resync(&p, &b) == 2 && p.nonzero == 0 && fp_in_step(&p) && p.writes == 0 && p.host_writes == 0);
  /* a write of the X current cut after its command: it lands as zero */
  fp_up(&p, &b, 1, REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_X));
  CHECK(fp_resync(&p, &b) == 2 && p.nonzero == 0 && fp_in_step(&p));
  CHECK(p.writes == 1 && p.regs[PIC_REG_STEP_DAC_X] == 0 && p.host_writes == 0);
  /* cut after its low byte (135): it lands as that byte, no more */
  fp_up(&p, &b, 2, REGISTER_WRITE_COMMAND(PIC_REG_STEP_DAC_X));
  p.lo = 0x87;
  CHECK(fp_resync(&p, &b) == 1 && p.nonzero == 0 && fp_in_step(&p));
  CHECK(p.writes == 1 && p.regs[PIC_REG_STEP_DAC_X] == 0x87 && p.host_writes == 0);

  fp_up(&p, &b, 2, 0);
  p.garbage = 1;
  CHECK(fp_resync(&p, &b) == -ENODEV && p.phase_reads == 2 && p.sent == 18);
  /* the phase shows, then the second frame of the ID read is garbage */
  fp_up(&p, &b, 0, 0);
  p.garbage_from = 13;
  p.garbage_to = (size_t)-1;
  CHECK(fp_resync(&p, &b) == -ENODEV && p.phase_reads == 2);
  /* in step, the first frame of the ID read garbage and the second the ID:
   * not taken; the second try reads both */
  fp_up(&p, &b, 0, 0);
  p.garbage_from = PIC_PHASE_READ_BYTES + 1;
  p.garbage_to = PIC_PHASE_READ_BYTES + PIC_FRAME_BYTES;
  CHECK(fp_resync(&p, &b) == 0 && p.phase_reads == 2 && fp_in_step(&p));
  /* garbage for the first phase read only, one byte out of step */
  fp_up(&p, &b, 2, 0);
  p.garbage_from = 1;
  p.garbage_to = PIC_PHASE_READ_BYTES;
  CHECK(fp_resync(&p, &b) == 1 && p.phase_reads == 2 && fp_in_step(&p));
  /* one byte out: padded on the first try; the PIC misses two bytes of its
   * ID read, which leaves it two bytes out, and the second try pads those:
   * every padding byte is counted */
  fp_up(&p, &b, 2, 0);
  p.garbage_from = PIC_PHASE_READ_BYTES + 2;
  p.garbage_to = PIC_PHASE_READ_BYTES + 3;
  CHECK(fp_resync(&p, &b) == 3 && p.phase_reads == 2 && p.nonzero == 0 && fp_in_step(&p));

  fp_up(&p, &b, 2, 0);
  p.fail = -110;
  CHECK(fp_resync(&p, &b) == -110 && p.xfers == 1);
  fp_up(&p, &b, 2, 0);
  b.closed = 1;
  CHECK(fp_resync(&p, &b) == -ESHUTDOWN && p.xfers == 0 && p.sent == 0);
}

/* A recovery (src/pic_bus.h), under one hold of the lock. A PIC the resync
 * does not bring back gets no write: refused after garbage, after a
 * transfer that failed in its phase read, padding or ID read, or after
 * padding with no ID read behind it. One brought back gets every output
 * written again under the same hold, and a resync with padding is
 * counted; one found in step is not counted, and a rewrite that fails is
 * answered. */
static void test_recover_core(void)
{
  struct fake_pic p;
  struct pic_bus b;
  uint8_t tx[PIC_PHASE_READ_BYTES], rx[PIC_PHASE_READ_BYTES];
  int restored, k;

  fp_up(&p, &b, 2, 0);
  p.garbage = 1;
  fp_buffers(tx, rx);
  restored = 99;
  CHECK(pic_bus_recover(&b, &fp_ops, &p, tx, rx, &restored) == -ENODEV);
  CHECK(p.restores == 0 && restored == 0 && b.resyncs == 0 && !p.locked);
  /* one byte out, and its phase read (1), padding (2) or ID read (3) fails
   * after part of it went out: that error, and no write */
  for (k = 1; k <= 3; k++) {
    fp_up(&p, &b, 2, 0);
    p.fail = -110;
    p.fail_at = k;
    fp_buffers(tx, rx);
    CHECK(pic_bus_recover(&b, &fp_ops, &p, tx, rx, &restored) == -110);
    CHECK(p.restores == 0 && pic_bus_resyncs(&b) == 0 && p.host_writes == 0 && !p.locked);
  }
  /* one byte out, padded on the first try, then garbage from its ID read
   * on: refused, and no write */
  fp_up(&p, &b, 2, 0);
  p.garbage_from = PIC_PHASE_READ_BYTES + 2;
  p.garbage_to = (size_t)-1;
  fp_buffers(tx, rx);
  CHECK(pic_bus_recover(&b, &fp_ops, &p, tx, rx, &restored) == -ENODEV);
  CHECK(p.restores == 0 && pic_bus_resyncs(&b) == 0);

  fp_up(&p, &b, 2, 0);
  fp_buffers(tx, rx);
  CHECK(pic_bus_recover(&b, &fp_ops, &p, tx, rx, &restored) == 1 && restored == 0);
  CHECK(p.restores == 1 && p.restored_locked && b.resyncs == 1);
  CHECK(fp_count(&p, 'L') == 1 && fp_count(&p, 'U') == 1 && p.steps[0] == 'L' &&
        p.steps[p.nsteps - 1] == 'U' && fp_in_step(&p));

  fp_up(&p, &b, 0, 0);
  p.restore_ret = -5;
  fp_buffers(tx, rx);
  CHECK(pic_bus_recover(&b, &fp_ops, &p, tx, rx, &restored) == 0 && restored == -5);
  CHECK(p.restores == 1 && b.resyncs == 0);
}

/* A run of failed reads (src/pic_sampler_core.h). A PIC gone from the
 * start: reported once, a resync at once and then once a second, the
 * failed resync reported once, and the failed reads readable while the
 * means refuse. Answering again with no resync, the run ends once a
 * recovery is due, the outputs written again, reported once. A second run
 * is reported again, its failed resync too, and its count starts over. A
 * PIC a resync brings back, or finds in step: the run ends at the resync,
 * reported with its padding, and the good reads after it call for
 * nothing. */
static void test_recover(void)
{
  struct fake f;
  struct pic_sampler_core c;
  struct pic_sampler_means m;
  int i;

  fake_up(&f, &c);
  f.clock = 1000 * MS;
  f.regs[0] = 0;
  f.resync_ret = -ENODEV;
  for (i = 0; i < 125; i++) {                 /* 1000 ms to 3480 ms */
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
    f.clock += 20 * MS;
  }
  CHECK(f.rep[PIC_REPORT_LOST] == 1 && f.rep[PIC_REPORT_RESYNC_FAILED] == 1);
  CHECK(f.n_resync == 3);                     /* at 1000, 2000 and 3000 ms */
  CHECK(pic_sampler_means_read(&c, &fake_ops, &f, &m) == -1);
  CHECK(pic_sampler_errors_read(&c, &fake_ops, &f) == 125);

  f.regs[0] = PIC_ID_BENCH;
  for (i = 0; i < 25; i++) {                  /* 3500 ms to 3980 ms */
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
    f.clock += 20 * MS;
  }
  CHECK(f.n_restore == 0 && f.rep[PIC_REPORT_BACK] == 0);
  for (i = 0; i < 25; i++) {                  /* 4000 ms to 4480 ms */
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
    f.clock += 20 * MS;
  }
  CHECK(f.n_restore == 1 && f.rep[PIC_REPORT_BACK] == 1 && f.last_failed == 125);
  CHECK(f.n_resync == 3 && f.rep[PIC_REPORT_LOST] == 1);

  /* a second run from 4500 ms: its first resync is due at 5000 ms and
   * fails; the one at 6000 ms brings the PIC back after 76 failed reads */
  f.regs[0] = 0;
  for (i = 0; i < 50; i++) {                  /* 4500 ms to 5480 ms */
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
    f.clock += 20 * MS;
  }
  CHECK(f.rep[PIC_REPORT_LOST] == 2 && f.rep[PIC_REPORT_RESYNC_FAILED] == 2 && f.n_resync == 4);
  f.resync_ret = 2;
  for (i = 0; i < 26; i++) {                  /* 5500 ms to 6000 ms */
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
    f.clock += 20 * MS;
  }
  CHECK(f.rep[PIC_REPORT_RESYNCED] == 1 && f.last_pads == 2 && f.last_failed == 76);
  CHECK(pic_sampler_errors_read(&c, &fake_ops, &f) == 201);

  /* a resync that finds the PIC in step, no padding, ends the run too */
  fake_up(&f, &c);
  f.clock = 1000 * MS;
  f.regs[0] = 0;
  f.resync_ret = 0;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
  CHECK(f.rep[PIC_REPORT_RESYNCED] == 1 && f.last_pads == 0 && f.rep[PIC_REPORT_RESYNC_FAILED] == 0);
  f.regs[0] = PIC_ID_BENCH;
  for (i = 0; i < 100; i++) {
    f.clock += 20 * MS;
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
  }
  CHECK(f.n_restore == 0 && f.rep[PIC_REPORT_BACK] == 0);

  fake_up(&f, &c);
  f.clock = 1000 * MS;
  f.regs[0] = 0x5300;
  f.resync_ret = 1;
  CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == -1);
  CHECK(f.n_resync == 1 && f.rep[PIC_REPORT_RESYNCED] == 1 && f.last_pads == 1 && f.last_failed == 1);
  f.regs[0] = PIC_ID_BENCH;
  for (i = 0; i < 100; i++) {
    f.clock += 20 * MS;
    CHECK(pic_sampler_cycle(&c, &fake_ops, &f) == 0);
  }
  CHECK(f.n_restore == 0 && f.rep[PIC_REPORT_BACK] == 0 && f.rep[PIC_REPORT_LOST] == 1);
}

/* The shutdown's order (src/pic_bus.h): the sampler stopped, then the bus
 * closed with the driver's zero as its pre-close (pic_bus_close: the lock
 * taken, the outputs written zero on the open bus, the flag set, the lock
 * released), then the LED queue flushed. */
static struct pic_bus c_bus;
static void close_step(void *ctx, char c)
{
  char *s = ctx;
  size_t n = strlen(s);
  s[n] = c;
  s[n + 1] = '\0';
}
static void c_stop(void *ctx) { close_step(ctx, 'S'); }
static void c_lock(void *ctx) { close_step(ctx, 'L'); }
static void c_unlock(void *ctx) { close_step(ctx, c_bus.closed ? 'U' : 'u'); }
static int c_zero(void *ctx) { close_step(ctx, c_bus.closed ? 'z' : 'Z'); return 0; }
static const struct pic_bus_ops c_bus_ops = { .lock = c_lock, .unlock = c_unlock, .pre_close = c_zero };
static void c_close(void *ctx) { (void)pic_bus_close(&c_bus, &c_bus_ops, ctx); }
static void c_flush(void *ctx) { close_step(ctx, 'F'); }

static void test_close(void)
{
  static const struct pic_close_ops ops = { .stop_sampler = c_stop, .close_bus = c_close, .flush_leds = c_flush };
  char steps[8] = "";

  memset(&c_bus, 0, sizeof(c_bus));
  pic_close(&ops, steps);
  CHECK(strcmp(steps, "SLZUF") == 0 && c_bus.closed);
}

int main(void)
{
  test_partial();
  test_wrap_exact();
  test_step();
  test_rounding();
  test_init_refuses();
  test_clear();
  test_policy();
  test_fresh();
  test_take();
  test_frames();
  test_single_read();
  test_id();
  test_cycle();
  test_tick();
  test_readers();
  test_means_text();
  test_snapshot();
  test_start_stop();
  test_phase();
  test_outputs();
  test_bus();
  test_resync();
  test_recover_core();
  test_recover();
  test_close();
  if (failures) {
    fprintf(stderr, "pic_stats_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("pic_stats_test: all passed\n");
  return 0;
}
