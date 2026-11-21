// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * heater_lease_test.c
 *
 * Host-side test for the loop heater's lease (src/heater_lease.h): a duty
 * above zero lapses at the end of its lease and not before, a write again
 * within the lease carries it on, a heater at zero never lapses, and a
 * lease parameter out of range is held to 2 to 60 s and stored back. Also
 * the steps the driver takes under its lock: a write (a duty above zero
 * starts a new lease, a zero does not, a value over full scale is refused
 * and changes nothing), and the PWM timer's edge, which looks at the lease
 * first (a lapsed heater goes to zero and is counted once) and drives the
 * pin from the duty that look leaves, a lapse on a rising edge included.
 * The driver's sequences (src/thermal_safe.h), over its recorded steps:
 * the TEC under the same lease (a write's lease before its pin, in one
 * hold of the lock; on holds to the lease's end and no further, where the
 * timer's edge drives the pin low and counts the lapse once; a writer that
 * writes again carries it on; off needs no lease; a write of 1 refused
 * once the shutdown has begun), the heater's write and edge in the same
 * sequences, and the orders of the safe state, remove, shutdown and
 * panic.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "heater_lease.h"
#include "thermal_safe.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

#define MS 1000000LL

static const long long t0_ns = 1000 * MS;

/* The driver's heater state, and its timer looking at the lease every
 * 10 ms (the heater's PWM period) from @from to @to. Returns how many of
 * the looks ended a lease. */
struct heater {
  unsigned short duty;
  long long until_ns;
  unsigned int lapses;
};

static int run_timer(struct heater *h, long long from, long long to)
{
  long long t;
  int ended = 0;
  for (t = from; t <= to; t += 10 * MS) {
    ended += heater_lease_tick(&h->duty, h->until_ns, t, &h->lapses);
  }
  return ended;
}

/* The write and the timer's look, as the driver strings them together. */
static void test_write_and_tick(void)
{
  struct heater h = { 0, 0, 0 };
  long long t0 = 1000 * MS;
  long long end;

  /* A heater never written has nothing to lapse. */
  CHECK(run_timer(&h, t0, t0 + 10000 * MS) == 0);
  CHECK(h.duty == 0 && h.lapses == 0);

  /* A write holds its duty to the lease's end; the look at the end takes
   * it to zero and counts it, and the looks after that count nothing. */
  heater_lease_write(&h.duty, &h.until_ns, 2162, t0, HEATER_LEASE_MS_DEFAULT);
  end = t0 + 5000 * MS;
  CHECK(h.duty == 2162 && h.until_ns == end);
  CHECK(run_timer(&h, t0, end - 10 * MS) == 0);
  CHECK(h.duty == 2162 && h.lapses == 0);
  CHECK(heater_lease_tick(&h.duty, h.until_ns, end, &h.lapses) == 1);
  CHECK(h.duty == 0 && h.lapses == 1);
  CHECK(run_timer(&h, end, end + 10000 * MS) == 0);
  CHECK(h.duty == 0 && h.lapses == 1);

  /* A write of zero turns it off at once, moves no lease, and is no lapse. */
  heater_lease_write(&h.duty, &h.until_ns, 65535, t0, HEATER_LEASE_MS_DEFAULT);
  heater_lease_write(&h.duty, &h.until_ns, 0, t0 + 1000 * MS, HEATER_LEASE_MS_DEFAULT);
  CHECK(h.duty == 0 && h.until_ns == end);
  CHECK(run_timer(&h, t0 + 1000 * MS, end + 1000 * MS) == 0);
  CHECK(h.lapses == 1);

  /* A lease at the minimum outlasts a 1 Hz writer whose write comes 900 ms
   * late; when the writes stop, the heater is off one lease later. The
   * lapses count since load: this is the second. */
  {
    long long t = t0;
    int i;
    heater_lease_write(&h.duty, &h.until_ns, 2162, t, 0);
    for (i = 0; i < 60; i++) {
      long long next = t + 1000 * MS + (i == 30 ? 900 * MS : 0);
      CHECK(run_timer(&h, t, next) == 0);
      t = next;
      heater_lease_write(&h.duty, &h.until_ns, 2162, t, 0);
    }
    CHECK(h.duty == 2162 && h.lapses == 1);
    CHECK(run_timer(&h, t, t + HEATER_LEASE_MS_MIN * MS - 10 * MS) == 0);
    CHECK(run_timer(&h, t + HEATER_LEASE_MS_MIN * MS, t + 10000 * MS) == 1);
    CHECK(h.duty == 0 && h.lapses == 2);
  }
}

/* The heater's software PWM, edge by edge as its timer takes them. The pin
 * (1: the heater on) is high for the duty's part of the period and low for
 * the rest, low at 0 and high at full. Every edge looks at the lease, so
 * when the writes stop the first edge at or after the lease's end drives
 * the pin low, within one period of it, and no edge raises it again. */
static void test_pwm_edge(void)
{
  struct heater h = { 2162, 1000000 * MS, 0 };
  long long t, end, next, first_after = -1, longest = 0;
  int level, next_level, high_after = 0;
  unsigned int f;

  CHECK(heater_pwm_edge(&h.duty, h.until_ns, t0_ns, &h.lapses, 0, &next_level, &next) == 0);
  CHECK(next_level == 1 && next == 329895);
  CHECK(heater_pwm_edge(&h.duty, h.until_ns, t0_ns, &h.lapses, 1, &next_level, &next) == 0);
  CHECK(next_level == 0 && next == 9669952);
  h.duty = 0;
  heater_pwm_edge(&h.duty, h.until_ns, t0_ns, &h.lapses, 1, &next_level, &next);
  CHECK(next_level == 0 && next == HEATER_PWM_PERIOD_NS);
  h.duty = HEATER_DUTY_MAX;
  heater_pwm_edge(&h.duty, h.until_ns, t0_ns, &h.lapses, 0, &next_level, &next);
  CHECK(next_level == 1 && next == HEATER_PWM_PERIOD_NS);

  h.duty = 0;
  h.lapses = 0;
  t = t0_ns;
  heater_lease_write(&h.duty, &h.until_ns, 2162, t, HEATER_LEASE_MS_DEFAULT);
  end = h.until_ns;
  level = 0;
  while (t < end + 1000 * MS) {
    heater_pwm_edge(&h.duty, h.until_ns, t, &h.lapses, level, &next_level, &next);
    if (t >= end && first_after < 0) {
      first_after = t;
    }
    if (t >= end && next_level) {
      high_after = 1;
    }
    level = next_level;
    t += next;
  }
  CHECK(first_after >= end && first_after < end + HEATER_PWM_PERIOD_NS);
  CHECK(!high_after && h.duty == 0 && h.lapses == 1);

  /* The lapse on a rising edge: the pin is low, and the edge at the
   * lease's end would raise it for the duty's part. The look at the lease
   * comes first, so the edge drives the pin from the duty it leaves, and
   * the pin stays low. */
  h.duty = 0;
  h.lapses = 0;
  heater_lease_write(&h.duty, &h.until_ns, 2162, t0_ns, HEATER_LEASE_MS_DEFAULT);
  CHECK(heater_pwm_edge(&h.duty, h.until_ns, h.until_ns, &h.lapses, 0, &next_level, &next) == 1);
  CHECK(next_level == 0 && next == HEATER_PWM_PERIOD_NS && h.duty == 0 && h.lapses == 1);

  /* No part of a period is longer than the period. */
  for (f = 0; f <= HEATER_DUTY_MAX; f++) {
    if (heater_pwm_interval_ns(f) > longest) {
      longest = heater_pwm_interval_ns(f);
    }
  }
  CHECK(longest <= HEATER_PWM_PERIOD_NS);
}

/* A heater_pwm write over the duty's full scale is refused and changes
 * nothing: the duty written before holds, and its lease is not renewed.
 * Full scale itself is taken. */
static void test_store(void)
{
  struct heater h = { 0, 0, 0 };

  CHECK(heater_lease_store(&h.duty, &h.until_ns, 2162, t0_ns, HEATER_LEASE_MS_DEFAULT) == 0);
  CHECK(heater_lease_store(&h.duty, &h.until_ns, 70000, t0_ns + 4000 * MS, HEATER_LEASE_MS_DEFAULT) == -1);
  CHECK(h.duty == 2162 && h.until_ns == t0_ns + 5000 * MS);
  CHECK(heater_lease_store(&h.duty, &h.until_ns, HEATER_DUTY_MAX, t0_ns, HEATER_LEASE_MS_DEFAULT) == 0);
  CHECK(h.duty == HEATER_DUTY_MAX);
}

/* The driver's lease sequences (src/thermal_safe.h), with its steps
 * recorded: the heater's lock ('(' taken, ')' released) and the TEC's pin
 * ('1' or '0', the level driven), and for the pin whether the lock was
 * held and what the TEC's lease held at that moment. */
static char steps[32];
static int nsteps;
static struct thermal_leases L;
static int locked, pin_locked, pins, pin_level;
static unsigned short tec_at_pin;
static long long until_at_pin;

static void step(char c)
{
  if (nsteps < (int)sizeof(steps) - 1) {
    steps[nsteps++] = c;
    steps[nsteps] = '\0';
  }
}

static void steps_reset(void)
{
  nsteps = 0;
  steps[0] = '\0';
}

/* A shutdown that lands while a write waits for the lock: the lock is
 * taken with the leases already stopped. */
static int stop_at_lock;
static void r_lock(void *ctx) { (void)ctx; locked = 1; L.stopped |= stop_at_lock; step('('); }
static void r_unlock(void *ctx) { (void)ctx; locked = 0; step(')'); }
static void r_tec_pin(void *ctx, int level)
{
  (void)ctx;
  pins++;
  pin_level = level;
  pin_locked = locked;
  tec_at_pin = L.tec_on;
  until_at_pin = L.tec_until_ns;
  step(level ? '1' : '0');
}

static const struct thermal_safe_ops lease_ops = {
  .lock = r_lock,
  .unlock = r_unlock,
  .tec_pin = r_tec_pin,
};

/* The heater's timer, an edge every 10 ms from @from to @to with the
 * heater's pin low. Returns how many edges ended a lease. */
static int run_edges(long long from, long long to)
{
  long long now, next_ns;
  int ended = 0, level;
  for (now = from; now <= to; now += 10 * MS) {
    ended += thermal_lease_edge(&lease_ops, NULL, &L, now, &level, &next_ns);
  }
  return ended;
}

/* The TEC: a write of 1 writes its lease and then drives the pin high, in
 * one hold of the heater's lock; it holds to the lease's end, and the
 * timer's edge at the end drives the pin low under the lock and counts the
 * lapse, once; a writer that writes 1 again every second keeps it on; a
 * write of 0 drives the pin low at once with no lease and no lapse; once
 * the shutdown has begun, a write of 1 is refused and changes nothing,
 * and 0 is taken. The heater through the same sequences: its write under
 * the lock, and its look and next level on the same edge, which ends a
 * lapsed heater and drives no TEC pin. */
static void test_lease_sequences(void)
{
  long long end, now, next_ns;
  int i, lapsed = 0, level;

  memset(&L, 0, sizeof(L));
  pins = 0;
  /* Off needs nothing: a TEC never written never lapses, and its pin is
   * never driven. */
  CHECK(run_edges(t0_ns, t0_ns + 10000 * MS) == 0);
  CHECK(pins == 0 && L.tec_lapses == 0);

  steps_reset();
  CHECK(thermal_tec_store(&lease_ops, NULL, &L, 1, t0_ns, HEATER_LEASE_MS_DEFAULT) == 0);
  end = t0_ns + 5000 * MS;
  CHECK(strcmp(steps, "(1)") == 0 && pin_locked);
  CHECK(tec_at_pin == 1 && until_at_pin == end);
  CHECK(L.tec_on == 1 && L.tec_until_ns == end);

  pins = 0;
  CHECK(run_edges(t0_ns, end - 10 * MS) == 0);
  CHECK(pins == 0 && L.tec_lapses == 0);
  steps_reset();
  CHECK(thermal_lease_edge(&lease_ops, NULL, &L, end, &level, &next_ns) == 1);
  CHECK(strcmp(steps, "(0)") == 0 && pin_locked && L.tec_on == 0 && L.tec_lapses == 1);
  pins = 0;
  CHECK(run_edges(end, end + 10000 * MS) == 0);
  CHECK(pins == 0 && L.tec_lapses == 1);

  now = t0_ns;
  thermal_tec_store(&lease_ops, NULL, &L, 1, now, HEATER_LEASE_MS_DEFAULT);
  for (i = 0; i < 600; i++) {
    lapsed += run_edges(now, now + 1000 * MS - 10 * MS);
    now += 1000 * MS;
    thermal_tec_store(&lease_ops, NULL, &L, 1, now, HEATER_LEASE_MS_DEFAULT);
  }
  CHECK(!lapsed && L.tec_on == 1 && pin_level == 1 && L.tec_lapses == 1);

  steps_reset();
  CHECK(thermal_tec_store(&lease_ops, NULL, &L, 0, now + 500 * MS, HEATER_LEASE_MS_DEFAULT) == 0);
  CHECK(strcmp(steps, "(0)") == 0 && L.tec_on == 0 && L.tec_until_ns == now + 5000 * MS);
  CHECK(run_edges(now + 500 * MS, now + 10000 * MS) == 0);
  CHECK(L.tec_lapses == 1);

  L.stopped = 1;
  steps_reset();
  CHECK(thermal_tec_store(&lease_ops, NULL, &L, 1, now + 600 * MS, HEATER_LEASE_MS_DEFAULT) == -ESHUTDOWN);
  CHECK(strcmp(steps, "()") == 0 && L.tec_on == 0 && L.tec_until_ns == now + 5000 * MS);
  steps_reset();
  CHECK(thermal_tec_store(&lease_ops, NULL, &L, 0, now + 700 * MS, HEATER_LEASE_MS_DEFAULT) == 0);
  CHECK(strcmp(steps, "(0)") == 0 && L.tec_on == 0);
  CHECK(tec_store_level(0, 1) == 1 && tec_store_level(0, 0) == 0);
  CHECK(tec_store_level(1, 0) == 0 && tec_store_level(1, 1) == -ESHUTDOWN);
  /* The stop read under the lock: a shutdown that lands while the write
   * waits for it refuses the write. */
  memset(&L, 0, sizeof(L));
  stop_at_lock = 1;
  steps_reset();
  CHECK(thermal_tec_store(&lease_ops, NULL, &L, 1, t0_ns, HEATER_LEASE_MS_DEFAULT) == -ESHUTDOWN);
  CHECK(strcmp(steps, "()") == 0 && L.tec_on == 0);
  stop_at_lock = 0;

  memset(&L, 0, sizeof(L));
  steps_reset();
  CHECK(thermal_heater_store(&lease_ops, NULL, &L, HEATER_DUTY_MAX, t0_ns, HEATER_LEASE_MS_DEFAULT) == 0);
  CHECK(thermal_heater_store(&lease_ops, NULL, &L, 70000, t0_ns + MS, HEATER_LEASE_MS_DEFAULT) == -1);
  CHECK(strcmp(steps, "()()") == 0 && L.heater_duty == HEATER_DUTY_MAX && L.heater_until_ns == end);
  CHECK(thermal_lease_edge(&lease_ops, NULL, &L, end - 10 * MS, &level, &next_ns) == 0);
  CHECK(level == 1 && next_ns == HEATER_PWM_PERIOD_NS);
  pins = 0;
  CHECK(thermal_lease_edge(&lease_ops, NULL, &L, end, &level, &next_ns) == 1);
  CHECK(level == 0 && L.heater_duty == 0 && L.heater_lapses == 1 && pins == 0);

  /* A duty between off and full alternates the pin from the level the
   * timer kept, whatever the pad reads: on, then off. */
  memset(&L, 0, sizeof(L));
  CHECK(thermal_heater_store(&lease_ops, NULL, &L, HEATER_DUTY_MAX / 2, t0_ns, HEATER_LEASE_MS_DEFAULT) == 0);
  thermal_lease_edge(&lease_ops, NULL, &L, t0_ns + MS, &level, &next_ns);
  CHECK(level == 1 && L.heater_level == 1);
  thermal_lease_edge(&lease_ops, NULL, &L, t0_ns + 2 * MS, &level, &next_ns);
  CHECK(level == 0 && L.heater_level == 0);
}

/* The thermal driver's teardown steps, recorded in the order taken. A hold
 * of the heater's lock is recorded at its release by what it changed: 'S'
 * the leases marked stopped, 'Z' the heater's duty and the TEC's state
 * both at zero where either was not, ')' anything else. */
static struct thermal_leases at_lock;

static void o_lock(void *ctx) { (void)ctx; at_lock = L; }
static void o_unlock(void *ctx)
{
  (void)ctx;
  if (L.stopped && !at_lock.stopped) {
    step('S');
  } else if ((at_lock.heater_duty || at_lock.tec_on) && !L.heater_duty && !L.tec_on) {
    step('Z');
  } else {
    step(')');
  }
}
static void o_pins_low(void *ctx) { (void)ctx; step('P'); }
static void o_stop_timer(void *ctx) { (void)ctx; step('T'); }
static void o_heater_pin_low(void *ctx) { (void)ctx; step('L'); }
static void o_tec_pin(void *ctx, int level) { (void)ctx; step(level ? 'c' : 'C'); }
static void o_remove_attrs(void *ctx) { (void)ctx; step('A'); }
static void o_unregister_dms(void *ctx) { (void)ctx; step('D'); }
static void o_unregister_crash(void *ctx) { (void)ctx; step('N'); }
static void o_cancel_lapse_work(void *ctx) { (void)ctx; step('W'); }

static const struct thermal_safe_ops safe_ops = {
  .lock = o_lock,
  .unlock = o_unlock,
  .pins_low = o_pins_low,
  .stop_timer = o_stop_timer,
  .heater_pin_low = o_heater_pin_low,
  .tec_pin = o_tec_pin,
  .remove_attrs = o_remove_attrs,
  .unregister_dms = o_unregister_dms,
  .unregister_crash = o_unregister_crash,
  .cancel_lapse_work = o_cancel_lapse_work,
};

/* Both heat sources on, under their leases. */
static void leases_on(void)
{
  memset(&L, 0, sizeof(L));
  L.heater_duty = 2162;
  L.heater_until_ns = t0_ns + 5000 * MS;
  L.tec_on = 1;
  L.tec_until_ns = t0_ns + 4000 * MS;
  steps_reset();
}

/* The safe state (the dead man's switch) zeroes the heater's duty and the
 * TEC's state in one hold of the lock, so the running timer holds the
 * heater's pin low and finds no TEC lease to end, then takes the heater
 * and TEC pins low; the zeros are writes, not lapses, and move no lease.
 * Remove takes the attributes away first, so no write follows, takes the
 * notifiers away before the pins go, and stops the timer before it drives
 * the heater's pin low. Shutdown marks the leases stopped first, in a hold
 * of its own, then takes the safe state and stops the heater; the device
 * stays bound. A panic or an oops drives the two pins low and does nothing
 * else: no lock, no timer cancel. */
static void test_safe_orders(void)
{
  leases_on();
  thermal_safe_state(&safe_ops, NULL, &L);
  CHECK(strcmp(steps, "ZP") == 0);
  CHECK(L.heater_until_ns == t0_ns + 5000 * MS && L.tec_until_ns == t0_ns + 4000 * MS);
  CHECK(L.heater_lapses == 0 && L.tec_lapses == 0 && !L.stopped);

  leases_on();
  thermal_safe_remove(&safe_ops, NULL, &L);
  CHECK(strcmp(steps, "AZPDNTLW") == 0);

  leases_on();
  thermal_safe_shutdown(&safe_ops, NULL, &L);
  CHECK(strcmp(steps, "SZPTL") == 0 && L.stopped);

  leases_on();
  thermal_safe_panic(&safe_ops, NULL);
  CHECK(strcmp(steps, "LC") == 0);
}

int main(void)
{
  long long t0 = 1000 * MS;
  long long until = heater_lease_until(t0, HEATER_LEASE_MS_DEFAULT);

  /* A write holds for the lease, and lapses at its end. */
  CHECK(until == t0 + 5000 * MS);
  CHECK(!heater_lease_lapsed(2162, t0, until));
  CHECK(!heater_lease_lapsed(2162, until - 1, until));
  CHECK(heater_lease_lapsed(2162, until, until));
  CHECK(heater_lease_lapsed(65535, until + 3600000 * MS, until));

  /* A writer that writes again every second keeps it on for good. */
  {
    long long t = t0, u = until;
    int lapsed = 0, i;
    for (i = 0; i < 3600; i++) {
      t += 1000 * MS;
      lapsed |= heater_lease_lapsed(2162, t, u);
      u = heater_lease_until(t, HEATER_LEASE_MS_DEFAULT);
    }
    CHECK(!lapsed);
  }

  /* A heater at zero has nothing to lapse. */
  CHECK(!heater_lease_lapsed(0, until + 1, until));

  /* The parameter's range. */
  CHECK(heater_lease_ms_held(0) == 2000);
  CHECK(heater_lease_ms_held(1999) == 2000);
  CHECK(heater_lease_ms_held(2000) == 2000);
  CHECK(heater_lease_ms_held(2001) == 2001);
  CHECK(heater_lease_ms_held(5000) == 5000);
  CHECK(heater_lease_ms_held(60000) == 60000);
  CHECK(heater_lease_ms_held(60001) == 60000);
  CHECK(heater_lease_ms_held(4000000000u) == HEATER_LEASE_MS_MAX);
  CHECK(heater_lease_until(t0, 0) == t0 + 2000 * MS);
  /* Out of range at load, the parameter is held and stored back, so it
   * reads back as the lease in use; in range it is left as it is. */
  {
    unsigned int param = 0;
    CHECK(heater_lease_ms_take(&param) == 2000 && param == 2000);
    param = 5000;
    CHECK(heater_lease_ms_take(&param) == 5000 && param == 5000);
  }

  test_write_and_tick();
  test_pwm_edge();
  test_store();
  test_lease_sequences();
  test_safe_orders();

  if (failures) {
    fprintf(stderr, "heater_lease_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("heater_lease_test: all passed\n");
  return 0;
}
