// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * feed_test.c
 *
 * Host-side test for when the charge-pump feed toggles (src/cnc_feed.h).
 * The feed keeps the laser supply armed; it runs in softirq context, which
 * a spin with preemption off does not starve, so it also needs the
 * liveness token a starved thread stops stamping. The cases pin:
 *
 *   - no feed while no run is in progress, whatever the token says;
 *   - no feed once the token is older than the lease, and a feed up to it;
 *   - the token's age taken across the tick counter's wrap, and a stamp
 *     ahead of now read as stale;
 *   - the feed's decision as the timer callback makes it (cnc_feed_now):
 *     the driver state that feeds, the lease in ticks at the image's HZ,
 *     the token's stamp and age;
 *   - the lease itself: at most 1 s, and the lease plus the one-shot under
 *     the earliest soft-lockup report;
 *   - played on a fake clock at the feed's 200 ms period, a run whose
 *     token stops at a hang gets its last edge no later than the lease
 *     after the hang, and none after.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
/* The image's tick: CONFIG_HZ=100, so a tick is 10 ms. */
#define HZ 100
#include "cnc_feed.h"

#include <stdio.h>
#include <stdlib.h>

#define TICK_MS     10u
#define LEASE       (CNC_LIVENESS_LEASE_MS / TICK_MS)
#define STAMP       (CNC_LIVENESS_STAMP_MS / TICK_MS)
/* The feed's period (cnc.c, CHARGE_PUMP_INTERVAL_NS). */
#define FEED        (200u / TICK_MS)
/* The HV one-shot's period on the bench reference (safing-chain page). */
#define ONE_SHOT_MS 454u
/* The earliest soft-lockup report with watchdog_thresh=2 (uEnv.txt): a
 * threshold of 4 s counted in 2^30 ns units, so just under 3.5 s. */
#define SOFTLOCKUP_EARLIEST_MS 3490u

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* Out of a run the feed never toggles, even on a fresh token. */
static void test_no_feed_out_of_a_run(void)
{
  CHECK(!cnc_feed_allowed(0, 1000u, 1000u, LEASE));
  CHECK(cnc_feed_allowed(1, 1000u, 1000u, LEASE));
}

/* A token up to the lease old feeds; one tick older does not. The thread
 * stamps several times within one lease. */
static void test_token_older_than_the_lease_stops_the_feed(void)
{
  CHECK(cnc_feed_allowed(1, 1000u + LEASE, 1000u, LEASE));
  CHECK(!cnc_feed_allowed(1, 1000u + LEASE + 1u, 1000u, LEASE));
  CHECK(STAMP * 5u <= LEASE);
}

/* The tick counter wraps: a token stamped just before the wrap is as old as
 * the ticks since, and a stamp ahead of now is stale, never fresh. */
static void test_age_across_the_wrap(void)
{
  CHECK(cnc_feed_allowed(1, 5u, 0xFFFFFFF0u, LEASE));
  CHECK(!cnc_feed_allowed(1, 0xFFFFFFF0u + LEASE + 1u, 0xFFFFFFF0u, LEASE));
  CHECK(!cnc_feed_allowed(1, 1000u, 1001u, LEASE));
}

/* The callback's decision: only the running state feeds; the lease is
 * 1000 ms in ticks of 10 ms, so a token 100 ticks old feeds and one 101
 * ticks old does not; the thread's stamp is the token the feed reads, and
 * its age is taken from now back to it. */
static void test_the_callbacks_decision(void)
{
  struct cnc_liveness token;
  cnc_liveness_stamp(&token, 5000u);
  CHECK(cnc_liveness_age(&token, 5030u) == 30u);
  CHECK(cnc_feed_now(STATE_RUNNING, &token, 5030u));
  CHECK(!cnc_feed_now(STATE_IDLE, &token, 5030u));
  CHECK(!cnc_feed_now(STATE_DISABLED, &token, 5030u));
  CHECK(!cnc_feed_now(STATE_FAULT, &token, 5030u));
  CHECK(!cnc_feed_now(STATE_UNDERRUN, &token, 5030u));
  CHECK(cnc_feed_now(STATE_RUNNING, &token, 5000u + 100u));
  CHECK(!cnc_feed_now(STATE_RUNNING, &token, 5000u + 101u));
  cnc_liveness_stamp(&token, 5101u);
  CHECK(cnc_feed_now(STATE_RUNNING, &token, 5101u));
}

/* The lease, in absolute terms: no more than 1 s, and the lease plus the
 * one-shot ends the beam before the earliest soft-lockup report, which is
 * the bound the token improves on. */
static void test_the_lease_bound(void)
{
  CHECK(CNC_LIVENESS_LEASE_MS <= 1000u);
  CHECK(CNC_LIVENESS_LEASE_MS + ONE_SHOT_MS < SOFTLOCKUP_EARLIEST_MS);
  CHECK(CNC_LIVENESS_LEASE_TICKS * TICK_MS == CNC_LIVENESS_LEASE_MS);
}

/* The bound, on a fake clock: a run starts at 0 and feeds every FEED ticks
 * while the callback's decision says so; the thread stamps every STAMP
 * ticks until a hang at @hang. The feed rearms only while it toggled, as
 * the timer does. The last edge comes no later than the lease after the
 * hang, and later than the hang itself (no feed stops early on a live
 * token). */
static void run_until_the_feed_ends(uint32_t base, uint32_t hang)
{
  struct cnc_liveness token;
  uint32_t t, stamp = base, last_edge = base;
  cnc_liveness_stamp(&token, base);
  for (t = base + FEED; ; t += FEED) {
    uint32_t s;
    /* The thread's stamps up to now, none past the hang. */
    for (s = stamp + STAMP; (uint32_t)(s - base) <= (uint32_t)(t - base) &&
                            (uint32_t)(s - base) <= hang; s += STAMP) {
      stamp = s;
      cnc_liveness_stamp(&token, s);
    }
    if (!cnc_feed_now(STATE_RUNNING, &token, t)) {
      break;
    }
    last_edge = t;
    if ((uint32_t)(t - base) > hang + LEASE + FEED) {
      CHECK(0);   /* the feed outlived the bound */
      return;
    }
  }
  CHECK((uint32_t)(last_edge - base) <= hang + LEASE);
  CHECK((uint32_t)(last_edge - base) + FEED > hang);
}

static void test_a_hang_ends_the_feed_within_the_lease(void)
{
  uint32_t hang;
  for (hang = 0; hang < 3u * FEED; hang++) {
    run_until_the_feed_ends(1000u, 50u * FEED + hang);
    run_until_the_feed_ends(0xFFFFFF00u, 50u * FEED + hang);   /* across the wrap */
  }
}

int main(void)
{
  test_no_feed_out_of_a_run();
  test_token_older_than_the_lease_stops_the_feed();
  test_age_across_the_wrap();
  test_the_callbacks_decision();
  test_the_lease_bound();
  test_a_hang_ends_the_feed_within_the_lease();

  if (failures) {
    fprintf(stderr, "feed_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("feed_test: all checks passed\n");
  return EXIT_SUCCESS;
}
