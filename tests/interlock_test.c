// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * interlock_test.c
 *
 * Host-side test for the remote-interlock latch policy (src/cnc_interlock.c).
 * The policy decides the level of the INTERLOCK_LATCH_RESET line (1 = set the
 * hardware latch, emission blocked) from the gpio-keys switch device's view of
 * the loop. These tests pin the safety-relevant behavior:
 *
 *   - blocked until a switch device attaches and reports the loop closed;
 *   - an open loop sets the latch, a closed loop releases it, and any
 *     reading other than 0 is open;
 *   - losing the switch device (unobservable loop) re-blocks;
 *   - unrelated input events never touch the line;
 *   - the line is only written when the wanted level changes;
 *   - each device keeps its own reading: one device open blocks, whatever
 *     another reads, and an edge from a device that has detached counts
 *     for nothing;
 *   - a check against the device's own switch state blocks a loop that
 *     opened with no event reaching the handler, and a check that finds the
 *     two apart blocks until one finds them agreeing;
 *   - only the node the cnc node names is the switch device, and a cnc
 *     node that names none attaches nothing.
 *
 * Copyright 2020-2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "cnc_interlock.h"

#include <stdio.h>
#include <stdlib.h>

/* ---- drive recorder ---- */

static int drive_level = -1;   /* last level written to the line */
static int drive_writes = 0;   /* how many times the line was written */

static void record_drive(struct cnc_interlock *il, int level)
{
  (void)il;
  drive_level = level;
  drive_writes++;
}

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

static void reset_recorder(void)
{
  drive_level = -1;
  drive_writes = 0;
}

/* ---- cases ---- */

/* Fresh state: blocked, and the block is written out immediately. */
static void test_init_blocks(void)
{
  struct cnc_interlock il;
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  CHECK(drive_level == 1);
  CHECK(drive_writes == 1);
  CHECK(cnc_interlock_level(&il) == 1);
}

/* A switch device attaching with the loop closed releases the latch;
 * attaching with the loop open keeps it set. */
static void test_attach_reports_loop(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};

  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);
  CHECK(drive_writes == 2);

  struct cnc_interlock_dev b = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &b, true);
  CHECK(drive_level == 1);
  CHECK(drive_writes == 1);   /* already blocked: no second write */
}

/* Loop edges after attach: open -> set, closed -> release. */
static void test_events_follow_loop(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);

  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 0);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  CHECK(drive_level == 1);
  CHECK(drive_writes == 5);   /* init, attach, open, closed, open */
}

/* The input core hands a handler the value a device reported, unchanged:
 * any reading other than 0 is open, a 2 and a -1 included. */
static void test_any_nonzero_reading_is_open(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 2);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 0);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, -1);
  CHECK(drive_level == 1);
}

/* Attached with the loop already open (a Pro whose external chain is
 * unlocked at boot): stays blocked, releases on the closing edge. */
static void test_open_at_boot(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, true);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 0);
}

/* Anything that is not the interlock switch is ignored, in both level states. */
static void test_unrelated_events_ignored(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);
  cnc_interlock_event(&il, &a, EV_SW, 3, 1);            /* doors */
  cnc_interlock_event(&il, &a, EV_SW, 4, 0);            /* hv_enable readback */
  cnc_interlock_event(&il, &a, EV_SW, 6, 1);            /* interlock_latch readback */
  cnc_interlock_event(&il, &a, EV_KEY, CNC_INTERLOCK_SW_CODE, 1);
  cnc_interlock_event(&il, &a, EV_SYN, 0, 0);
  CHECK(drive_level == 0);
  CHECK(drive_writes == 2);

  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, 3, 0);
  cnc_interlock_event(&il, &a, EV_KEY, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 1);
  CHECK(drive_writes == 3);
}

/* Repeated same-state events do not rewrite the line. */
static void test_no_redundant_writes(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_writes == 2);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  CHECK(drive_writes == 3);
  CHECK(drive_level == 1);
}

/* Losing the switch device makes the loop unobservable: block, and stay
 * blocked through stray events, until a device attaches again. */
static void test_detach_blocks(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);
  cnc_interlock_detach(&il, &a);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 1);            /* nobody attached: a stray "closed" cannot release */
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);
  /* Detaching more times than attached never goes negative or releases. */
  cnc_interlock_detach(&il, &a);
  cnc_interlock_detach(&il, &a);
  CHECK(drive_level == 1);
  cnc_interlock_attach(&il, &a, false);
  CHECK(drive_level == 0);
}

/* Two devices reporting the switch with conflicting readings: one open
 * blocks, whatever the other reads, and the line releases only when both
 * read closed. A device that leaves takes its own reading with it. */
static void test_one_device_open_blocks(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0}, b = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, true);
  cnc_interlock_attach(&il, &b, false);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &b, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 1);            /* b's "closed" does not release a's "open" */
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 0);
  cnc_interlock_event(&il, &b, EV_SW, CNC_INTERLOCK_SW_CODE, 1);
  CHECK(drive_level == 1);
  cnc_interlock_detach(&il, &b);
  CHECK(drive_level == 0);            /* a reads closed and is still attached */
  cnc_interlock_detach(&il, &a);
  CHECK(drive_level == 1);
}

/* An edge that arrives after a device has detached (the disconnect detaches
 * before the handle closes) changes nothing: the device, back with the loop
 * open, still blocks. */
static void test_an_edge_after_detach_is_ignored(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, true);
  cnc_interlock_detach(&il, &a);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  cnc_interlock_attach(&il, &a, true);
  CHECK(drive_level == 1);
}

/* A reader that takes the device for itself keeps every event from the
 * handler: the loop opens with no event, and the check against the
 * device's own switch state blocks it. The block stands while the state
 * stays open, and the closing edge, which arrives once the grab is gone,
 * releases it. */
static void test_check_blocks_a_loop_opened_unseen(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, false);
  cnc_interlock_check(&il, &a, false);
  CHECK(drive_level == 0);            /* agreeing: nothing changes */
  cnc_interlock_check(&il, &a, true);
  CHECK(drive_level == 1);
  cnc_interlock_check(&il, &a, true);
  CHECK(drive_level == 1);
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 0);
}

/* A check that finds the reading and the state apart counts the device
 * open until a check finds them agreeing, whichever way they were apart:
 * a closing edge the handler never saw holds the line one more check,
 * then the state's "closed" releases it. */
static void test_mismatch_counts_open_until_agreeing(void)
{
  struct cnc_interlock il;
  struct cnc_interlock_dev a = {0};
  reset_recorder();
  cnc_interlock_init(&il, record_drive);
  cnc_interlock_attach(&il, &a, true);
  cnc_interlock_check(&il, &a, false);
  CHECK(drive_level == 1);            /* apart: open */
  cnc_interlock_event(&il, &a, EV_SW, CNC_INTERLOCK_SW_CODE, 0);
  CHECK(drive_level == 1);            /* an event does not clear what a check found */
  cnc_interlock_check(&il, &a, false);
  CHECK(drive_level == 0);
}

/* Only the node the cnc node names (its phandle): a parent with no node,
 * another node (a second gpio-keys node of the same name included), and
 * any node at all when the cnc node names none, are not the switch
 * device. */
static void test_switch_device_match(void)
{
  int switches = 0, other = 0;
  CHECK(cnc_interlock_is_switch_device(&switches, &switches));
  CHECK(!cnc_interlock_is_switch_device(NULL, &switches));
  CHECK(!cnc_interlock_is_switch_device(&other, &switches));
  CHECK(!cnc_interlock_is_switch_device(&switches, NULL));
  CHECK(!cnc_interlock_is_switch_device(NULL, NULL));
}

int main(void)
{
  test_init_blocks();
  test_attach_reports_loop();
  test_events_follow_loop();
  test_any_nonzero_reading_is_open();
  test_open_at_boot();
  test_unrelated_events_ignored();
  test_no_redundant_writes();
  test_detach_blocks();
  test_one_device_open_blocks();
  test_an_edge_after_detach_is_ignored();
  test_check_blocks_a_loop_opened_unseen();
  test_mismatch_counts_open_until_agreeing();
  test_switch_device_match();

  if (failures) {
    fprintf(stderr, "interlock_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("interlock_test: all checks passed\n");
  return EXIT_SUCCESS;
}
