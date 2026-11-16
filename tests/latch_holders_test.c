// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * latch_holders_test.c
 *
 * Host-side test for the laser latch's holders (src/latch_holders.h). The
 * policy decides, for every write to cnc/laser_latch (the controller) and
 * cnc/laser_latch_cooling (the cooling engine), what the holders become
 * and what the LATCH_RESET line does. These tests pin the rules:
 *
 *   - every holder holds after a final close;
 *   - a lock drives the line locked, every time it is written;
 *   - the cooling engine's lock is never undone by the controller: its
 *     unlock is refused and changes nothing while the engine holds;
 *   - the cooling engine's lock takes the controller's bit with it, and its
 *     release never moves the line, so the latch reopens only at a
 *     controller unlock made after the engine's release;
 *   - the controller's unlock, alone, opens the latch; the FIRE drive
 *     comes back with it only while no run or ramp is in flight, and at a
 *     run start only with no holder and the line reading unlocked.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "latch_holders.h"

#include <stdio.h>
#include <stdlib.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* The line as the module drives it from the policy's answers: 1 locked
 * (LATCH_RESET high), 0 unlocked. */
static int line_after(int line, enum latch_drive d)
{
  return d == LATCH_DRIVE_LOCK ? 1 : d == LATCH_DRIVE_UNLOCK ? 0 : line;
}

/* After a final close every holder holds, and an unlock by the controller
 * is refused until the cooling engine releases. */
static void test_closed_holds_all(void)
{
  unsigned int h = latch_holders_closed();
  CHECK(h == LATCH_HOLDERS_ALL);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 0) == LATCH_DRIVE_REFUSED);
  CHECK(h == LATCH_HOLDERS_ALL);
}

/* A lock drives the line every time, whoever writes it and whatever the
 * holders were, so a lock repeated after a failed write lands. */
static void test_lock_always_drives(void)
{
  unsigned int h = 0;
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 1) == LATCH_DRIVE_LOCK);
  CHECK(h == LATCH_HOLDER_CONTROLLER);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 1) == LATCH_DRIVE_LOCK);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_COOLING, 1) == LATCH_DRIVE_LOCK);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_COOLING, 1) == LATCH_DRIVE_LOCK);
  CHECK(h == LATCH_HOLDERS_ALL);
}

/* The controller reads the verdict, the engine locks, the controller
 * unlocks: the unlock is refused and changes nothing, so the engine's lock
 * stands. */
static void test_controller_cannot_undo_cooling(void)
{
  unsigned int h = 0;
  CHECK(latch_holders_write(&h, LATCH_HOLDER_COOLING, 1) == LATCH_DRIVE_LOCK);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 0) == LATCH_DRIVE_REFUSED);
  CHECK(h == LATCH_HOLDERS_ALL);
}

/* The engine locks under an open window (the controller unlocked), then
 * releases: its release leaves the line where its lock put it, and the
 * controller's bit, which the lock took, still holds. Only a fresh unlock
 * by the controller opens the latch. */
static void test_cooling_release_never_reopens(void)
{
  unsigned int h = 0;
  int line = 0;                                   /* the window is open */
  line = line_after(line, latch_holders_write(&h, LATCH_HOLDER_COOLING, 1));
  CHECK(line == 1);
  CHECK(h == LATCH_HOLDERS_ALL);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_COOLING, 0) == LATCH_DRIVE_NONE);
  CHECK(h == LATCH_HOLDER_CONTROLLER);
  CHECK(line == 1);
  line = line_after(line, latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 0));
  CHECK(line == 0);
  CHECK(h == 0);
  /* A release that finds the engine not holding changes nothing. */
  CHECK(latch_holders_write(&h, LATCH_HOLDER_COOLING, 0) == LATCH_DRIVE_NONE);
  CHECK(h == 0);
}

/* The controller's own lock and unlock with no engine lock: the plain
 * arm and disarm. */
static void test_controller_lock_unlock(void)
{
  unsigned int h = LATCH_HOLDER_CONTROLLER;
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 0) == LATCH_DRIVE_UNLOCK);
  CHECK(h == 0);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 0) == LATCH_DRIVE_UNLOCK);
  CHECK(latch_holders_write(&h, LATCH_HOLDER_CONTROLLER, 1) == LATCH_DRIVE_LOCK);
  CHECK(h == LATCH_HOLDER_CONTROLLER);
}

/* The FIRE drive: an unlock brings it back only with no run and no ramp;
 * a run start only with no holder and the line reading unlocked. */
static void test_fire_drive(void)
{
  CHECK(latch_unlock_fire_drive(0, 0));
  CHECK(!latch_unlock_fire_drive(1, 0));
  CHECK(!latch_unlock_fire_drive(0, 1));
  CHECK(latch_run_fire_drive(0, 0));
  CHECK(!latch_run_fire_drive(LATCH_HOLDER_CONTROLLER, 0));
  CHECK(!latch_run_fire_drive(LATCH_HOLDER_COOLING, 0));
  CHECK(!latch_run_fire_drive(0, 1));
}

int main(void)
{
  test_closed_holds_all();
  test_lock_always_drives();
  test_controller_cannot_undo_cooling();
  test_cooling_release_never_reopens();
  test_controller_lock_unlock();
  test_fire_drive();

  if (failures) {
    fprintf(stderr, "latch_holders_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("latch_holders_test: all checks passed\n");
  return EXIT_SUCCESS;
}
