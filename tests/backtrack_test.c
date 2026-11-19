// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * backtrack_test.c
 *
 * Host-side test for the bounds of a backward run over the pulse ring and
 * the run-start gate's answer (src/cnc_backtrack.h). A pause walks the
 * program backward with the laser off so the resume can lead back up to the
 * pause point over material the job already cut, and these bounds are what
 * keep that walk on genuine data. The cases pin:
 *
 *   - only played bytes are backtrackable (a job that has not played yet
 *     has no history, however much of it has been enqueued);
 *   - only resident bytes are backtrackable (a live feed overwrites the
 *     oldest played bytes as it tops the ring up);
 *   - the writer's retained gap is the floor, so a live-fed job keeps a
 *     pause's worth of history without the feeder arranging one;
 *   - the deceleration tail is held back, so a run that is allowed always
 *     ramps down instead of hitting the dead stop: the tail is never
 *     shorter than two bytes for every tick the deceleration plays, with
 *     two ramp intervals of latency on top and the waypoint tick's byte,
 *     at frequencies that are no multiple of 1000 too, and a ramp that
 *     never decelerates leaves no history;
 *   - the dead stop is the start of the job while the job fits the ring,
 *     and one byte less than a ring back once a live feed has wrapped it,
 *     so it never masks to the write index;
 *   - the run-start gate answers -ENODATA for a readable empty ring and
 *     -EIO for a ring whose play position is unreadable, never -ENODATA
 *     for the latter;
 *   - a failed channel-0 transfer (a timeout or a busy channel, or any
 *     failure of one that changes the ring's state) leaves the engine's
 *     state unknown, the run-start gate answers -EIO while it is, and only
 *     a data clear that lands makes it known again;
 *   - each call site's kind of transfer (a clear's from its flags), the
 *     halt of a running engine whose state is unknown, and the run start's
 *     commit, which refuses an engine whose state became unknown;
 *   - the run start's claim: one start at a time, refused before it changes
 *     anything, the rates held while it is claimed, and given back for the
 *     next; a stop request between a claim and its commit refuses the
 *     commit, across the generation's wrap;
 *   - a stepper fault refuses the commit latched, pending in its tasklet,
 *     or only on its line, unless that line is ignored;
 *   - the reboot stop: once it has run, an enable and a run start are
 *     refused with -ESHUTDOWN at their start and in their commits, every
 *     stop takes the shutdown pin set, and the stop leaves the state
 *     disabled, a fault kept as a fault.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "cnc_backtrack.h"

#include <stdio.h>
#include <stdlib.h>

/* The shipped geometry: a 32 MiB ring with a 32 KiB retained gap, played at
 * the 10 kHz print tick with the default 125 kHz/s ramp. */
#define RING      (32u * 1024u * 1024u)
#define GAP       (32u * 1024u)
#define PRINT_HZ  10000u
#define RAMP      125000u
/* The factory pause: back up 2000 ticks, lead the laser back on after 1950. */
#define PAUSE_TICKS 2000u

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

static uint32_t print_tail(void)
{
  return cnc_backtrack_decel_steps(PRINT_HZ, RAMP);
}

/* The deceleration as the ramp timer plays it, here in exact bytes: one
 * 10 ms interval at each frequency, the first at the step frequency, then
 * down by the ramp's update with a floor at 900 Hz, the floor's interval
 * included. */
static double played_decel(uint32_t freq, uint32_t ramp_rate)
{
  uint32_t delta = ramp_rate / 100u;
  double bytes = 0.0;
  for (;;) {
    bytes += freq / 100.0;
    if (freq <= 900u) {
      return bytes;
    }
    freq = (freq > 900u + delta) ? freq - delta : 900u;
  }
}

/* The tail: the ticks the deceleration plays, each interval counted whole,
 * and two ramp intervals at the step frequency for the waypoint's tasklet
 * and the ramp updates coming late, at two bytes a tick (a backward run
 * takes a power byte in the same tick as the step byte after it), and the
 * byte the waypoint's own tick can play after it. 2 x (461 + 200) + 1 at
 * the print tick (a v^2/2a tail of 400 is short even of the 459 ticks the
 * ramp plays); 2 x (3331 + 564) + 1 at the captured 28160 Hz tick, no
 * multiple of 1000. Never shorter than that byte and two bytes for every
 * tick of the deceleration played exactly and of the two intervals, at any
 * step frequency and ramp the module takes. A ramp too slow to decelerate
 * leaves no history. */
static void test_decel_tail(void)
{
  const uint32_t freqs[] = { 1000u, 10000u, 28160u, 100000u, 200000u };
  const uint32_t rates[] = { 10000u, 125000u, 250000u, 500000u };
  unsigned i, j;

  CHECK(print_tail() == 1323);
  CHECK(cnc_backtrack_decel_steps(28160u, RAMP) == 7791);
  for (i = 0; i < sizeof(freqs) / sizeof(freqs[0]); i++) {
    for (j = 0; j < sizeof(rates) / sizeof(rates[0]); j++) {
      CHECK(cnc_backtrack_decel_steps(freqs[i], rates[j]) >=
            1.0 + 2.0 * (played_decel(freqs[i], rates[j]) + 2.0 * freqs[i] / 100.0));
    }
  }
  CHECK(cnc_backtrack_decel_steps(PRINT_HZ, 0) == ~(uint32_t)0u);
  CHECK(cnc_backtrack_max_steps(RING, 0, 100u * 1024u * 1024u,
                                cnc_backtrack_decel_steps(PRINT_HZ, 0)) == 0);
}

/* Preloaded job, paused part way in: the history is what has played. */
static void test_preload_mid_job(void)
{
  const uint64_t job = 1024u * 1024u;
  const uint32_t played = 100u * 1024u;
  uint32_t unplayed = (uint32_t)job - played;
  uint32_t max = cnc_backtrack_max_steps(RING, unplayed, job, print_tail());

  CHECK(max == played - print_tail());
  CHECK(max > PAUSE_TICKS);
}

/* Preloaded job that has not played a byte: nothing to back into. The bytes
 * behind the play head are ring memory from whatever ran before. */
static void test_preload_nothing_played(void)
{
  const uint64_t job = 1024u * 1024u;
  CHECK(cnc_backtrack_max_steps(RING, (uint32_t)job, job, print_tail()) == 0);
}

/* Early in a preloaded job the whole of what has played is available, and a
 * pause deeper than that is not: the caller shortens its retrace. */
static void test_preload_early_pause(void)
{
  const uint64_t job = 1024u * 1024u;
  uint32_t played = 1423u;
  uint32_t max = cnc_backtrack_max_steps(RING, (uint32_t)job - played, job,
                                         print_tail());
  CHECK(max < PAUSE_TICKS);
  CHECK(max == 100);      /* 1423 played, 1323 of it owed to the tail */
}

/* A live feed several times the ring, topped up to the writer's gap: the
 * retained gap, less the byte the dead stop keeps, is the history, and it
 * covers the factory pause with room to spare. */
static void test_streamed_ring_full(void)
{
  const uint64_t total = 100u * 1024u * 1024u;
  uint32_t unplayed = RING - GAP;
  uint32_t max = cnc_backtrack_max_steps(RING, unplayed, total, print_tail());

  CHECK(max == GAP - 1u - print_tail());
  CHECK(max > PAUSE_TICKS);
}

/* The same feed with the ring half drained: more of it is history. */
static void test_streamed_ring_half(void)
{
  const uint64_t total = 100u * 1024u * 1024u;
  uint32_t unplayed = RING / 2u;
  uint32_t max = cnc_backtrack_max_steps(RING, unplayed, total, print_tail());

  CHECK(max == (RING / 2u) - 1u - print_tail());
}

/* The gap floor holds for every fill a writer can legally leave behind, once
 * the job has played more than the ring holds. */
static void test_gap_is_the_floor(void)
{
  const uint64_t total = 100u * 1024u * 1024u;
  uint32_t unplayed;

  for (unplayed = 0; unplayed <= RING - GAP; unplayed += 64u * 1024u) {
    uint32_t max = cnc_backtrack_max_steps(RING, unplayed, total, print_tail());
    CHECK(max >= GAP - 1u - print_tail());
    CHECK(max <= RING - unplayed);
    CHECK(max > PAUSE_TICKS);
  }
}

/* A soak outgrows 32 bits of enqueued bytes; the answer stays a ring-bounded
 * step count rather than wrapping into a large one. */
static void test_long_soak_does_not_wrap(void)
{
  const uint64_t total = 5000000000ULL;   /* past 4 GiB */
  uint32_t unplayed = 1024u;
  uint32_t max = cnc_backtrack_max_steps(RING, unplayed, total, print_tail());

  CHECK(max == RING - 1u - unplayed - print_tail());
}

/* An empty ring has no history, and a tail longer than the history clamps to
 * zero rather than underflowing into a huge allowance. */
static void test_no_history(void)
{
  CHECK(cnc_backtrack_max_steps(RING, 0, 0, print_tail()) == 0);
  CHECK(cnc_backtrack_max_steps(RING, 0, 100, print_tail()) == 0);
  CHECK(cnc_backtrack_max_steps(RING, 0, 100, 100000u) == 0);
}

/* The dead stop: the start of the job while the job fits the ring, one byte
 * less than a ring back once a live feed has wrapped it, from a job of
 * exactly one ring on. Either way it is a real index behind the write head,
 * so a backward run cannot walk out of genuine data, and it never masks to
 * the write index: a head that stopped there would read as an empty ring
 * that is also full. */
static void test_dead_stop_span(void)
{
  const uint32_t in = 0x1234u;            /* wrapped indexes are ordinary */
  const uint32_t mask = RING - 1u;
  uint64_t job = 1024u * 1024u;
  uint64_t streamed = 100u * 1024u * 1024u;

  CHECK(cnc_backtrack_span(RING, job) == job);
  CHECK(cnc_backtrack_span(RING, streamed) == RING - 1u);
  CHECK(cnc_backtrack_span(RING, RING) == RING - 1u);
  CHECK(cnc_backtrack_span(RING, RING - 1u) == RING - 1u);
  CHECK(cnc_backtrack_span(RING, 0) == 0);
  CHECK(((in - cnc_backtrack_span(RING, streamed)) & mask) != (in & mask));
  CHECK(((in - cnc_backtrack_span(RING, RING)) & mask) != (in & mask));
  /* in - span is the oldest genuine byte; the distance back to it is less
   * than the ring holds. */
  CHECK((uint32_t)(in - (in - cnc_backtrack_span(RING, job))) == job);
}

/* What the allowance is for: a run that is allowed can always be asked for,
 * played out, and decelerated inside genuine data. */
static void test_allowed_run_fits_the_history(void)
{
  const uint64_t total = 100u * 1024u * 1024u;
  uint32_t unplayed = RING - GAP;
  uint32_t max = cnc_backtrack_max_steps(RING, unplayed, total, print_tail());
  uint32_t history = RING - unplayed;

  CHECK(max + print_tail() <= history);
  CHECK(PAUSE_TICKS + print_tail() <= history);
}

/* The run-start gate: a readable ring with data runs; a readable empty ring
 * answers -ENODATA; a ring whose play position is unreadable answers -EIO
 * whatever the stale index says, never -ENODATA; an engine whose state is
 * unknown answers -EIO with data in a readable ring. */
static void test_run_gate_unreadable_is_not_empty(void)
{
  CHECK(cnc_run_gate_errno(false, 0, false) == 0);
  CHECK(cnc_run_gate_errno(false, 0, true) == -ENODATA);
  CHECK(cnc_run_gate_errno(false, -ETIMEDOUT, true) == -EIO);
  CHECK(cnc_run_gate_errno(false, -ETIMEDOUT, false) == -EIO);
  CHECK(cnc_run_gate_errno(false, -ENOMEM, true) != -ENODATA);
  CHECK(cnc_run_gate_errno(true, 0, false) == -EIO);
  CHECK(cnc_run_gate_errno(true, 0, true) == -EIO);
}

/* The engine's state after a channel-0 transfer. A timeout, or channel 0
 * still busy with one, leaves it unknown whatever the transfer was for; a
 * ring-changing transfer that fails any other way leaves it unknown; any
 * other failure and any other success leave it as it was; only a data
 * clear that succeeds makes it known again. */
static void test_engine_state_unknown_until_a_clear(void)
{
  /* A head sync (a read) that timed out, then one that found channel 0
   * still busy. */
  CHECK(cnc_engine_unknown_next(false, -ETIMEDOUT, false, false));
  CHECK(cnc_engine_unknown_next(false, -EIO, false, false));
  /* A tail publish that never reached channel 0; a read that did not. */
  CHECK(cnc_engine_unknown_next(false, -ENOMEM, true, false));
  CHECK(!cnc_engine_unknown_next(false, -ENOMEM, false, false));
  /* Once unknown, a successful publish, a clear that fails, or a read that
   * fails without reaching channel 0 keeps it. */
  CHECK(cnc_engine_unknown_next(true, 0, true, false));
  CHECK(cnc_engine_unknown_next(true, -ENOMEM, true, true));
  CHECK(cnc_engine_unknown_next(true, -ENOMEM, false, false));
  /* A data clear that lands makes it known. */
  CHECK(!cnc_engine_unknown_next(true, 0, true, true));
}

/* What each call site's transfer does to the ring, as cnc_engine_note takes
 * it: a clear of the program data resyncs, with or without the step
 * counters; a clear of the step counters alone leaves the ring alone; a
 * ring write that fails leaves the state unknown, a read that fails the
 * same way does not, and a ring write that lands does not resync. */
static void test_each_transfer_kind(void)
{
  CHECK(cnc_clear_xfer(CNC_BUFFER_CLEAR_DATA) == CNC_XFER_CLEARS_RING);
  CHECK(cnc_clear_xfer(CNC_BUFFER_CLEAR_DATA | CNC_BUFFER_CLEAR_POSITION) == CNC_XFER_CLEARS_RING);
  CHECK(cnc_clear_xfer(CNC_BUFFER_CLEAR_POSITION) == CNC_XFER_KEEPS_RING);
  CHECK(cnc_engine_after(false, -ENOMEM, CNC_XFER_CHANGES_RING, STATE_IDLE).unknown);
  CHECK(!cnc_engine_after(false, -ENOMEM, CNC_XFER_KEEPS_RING, STATE_IDLE).unknown);
  CHECK(cnc_engine_after(true, 0, CNC_XFER_CHANGES_RING, STATE_IDLE).unknown);
  CHECK(cnc_engine_after(true, 0, CNC_XFER_KEEPS_RING, STATE_IDLE).unknown);
  CHECK(!cnc_engine_after(true, 0, CNC_XFER_CLEARS_RING, STATE_IDLE).unknown);
}

/* An engine whose state becomes or stays unknown is halted only while it
 * runs: an idle, disabled or faulted driver is left in its state, and a
 * running engine whose state is known is never halted. */
static void test_unknown_halts_a_running_engine(void)
{
  CHECK(cnc_engine_after(false, -ETIMEDOUT, CNC_XFER_KEEPS_RING, STATE_RUNNING).halt);
  CHECK(cnc_engine_after(true, 0, CNC_XFER_CHANGES_RING, STATE_RUNNING).halt);
  CHECK(!cnc_engine_after(false, -ETIMEDOUT, CNC_XFER_KEEPS_RING, STATE_IDLE).halt);
  CHECK(!cnc_engine_after(false, -ETIMEDOUT, CNC_XFER_KEEPS_RING, STATE_DISABLED).halt);
  CHECK(!cnc_engine_after(false, -ETIMEDOUT, CNC_XFER_KEEPS_RING, STATE_FAULT).halt);
  CHECK(!cnc_engine_after(false, 0, CNC_XFER_CHANGES_RING, STATE_RUNNING).halt);
  CHECK(!cnc_engine_after(false, -ENOMEM, CNC_XFER_KEEPS_RING, STATE_RUNNING).halt);
}

/* The run start's commit: a fault, a stop that landed while the start ran,
 * and a state other than idle or disabled refuse it with -EPERM, whether or
 * not the engine's state is unknown; an engine whose state became unknown
 * in that window refuses it with -EIO; idle and disabled commit. */
static void test_run_commit(void)
{
  CHECK(cnc_run_commit_errno(false, false, STATE_IDLE, false, false) == 0);
  CHECK(cnc_run_commit_errno(false, false, STATE_DISABLED, false, false) == 0);
  CHECK(cnc_run_commit_errno(false, false, STATE_IDLE, true, false) == -EIO);
  CHECK(cnc_run_commit_errno(true, false, STATE_IDLE, false, false) == -EPERM);
  CHECK(cnc_run_commit_errno(false, true, STATE_IDLE, false, false) == -EPERM);
  CHECK(cnc_run_commit_errno(false, false, STATE_RUNNING, false, false) == -EPERM);
  CHECK(cnc_run_commit_errno(false, false, STATE_FAULT, false, false) == -EPERM);
  CHECK(cnc_run_commit_errno(true, false, STATE_IDLE, true, false) == -EPERM);
  CHECK(cnc_run_commit_errno(false, true, STATE_IDLE, true, false) == -EPERM);
}

/* The reboot stop. Once it has run, an enable and a run start are refused
 * at their start and in their commits with -ESHUTDOWN, ahead of every
 * other answer, so a start that was under way when it landed is refused
 * too. Every stop then takes the shutdown pin set; before it only a
 * disable's does. The stop leaves the state disabled from any state but a
 * fault, which stays a fault. */
static void test_reboot_stop(void)
{
  enum cnc_state s;

  CHECK(cnc_shutdown_errno(false) == 0);
  CHECK(cnc_shutdown_errno(true) == -ESHUTDOWN);
  CHECK(cnc_run_commit_errno(false, false, STATE_IDLE, false, true) == -ESHUTDOWN);
  CHECK(cnc_run_commit_errno(true, true, STATE_FAULT, true, true) == -ESHUTDOWN);
  CHECK(cnc_enable_commit_errno(false, false) == 0);
  CHECK(cnc_enable_commit_errno(true, false) == -EPERM);
  CHECK(cnc_enable_commit_errno(false, true) == -ESHUTDOWN);
  CHECK(cnc_enable_commit_errno(true, true) == -ESHUTDOWN);

  CHECK(cnc_stop_takes_shutdown_pins(STATE_DISABLED, false));
  CHECK(!cnc_stop_takes_shutdown_pins(STATE_IDLE, false));
  CHECK(!cnc_stop_takes_shutdown_pins(STATE_FAULT, false));
  for (s = STATE_IDLE; s <= STATE_UNDERRUN; s++) {
    CHECK(cnc_stop_takes_shutdown_pins(s, true));
    CHECK(cnc_reboot_stop_state(s) == (s == STATE_FAULT ? STATE_FAULT : STATE_DISABLED));
    CHECK(cnc_stop_takes_shutdown_pins(cnc_reboot_stop_state(s), true));
  }
}

/* The run start's claim, played as two writers would: while start A holds
 * it, start B is refused before it changes anything, and the step
 * frequency and ramp rate cannot change under A; A commits and gives the
 * claim back, and the next start goes, from idle or disabled only, with
 * the rates held under a claim from disabled too. */
static void test_one_run_start_at_a_time(void)
{
  struct cnc_start s = { 0u, false };
  unsigned int a = 0, b = 0;

  CHECK(cnc_start_claim(&s, STATE_IDLE, &a) == 0);
  CHECK(cnc_start_claim(&s, STATE_IDLE, &b) == -EPERM);
  CHECK(cnc_start_rates_errno(&s, STATE_IDLE) == -EBUSY);
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, a), STATE_IDLE, false, false) == 0);
  cnc_start_release(&s);
  CHECK(cnc_start_rates_errno(&s, STATE_IDLE) == 0);
  CHECK(cnc_start_rates_errno(&s, STATE_RUNNING) == -EBUSY);
  CHECK(cnc_start_claim(&s, STATE_DISABLED, &b) == 0);
  CHECK(cnc_start_rates_errno(&s, STATE_DISABLED) == -EBUSY);
  cnc_start_release(&s);
  CHECK(cnc_start_claim(&s, STATE_RUNNING, &b) == -EPERM);
  CHECK(cnc_start_claim(&s, STATE_FAULT, &b) == -EPERM);
  CHECK(cnc_start_claim(&s, STATE_UNDERRUN, &b) == -EPERM);
  CHECK(!s.claimed);
}

/* A stop request in idle between a start's claim and its commit refuses
 * the commit; one before the claim does not. The generation is compared,
 * not ordered, so its wrap changes nothing. */
static void test_a_stop_refuses_the_start_in_flight(void)
{
  struct cnc_start s = { ~0u - 1u, false };
  unsigned int gen = 0;

  cnc_start_stop(&s);
  CHECK(cnc_start_claim(&s, STATE_IDLE, &gen) == 0);
  CHECK(!cnc_start_stopped(&s, gen));
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, gen), STATE_IDLE, false, false) == 0);
  cnc_start_stop(&s);
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, gen), STATE_IDLE, false, false) == -EPERM);
  cnc_start_release(&s);
}

/* A stepper fault refuses the commit when it is latched, when it is still
 * pending in its tasklet, and when it is only on its line; a line that is
 * ignored refuses nothing, and the others still count beside it. */
static void test_a_fault_pending_or_on_its_line_refuses_the_commit(void)
{
  CHECK(!cnc_start_faulted(0, 0, 0, 0));
  CHECK(cnc_start_faulted(1u << 1, 0, 0, 0));
  CHECK(cnc_start_faulted(0, 1u << 2, 0, 0));
  CHECK(cnc_start_faulted(0, 0, 1u << 0, 0));
  CHECK(!cnc_start_faulted(0, 0, 1u << 0, 1u << 0));
  CHECK(cnc_start_faulted(0, 0, (1u << 0) | (1u << 1), 1u << 0));
}

/* Played as the module plays it, with each call site's kind: a clear whose
 * context load times out leaves the fifo reset and the engine on its old
 * head and tail; the next write's head sync and publish land, and the run
 * is refused until a clear lands. A publish that times out mid-feed halts
 * the running engine, and the block the feeder writes again is refused
 * the same way, so it never plays twice. */
static void test_failed_transfers_refuse_the_run_until_a_clear(void)
{
  struct cnc_engine_verdict v = { false, false };
  /* The clear's context load times out. */
  v = cnc_engine_after(v.unknown, -ETIMEDOUT, cnc_clear_xfer(CNC_BUFFER_CLEAR_DATA), STATE_IDLE);
  /* The next write's head sync and publish land. */
  v = cnc_engine_after(v.unknown, 0, CNC_XFER_KEEPS_RING, STATE_IDLE);
  v = cnc_engine_after(v.unknown, 0, CNC_XFER_CHANGES_RING, STATE_IDLE);
  CHECK(cnc_run_gate_errno(v.unknown, 0, false) == -EIO);
  /* A clear that lands; the write after it; the run goes. */
  v = cnc_engine_after(v.unknown, 0, cnc_clear_xfer(CNC_BUFFER_CLEAR_DATA), STATE_IDLE);
  v = cnc_engine_after(v.unknown, 0, CNC_XFER_CHANGES_RING, STATE_IDLE);
  CHECK(cnc_run_gate_errno(v.unknown, 0, false) == 0);
  CHECK(cnc_run_commit_errno(false, false, STATE_IDLE, v.unknown, false) == 0);
  /* A publish that times out mid-feed halts the run; the block written
   * again lands, and the run is refused. */
  v = cnc_engine_after(v.unknown, -ETIMEDOUT, CNC_XFER_CHANGES_RING, STATE_RUNNING);
  CHECK(v.halt);
  v = cnc_engine_after(v.unknown, 0, CNC_XFER_CHANGES_RING, STATE_IDLE);
  CHECK(cnc_run_gate_errno(v.unknown, 0, false) == -EIO);
  /* A clear of the step counters alone does not make it known. */
  v = cnc_engine_after(v.unknown, 0, cnc_clear_xfer(CNC_BUFFER_CLEAR_POSITION), STATE_IDLE);
  CHECK(cnc_run_gate_errno(v.unknown, 0, false) == -EIO);
}

int main(void)
{
  test_decel_tail();
  test_preload_mid_job();
  test_preload_nothing_played();
  test_preload_early_pause();
  test_streamed_ring_full();
  test_streamed_ring_half();
  test_gap_is_the_floor();
  test_long_soak_does_not_wrap();
  test_no_history();
  test_dead_stop_span();
  test_allowed_run_fits_the_history();
  test_run_gate_unreadable_is_not_empty();
  test_engine_state_unknown_until_a_clear();
  test_each_transfer_kind();
  test_unknown_halts_a_running_engine();
  test_run_commit();
  test_one_run_start_at_a_time();
  test_a_stop_refuses_the_start_in_flight();
  test_a_fault_pending_or_on_its_line_refuses_the_commit();
  test_reboot_stop();
  test_failed_transfers_refuse_the_run_until_a_clear();

  if (failures) {
    fprintf(stderr, "backtrack_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("backtrack_test: all checks passed\n");
  return EXIT_SUCCESS;
}
