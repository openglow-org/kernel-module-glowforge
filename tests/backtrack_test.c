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
 *     disabled, a fault kept as a fault;
 *   - what each command does in each state (the state table), and the
 *     stop, the halt, the disable and the enable as the driver's recorded
 *     steps (src/cnc_cmd.h) against a fake machine, every table cell and
 *     every refusal of an enable: the steps, their locks, the answer and
 *     the machine they leave (idle always with the rail and the drivers
 *     on); a disable in a fault changes nothing, and one whose two parts
 *     another writer lands between acts on the state it reads again;
 *   - the text each command attribute takes (src/attr_parse.h), by the
 *     name of its file: run and enable act on "1" alone, and any other text
 *     is refused with nothing started and the machine as it was; stop, halt
 *     and disable act on any text that begins with 1, and refuse an empty
 *     write;
 *   - the stepper faults: which edge the interrupt takes, what the tasklet
 *     takes, latches and logs as new, that a fault on any line stops the
 *     driver into the fault state, and the state the driver loads in over
 *     its fault lines;
 *   - the mark an oops leaves is the reboot stop's: a halt after it leaves
 *     a state no enable and no run start is taken from;
 *   - the driver data's life (src/cnc_life.h): freed at the later of the
 *     remove and the final close of a file open then, never before; once
 *     the remove has marked it gone, every file operation answers -ENODEV
 *     and an open takes no reference.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "attr_parse.h"
#include "cnc_backtrack.h"
#include "cnc_cmd.h"
#include "cnc_life.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
 * and a state other than idle refuse it with -EPERM, whether or not the
 * engine's state is unknown; an engine whose state became unknown in that
 * window refuses it with -EIO; idle commits. A disable that lands in the
 * start leaves disabled, which no run commits in: the 40 V rail comes on at
 * an enable only. */
static void test_run_commit(void)
{
  CHECK(cnc_run_commit_errno(false, false, STATE_IDLE, false, false) == 0);
  CHECK(cnc_run_commit_errno(false, false, STATE_DISABLED, false, false) == -EPERM);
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
  CHECK(cnc_enable_commit_errno(false, 0, false) == 0);
  CHECK(cnc_enable_commit_errno(true, 0, false) == -EPERM);
  CHECK(cnc_enable_commit_errno(false, 0, true) == -ESHUTDOWN);
  CHECK(cnc_enable_commit_errno(true, -EIO, true) == -ESHUTDOWN);
  /* A rail that did not come on refuses the enable's commit with its
   * error, after a shutdown and a fault: idle always has the rail on. */
  CHECK(cnc_enable_commit_errno(false, -EIO, false) == -EIO);
  CHECK(cnc_enable_commit_errno(true, -EIO, false) == -EPERM);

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
 * claim back, and the next start goes, from idle only: a start from
 * disabled would power the 40 V rail, which only an enable does. */
static void test_one_run_start_at_a_time(void)
{
  struct cnc_start s = { 0u, false, 0u };
  unsigned int a = 0, b = 0;

  CHECK(cnc_start_claim(&s, STATE_IDLE, &a) == 0);
  CHECK(cnc_start_claim(&s, STATE_IDLE, &b) == -EPERM);
  CHECK(cnc_start_rates_errno(&s, STATE_IDLE) == -EBUSY);
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, a), STATE_IDLE, false, false) == 0);
  cnc_start_release(&s);
  CHECK(cnc_start_rates_errno(&s, STATE_IDLE) == 0);
  CHECK(cnc_start_rates_errno(&s, STATE_RUNNING) == -EBUSY);
  CHECK(cnc_start_claim(&s, STATE_DISABLED, &b) == -EPERM);
  CHECK(!s.claimed);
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
  struct cnc_start s = { ~0u - 1u, false, 0u };
  unsigned int gen = 0;

  cnc_start_stop(&s);
  CHECK(cnc_start_claim(&s, STATE_IDLE, &gen) == 0);
  CHECK(!cnc_start_stopped(&s, gen));
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, gen), STATE_IDLE, false, false) == 0);
  cnc_start_stop(&s);
  CHECK(cnc_run_commit_errno(false, cnc_start_stopped(&s, gen), STATE_IDLE, false, false) == -EPERM);
  cnc_start_release(&s);
}

/* The count of stop requests (cnc/stop_requests): a stop request moves it
 * and the stop generation; a driver stop moves the generation alone. The
 * count wraps as an unsigned int does. */
static void test_the_stop_request_count(void)
{
  struct cnc_start s = { 0u, false, ~0u };

  cnc_start_stop(&s);
  CHECK(s.generation == 1u && cnc_start_requests(&s) == ~0u);
  cnc_start_stop_request(&s);
  CHECK(s.generation == 2u && cnc_start_requests(&s) == 0u);
  cnc_start_stop_request(&s);
  CHECK(s.generation == 3u && cnc_start_requests(&s) == 1u);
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

/* What each command does in each state: one table, every cell. */
static void test_state_table(void)
{
  static const struct {
    enum cnc_cmd cmd;
    enum cnc_state state;
    int ret;
    enum cnc_act act;
  } cells[] = {
    { CNC_CMD_STOP,    STATE_IDLE,     0,      CNC_ACT_NONE },
    { CNC_CMD_STOP,    STATE_RUNNING,  0,      CNC_ACT_DECEL },
    { CNC_CMD_STOP,    STATE_DISABLED, 0,      CNC_ACT_NONE },
    { CNC_CMD_STOP,    STATE_FAULT,    -EPERM, CNC_ACT_NONE },
    { CNC_CMD_STOP,    STATE_UNDERRUN, 0,      CNC_ACT_ACK },
    { CNC_CMD_HALT,    STATE_IDLE,     0,      CNC_ACT_NONE },
    { CNC_CMD_HALT,    STATE_RUNNING,  0,      CNC_ACT_STOP_IDLE },
    { CNC_CMD_HALT,    STATE_DISABLED, 0,      CNC_ACT_NONE },
    { CNC_CMD_HALT,    STATE_FAULT,    -EPERM, CNC_ACT_NONE },
    { CNC_CMD_HALT,    STATE_UNDERRUN, 0,      CNC_ACT_ACK },
    { CNC_CMD_DISABLE, STATE_IDLE,     0,      CNC_ACT_STOP_DISABLED },
    { CNC_CMD_DISABLE, STATE_RUNNING,  0,      CNC_ACT_STOP_DISABLED },
    { CNC_CMD_DISABLE, STATE_DISABLED, 0,      CNC_ACT_NONE },
    { CNC_CMD_DISABLE, STATE_FAULT,    0,      CNC_ACT_NONE },
    { CNC_CMD_DISABLE, STATE_UNDERRUN, 0,      CNC_ACT_STOP_DISABLED },
    { CNC_CMD_ENABLE,  STATE_IDLE,     0,      CNC_ACT_NONE },
    { CNC_CMD_ENABLE,  STATE_RUNNING,  -EPERM, CNC_ACT_NONE },
    { CNC_CMD_ENABLE,  STATE_DISABLED, 0,      CNC_ACT_POWER_ON },
    { CNC_CMD_ENABLE,  STATE_FAULT,    0,      CNC_ACT_RECOVER },
    { CNC_CMD_ENABLE,  STATE_UNDERRUN, -EPERM, CNC_ACT_NONE },
    { CNC_CMD_Z_STEP,  STATE_IDLE,     0,      CNC_ACT_GO },
    { CNC_CMD_Z_STEP,  STATE_RUNNING,  -EPERM, CNC_ACT_NONE },
    { CNC_CMD_Z_STEP,  STATE_DISABLED, 0,      CNC_ACT_GO },
    { CNC_CMD_Z_STEP,  STATE_FAULT,    -EPERM, CNC_ACT_NONE },
    { CNC_CMD_Z_STEP,  STATE_UNDERRUN, 0,      CNC_ACT_GO },
    { CNC_CMD_CLEAR,   STATE_IDLE,     0,      CNC_ACT_GO },
    { CNC_CMD_CLEAR,   STATE_RUNNING,  -EPERM, CNC_ACT_NONE },
    { CNC_CMD_CLEAR,   STATE_DISABLED, 0,      CNC_ACT_GO },
    { CNC_CMD_CLEAR,   STATE_FAULT,    0,      CNC_ACT_GO },
    { CNC_CMD_CLEAR,   STATE_UNDERRUN, 0,      CNC_ACT_GO },
  };
  unsigned int i;

  CHECK(sizeof(cells) / sizeof(cells[0]) == (unsigned)NUM_CNC_CMDS * 5u);
  for (i = 0; i < sizeof(cells) / sizeof(cells[0]); i++) {
    struct cnc_cmd_answer a = cnc_cmd_answer(cells[i].cmd, cells[i].state);
    if (a.ret != cells[i].ret || a.act != cells[i].act) {
      fprintf(stderr, "FAIL cell %u: command %d in state %d: %d/%d, want %d/%d\n", i,
              cells[i].cmd, cells[i].state, a.ret, a.act, cells[i].ret, cells[i].act);
      failures++;
    }
  }
  /* A state outside the driver's set is refused, whatever the command. */
  for (i = 0; i < NUM_CNC_CMDS; i++) {
    CHECK(cnc_cmd_answer((enum cnc_cmd)i, (enum cnc_state)99).ret == -EPERM);
  }
}

/* The fake machine the commands' steps (src/cnc_cmd.h) drive, and the
 * steps recorded: status_lock '(' and ')', pulsebuf_lock '[' and ']', the
 * stop request 'g', the deceleration 'D', the state to idle 'I', a stop
 * at once to idle 'S' or to disabled 'X', the shutdown pin set 'P', the
 * rail off 'R', the power-on 'O', the power-off 'F', the latched faults
 * cleared 'C'. The machine follows each step: the state; the 40 V rail;
 * the stepper drivers, on after a power-on and held off by the shutdown
 * pin set (a stop to disabled takes it, and a power-off); the latched,
 * live and ignored fault lines; the reboot stop's mark; the refusals
 * the log names for that mark. A step taken
 * under the wrong lock (a state read or a write outside status_lock, the
 * regulator under it, the rail outside pulsebuf_lock), a lock taken twice
 * and one given back untaken are each counted as a misuse. */
static struct {
  char seq[64];
  int n;
  enum cnc_state state;
  int rail, drivers, shut_down, rail_fails;
  uint32_t triggered, live, ignored;
  int locked, mutexed, misuse;
  int shut_notes;              /* refusals named for the shut-down mark */
  void (*at_mutex)(void);      /* another writer that lands as pulsebuf_lock is taken */
  void (*in_power_on)(void);   /* another writer that lands inside the power-on */
} fk;

static void fk_rec(char c)
{
  if (fk.n < (int)sizeof(fk.seq) - 1) {
    fk.seq[fk.n++] = c;
    fk.seq[fk.n] = '\0';
  }
}
static void fk_under_lock(void) { fk.misuse += !fk.locked; }
static void fk_may_sleep(void) { fk.misuse += fk.locked || !fk.mutexed; }

static void k_lock(void *c) { (void)c; fk.misuse += fk.locked; fk.locked = 1; fk_rec('('); }
static void k_unlock(void *c) { (void)c; fk.misuse += !fk.locked; fk.locked = 0; fk_rec(')'); }
static void k_mutex_lock(void *c)
{
  (void)c;
  fk.misuse += fk.mutexed || fk.locked;
  fk.mutexed = 1;
  fk_rec('[');
  if (fk.at_mutex) {
    void (*w)(void) = fk.at_mutex;
    fk.at_mutex = NULL;
    w();
  }
}
static void k_mutex_unlock(void *c) { (void)c; fk.misuse += !fk.mutexed; fk.mutexed = 0; fk_rec(']'); }
static void k_stop_request(void *c) { (void)c; fk_under_lock(); fk_rec('g'); }
static enum cnc_state k_state(void *c) { (void)c; fk_under_lock(); return fk.state; }
static void k_decel(void *c) { (void)c; fk_under_lock(); fk_rec('D'); }
static void k_to_idle(void *c) { (void)c; fk_under_lock(); fk.state = STATE_IDLE; fk_rec('I'); }
static void k_driver_stop(void *c, enum cnc_state next)
{
  (void)c;
  fk_under_lock();
  fk.state = next;
  if (cnc_stop_takes_shutdown_pins(next, fk.shut_down)) {
    fk.drivers = 0;
  }
  fk_rec(next == STATE_IDLE ? 'S' : next == STATE_DISABLED ? 'X' : '?');
}
static void k_shutdown_pins(void *c) { (void)c; fk_under_lock(); fk.drivers = 0; fk_rec('P'); }
static void k_rail_off(void *c) { (void)c; fk_may_sleep(); fk.rail = 0; fk_rec('R'); }
static int k_power_on(void *c)
{
  (void)c;
  fk_may_sleep();
  fk_rec('O');
  fk.drivers = 1;
  fk.rail = !fk.rail_fails;
  if (fk.in_power_on) {
    void (*w)(void) = fk.in_power_on;
    fk.in_power_on = NULL;
    w();
  }
  return fk.rail ? 0 : -EIO;
}
static void k_power_off(void *c) { (void)c; fk_may_sleep(); fk.rail = 0; fk.drivers = 0; fk_rec('F'); }
static uint32_t k_live(void *c) { (void)c; fk_under_lock(); return fk.live; }
static uint32_t k_fatal(void *c) { (void)c; fk_under_lock(); return fk.triggered; }
static uint32_t k_ignored(void *c) { (void)c; fk_under_lock(); return fk.ignored; }
static int k_reboot_stopped(void *c) { (void)c; fk_under_lock(); return fk.shut_down; }
static void k_clear(void *c) { (void)c; fk_under_lock(); fk.triggered = 0; fk_rec('C'); }
static void k_note(void *c, enum cnc_note what, int err)
{
  (void)c;
  (void)err;
  fk.misuse += fk.locked;
  fk.shut_notes += (what == CNC_NOTE_SHUT_DOWN);
}
static const struct cnc_cmd_ops k_ops = {
  .lock = k_lock, .unlock = k_unlock, .mutex_lock = k_mutex_lock, .mutex_unlock = k_mutex_unlock,
  .stop_request = k_stop_request, .state = k_state, .decel = k_decel, .to_idle = k_to_idle,
  .driver_stop = k_driver_stop, .shutdown_pins = k_shutdown_pins, .rail_off = k_rail_off,
  .power_on = k_power_on, .power_off = k_power_off, .live_faults = k_live,
  .triggered_fatal = k_fatal, .ignored = k_ignored, .reboot_stopped = k_reboot_stopped,
  .clear_faults = k_clear, .note = k_note,
};

/* The machine as each state leaves it: disabled with the rail and the
 * drivers off, a fault with them on and its fatal fault latched (its line
 * cleared), every other state with them on. */
static void fk_reset(enum cnc_state s)
{
  memset(&fk, 0, sizeof(fk));
  fk.state = s;
  fk.rail = fk.drivers = (s != STATE_DISABLED);
  fk.triggered = (s == STATE_FAULT) ? 1u : 0u;
}

/* Whether the machine is one the states allow: idle, running and an
 * underrun with the rail and the drivers on (a run plays on them). */
static int fk_whole(void)
{
  if (fk.state == STATE_IDLE || fk.state == STATE_RUNNING || fk.state == STATE_UNDERRUN) {
    return fk.rail && fk.drivers;
  }
  return 1;
}

static int (*const k_cmds[])(const struct cnc_cmd_ops *, void *) = {
  [CNC_CMD_STOP] = cnc_cmd_stop, [CNC_CMD_HALT] = cnc_cmd_halt,
  [CNC_CMD_DISABLE] = cnc_cmd_disable, [CNC_CMD_ENABLE] = cnc_cmd_enable,
};

/* One command from @s with the machine fk_reset leaves (then @setup's
 * changes): its answer @ret, its steps @seq, its end state @end, nothing
 * misused, no lock left held and a machine the states allow. */
static void fk_check(const char *what, enum cnc_cmd cmd, enum cnc_state s, void (*setup)(void),
                     int ret, const char *seq, enum cnc_state end)
{
  int got;

  fk_reset(s);
  if (setup) {
    setup();
  }
  got = k_cmds[cmd](&k_ops, NULL);
  if (got != ret || strcmp(fk.seq, seq) != 0 || fk.state != end || fk.misuse ||
      fk.locked || fk.mutexed || !fk_whole()) {
    fprintf(stderr, "FAIL %s: command %d in state %d: %d \"%s\" -> state %d (misuse %d, rail %d, "
            "drivers %d), want %d \"%s\" -> state %d\n", what, cmd, s, got, fk.seq, fk.state,
            fk.misuse, fk.rail, fk.drivers, ret, seq, end);
    failures++;
  }
}

/* Every cell of the state table for the four commands, as the driver's
 * steps: the stop request first under status_lock, then the act; a
 * disable's stop to disabled at once, then under pulsebuf_lock its act on
 * the state read again and the rail off; a disable in a fault ends at its
 * stop request, the rail, the drivers and the latched fault as they were;
 * an enable's read of the shut-down mark under status_lock first, then
 * pulsebuf_lock throughout, a recovery's latched faults cleared under
 * status_lock, the power-on outside it, and idle committed with the rail
 * and the drivers on. */
static void test_command_steps(void)
{
  static const struct {
    enum cnc_cmd cmd;
    enum cnc_state state;
    int ret;
    const char *seq;
    enum cnc_state end;
  } cells[] = {
    { CNC_CMD_STOP,    STATE_IDLE,     0,      "(g)",       STATE_IDLE },
    { CNC_CMD_STOP,    STATE_RUNNING,  0,      "(gD)",      STATE_RUNNING },
    { CNC_CMD_STOP,    STATE_DISABLED, 0,      "(g)",       STATE_DISABLED },
    { CNC_CMD_STOP,    STATE_FAULT,    -EPERM, "(g)",       STATE_FAULT },
    { CNC_CMD_STOP,    STATE_UNDERRUN, 0,      "(gI)",      STATE_IDLE },
    { CNC_CMD_HALT,    STATE_IDLE,     0,      "(g)",       STATE_IDLE },
    { CNC_CMD_HALT,    STATE_RUNNING,  0,      "(gS)",      STATE_IDLE },
    { CNC_CMD_HALT,    STATE_DISABLED, 0,      "(g)",       STATE_DISABLED },
    { CNC_CMD_HALT,    STATE_FAULT,    -EPERM, "(g)",       STATE_FAULT },
    { CNC_CMD_HALT,    STATE_UNDERRUN, 0,      "(gI)",      STATE_IDLE },
    { CNC_CMD_DISABLE, STATE_IDLE,     0,      "(gX)[()R]", STATE_DISABLED },
    { CNC_CMD_DISABLE, STATE_RUNNING,  0,      "(gX)[()R]", STATE_DISABLED },
    { CNC_CMD_DISABLE, STATE_DISABLED, 0,      "(g)",       STATE_DISABLED },
    { CNC_CMD_DISABLE, STATE_FAULT,    0,      "(g)",       STATE_FAULT },
    { CNC_CMD_DISABLE, STATE_UNDERRUN, 0,      "(gX)[()R]", STATE_DISABLED },
    { CNC_CMD_ENABLE,  STATE_IDLE,     0,      "()[()]",      STATE_IDLE },
    { CNC_CMD_ENABLE,  STATE_RUNNING,  -EPERM, "()[()]",      STATE_RUNNING },
    { CNC_CMD_ENABLE,  STATE_DISABLED, 0,      "()[()O(I)]",  STATE_IDLE },
    { CNC_CMD_ENABLE,  STATE_FAULT,    0,      "()[(C)O(I)]", STATE_IDLE },
    { CNC_CMD_ENABLE,  STATE_UNDERRUN, -EPERM, "()[()]",      STATE_UNDERRUN },
  };
  unsigned int i;

  for (i = 0; i < sizeof(cells) / sizeof(cells[0]); i++) {
    fk_check("cell", cells[i].cmd, cells[i].state, NULL, cells[i].ret, cells[i].seq, cells[i].end);
    CHECK(fk.shut_notes == 0);
    /* A disable takes the rail and the drivers off, but never a fault's:
     * the fault keeps them and its latched fault; a fault's recovery
     * clears its latched fault. */
    if (cells[i].cmd == CNC_CMD_DISABLE && cells[i].state != STATE_FAULT) {
      CHECK(!fk.rail && !fk.drivers);
    }
    if (cells[i].cmd == CNC_CMD_DISABLE && cells[i].state == STATE_FAULT) {
      CHECK(fk.rail && fk.drivers && fk.triggered == 1u);
    }
    if (cells[i].cmd == CNC_CMD_ENABLE && cells[i].state == STATE_FAULT) {
      CHECK(fk.triggered == 0u);
    }
  }
}

static void fk_fatal_latched(void) { fk.triggered = 1u; }
static void fk_line_asserted(void) { fk.triggered = 2u; fk.live = 2u; }
static void fk_line_ignored(void) { fk.triggered = 2u; fk.live = 2u; fk.ignored = 2u; }
static void fk_rail_fails(void) { fk.rail_fails = 1; }
static void fk_shut_down(void) { fk.shut_down = 1; }
static void fk_mark_at_mutex(void) { fk.at_mutex = fk_shut_down; }
static void fk_fault_lands(void)
{
  /* The fault tasklet in the power-on: the fault latched, the stop to the
   * fault (the stop pin set leaves the drivers as they are). */
  fk.triggered = 1u;
  fk.state = STATE_FAULT;
}
static void fk_fault_in_power_on(void) { fk.in_power_on = fk_fault_lands; }
static void fk_reboot_lands(void)
{
  /* The reboot stop in the power-on: the mark, then the stop to disabled
   * with the shutdown pin set. */
  fk.shut_down = 1;
  fk.state = STATE_DISABLED;
  fk.drivers = 0;
}
static void fk_reboot_in_power_on(void) { fk.in_power_on = fk_reboot_lands; }

/* Every refusal of an enable: a fatal fault latched from disabled, a
 * fault's line still asserted and not ignored (one that is ignored
 * recovers), a rail that does not come on, a fault that lands in the
 * power-on (both powered off again), and the shut-down mark: set before
 * the enable, which then answers under status_lock alone and never takes
 * pulsebuf_lock (a task an oops killed may hold it for good); set between
 * that read and the mutex, refused at the read under the mutex; set inside
 * the power-on (the shutdown pin set back, the rail as the enable left
 * it). Each refusal for the mark is named once. Nothing commits idle but
 * a 0. */
static void test_enable_refusals(void)
{
  fk_check("fatal latched", CNC_CMD_ENABLE, STATE_DISABLED, fk_fatal_latched, -EPERM, "()[()]",
           STATE_DISABLED);
  CHECK(!fk.rail && !fk.drivers);
  fk_check("line asserted", CNC_CMD_ENABLE, STATE_FAULT, fk_line_asserted, -EPERM, "()[()]",
           STATE_FAULT);
  CHECK(fk.triggered == 2u);
  fk_check("line ignored", CNC_CMD_ENABLE, STATE_FAULT, fk_line_ignored, 0, "()[(C)O(I)]",
           STATE_IDLE);
  fk_check("rail off", CNC_CMD_ENABLE, STATE_DISABLED, fk_rail_fails, -EIO, "()[()O()F]",
           STATE_DISABLED);
  CHECK(!fk.rail && !fk.drivers);
  fk_check("fault in power-on", CNC_CMD_ENABLE, STATE_DISABLED, fk_fault_in_power_on, -EPERM,
           "()[()O()F]", STATE_FAULT);
  CHECK(!fk.rail && !fk.drivers && fk.shut_notes == 0);
  fk_check("shut down", CNC_CMD_ENABLE, STATE_DISABLED, fk_shut_down, -ESHUTDOWN, "()",
           STATE_DISABLED);
  CHECK(!fk.rail && !fk.drivers && fk.shut_notes == 1);
  fk_check("mark at the mutex", CNC_CMD_ENABLE, STATE_DISABLED, fk_mark_at_mutex, -ESHUTDOWN,
           "()[()]", STATE_DISABLED);
  CHECK(!fk.rail && !fk.drivers && fk.shut_notes == 1);
  fk_check("mark at the mutex, idle", CNC_CMD_ENABLE, STATE_IDLE, fk_mark_at_mutex, -ESHUTDOWN,
           "()[()]", STATE_IDLE);
  CHECK(fk.shut_notes == 1);
  fk_check("reboot in power-on", CNC_CMD_ENABLE, STATE_DISABLED, fk_reboot_in_power_on, -ESHUTDOWN,
           "()[()O(P)]", STATE_DISABLED);
  CHECK(fk.rail && !fk.drivers && fk.shut_notes == 1);
}

/* A disable from idle with another writer between its two parts, where
 * the lock order lets one land (the first part gives status_lock back
 * before the second takes pulsebuf_lock): an enable that runs whole there
 * (disabled to idle, the rail on) is disabled in turn by the second part,
 * the rail off; a fault the tasklet takes there (after the first part's
 * shutdown pin set) is left as a fault, its rail on and its drivers held,
 * as a disable in a fault leaves it. */
static void test_disable_parts_apart(void)
{
  bool more = false;

  fk_reset(STATE_IDLE);
  CHECK(cnc_disable_stop(&k_ops, NULL, &more) == 0 && more);
  CHECK(cnc_cmd_enable(&k_ops, NULL) == 0 && fk.state == STATE_IDLE && fk.rail);
  cnc_disable_rail(&k_ops, NULL);
  CHECK(strcmp(fk.seq, "(gX)()[()O(I)][(X)R]") == 0);
  CHECK(fk.state == STATE_DISABLED && !fk.rail && !fk.drivers && !fk.misuse);

  more = false;
  fk_reset(STATE_IDLE);
  CHECK(cnc_disable_stop(&k_ops, NULL, &more) == 0 && more);
  fk_fault_lands();
  cnc_disable_rail(&k_ops, NULL);
  CHECK(strcmp(fk.seq, "(gX)[()]") == 0);
  CHECK(fk.state == STATE_FAULT && fk.rail && !fk.drivers && fk.triggered == 1u && !fk.misuse);
}

static int fk_runs;
static int w_run(void *c) { (void)c; fk_runs++; return 0; }
static int w_stop(void *c) { return cnc_cmd_stop(&k_ops, c); }
static int w_halt(void *c) { return cnc_cmd_halt(&k_ops, c); }
static int w_disable(void *c) { return cnc_cmd_disable(&k_ops, c); }
static int w_enable(void *c) { return cnc_cmd_enable(&k_ops, c); }

/* The text each command attribute takes (attr_command), by the name of its
 * file. The one named run acts on "1" alone, one trailing newline at most:
 * any other text is refused with the latch write's error and no run is
 * asked for. The one named enable likewise: a refused text takes no step,
 * and the state, the rail and the drivers stay as they were. A name the
 * rule does not know is read as strictly. The ones named stop, halt and
 * disable act on any text that begins with 1, whatever follows it; a text
 * that does not (a 0, any other character, an empty write) is refused with
 * no step taken. */
static void test_command_text(void)
{
  static const char *const stops[] = { "stop", "halt", "disable" };
  int (*const w_stops[])(void *) = { w_stop, w_halt, w_disable };
  unsigned int i;
  int lock;

  fk_runs = 0;
  CHECK(attr_command("run", "1abc", 4, w_run, NULL) == attr_parse_latch("1abc", 4, &lock));
  CHECK(attr_command("run", "10", 2, w_run, NULL) == -EINVAL);
  CHECK(attr_command("run", "1\n\n", 3, w_run, NULL) == -EINVAL);
  CHECK(attr_command("run", "0", 1, w_run, NULL) == -EINVAL);
  CHECK(attr_command("run", "", 0, w_run, NULL) == -EINVAL && fk_runs == 0);
  CHECK(attr_command("resume", "1abc", 4, w_run, NULL) == -EINVAL && fk_runs == 0);
  CHECK(attr_command("run", "1", 1, w_run, NULL) == 0 && fk_runs == 1);
  CHECK(attr_command("run", "1\n", 2, w_run, NULL) == 0 && fk_runs == 2);

  fk_reset(STATE_DISABLED);
  CHECK(attr_command("enable", "1abc", 4, w_enable, NULL) == -EINVAL);
  CHECK(attr_command("enable", "0", 1, w_enable, NULL) == -EINVAL);
  CHECK(fk.n == 0 && fk.state == STATE_DISABLED && !fk.rail && !fk.drivers);
  CHECK(attr_command("enable", "1\n", 2, w_enable, NULL) == 0);
  CHECK(fk.state == STATE_IDLE && fk.rail && fk.drivers);

  fk_reset(STATE_RUNNING);
  CHECK(attr_command("stop", "1abc", 4, w_stop, NULL) == 0 && strcmp(fk.seq, "(gD)") == 0);
  fk_reset(STATE_RUNNING);
  CHECK(attr_command("halt", "10", 2, w_halt, NULL) == 0 && fk.state == STATE_IDLE);
  fk_reset(STATE_RUNNING);
  CHECK(attr_command("disable", "1\n\n", 3, w_disable, NULL) == 0);
  CHECK(fk.state == STATE_DISABLED && !fk.rail && !fk.drivers);
  fk_reset(STATE_RUNNING);
  CHECK(attr_command("stop", "0", 1, w_stop, NULL) == -EINVAL && fk.n == 0);
  CHECK(attr_command("halt", "x", 1, w_halt, NULL) == -EINVAL && fk.n == 0);
  for (i = 0; i < sizeof(stops) / sizeof(stops[0]); i++) {
    fk_reset(STATE_RUNNING);
    CHECK(attr_command(stops[i], "", 0, w_stops[i], NULL) == -EINVAL && fk.n == 0);
  }
}

/* An enable powers on from disabled only with no fatal fault latched, and
 * recovers a fault only once no unignored line reads asserted. */
static void test_enable_gate(void)
{
  CHECK(cnc_enable_gate(CNC_ACT_POWER_ON, 0u, 0u) == 0);
  CHECK(cnc_enable_gate(CNC_ACT_POWER_ON, 1u, 0u) == -EPERM);
  CHECK(cnc_enable_gate(CNC_ACT_POWER_ON, 0u, 4u) == 0);
  CHECK(cnc_enable_gate(CNC_ACT_RECOVER, 7u, 0u) == 0);
  CHECK(cnc_enable_gate(CNC_ACT_RECOVER, 0u, 2u) == -EPERM);
  CHECK(cnc_enable_gate(CNC_ACT_NONE, 7u, 7u) == 0);
}

/* A disable's rail goes off only while the driver reads disabled once the
 * disable has acted: never in a fault, under idle, a run or an underrun. */
static void test_disable_rail_off(void)
{
  CHECK(cnc_disable_rail_off(STATE_DISABLED));
  CHECK(!cnc_disable_rail_off(STATE_FAULT));
  CHECK(!cnc_disable_rail_off(STATE_IDLE));
  CHECK(!cnc_disable_rail_off(STATE_RUNNING));
  CHECK(!cnc_disable_rail_off(STATE_UNDERRUN));
}

/* The motor settings refuse under a run and under a run's start; the motor
 * lock takes 0 to 15 with the Y motors together. */
static void test_motor_settings(void)
{
  struct cnc_start s = { 0u, false, 0u };
  unsigned int g = 0;

  CHECK(cnc_motor_setting_errno(&s, STATE_IDLE) == 0);
  CHECK(cnc_motor_setting_errno(&s, STATE_DISABLED) == 0);
  CHECK(cnc_motor_setting_errno(&s, STATE_RUNNING) == -EBUSY);
  CHECK(cnc_start_claim(&s, STATE_IDLE, &g) == 0);
  CHECK(cnc_motor_setting_errno(&s, STATE_IDLE) == -EBUSY);
  cnc_start_release(&s);
  CHECK(cnc_motor_lock_errno(0) == 0);
  CHECK(cnc_motor_lock_errno(MOTOR_LOCK_Y1 | MOTOR_LOCK_Y2) == 0);
  CHECK(cnc_motor_lock_errno(15) == 0);
  CHECK(cnc_motor_lock_errno(MOTOR_LOCK_Y1) == -EINVAL);
  CHECK(cnc_motor_lock_errno(16) == -EINVAL);
  CHECK(cnc_motor_lock_errno(0x10000000ul | 15u) == -EINVAL);
}

/* A fresh open resets the last holder's run settings unless a run is in
 * flight or starting. */
static void test_open_resets(void)
{
  CHECK(cnc_open_resets_run_settings(STATE_IDLE, false));
  CHECK(cnc_open_resets_run_settings(STATE_DISABLED, false));
  CHECK(cnc_open_resets_run_settings(STATE_UNDERRUN, false));
  CHECK(cnc_open_resets_run_settings(STATE_FAULT, false));
  CHECK(!cnc_open_resets_run_settings(STATE_RUNNING, false));
  CHECK(!cnc_open_resets_run_settings(STATE_IDLE, true));
}

/* A write while running backward is refused; any other is taken. The
 * writer's gap stays free behind the play head, a write too large for the
 * 32-bit sum included. */
static void test_write_admission(void)
{
  CHECK(cnc_write_admit_errno(STATE_RUNNING, true) == -EBUSY);
  CHECK(cnc_write_admit_errno(STATE_RUNNING, false) == 0);
  CHECK(cnc_write_admit_errno(STATE_IDLE, true) == 0);
  CHECK(cnc_write_room_errno(GAP + 100u, 100u, GAP) == 0);
  CHECK(cnc_write_room_errno(GAP + 99u, 100u, GAP) == -ENOMEM);
  CHECK(cnc_write_room_errno(RING, 0xffffffffull, GAP) == -ENOMEM);
  /* The tail is published to the engine only while a run plays. */
  CHECK(cnc_write_publishes_tail(STATE_RUNNING));
  CHECK(!cnc_write_publishes_tail(STATE_IDLE));
  CHECK(!cnc_write_publishes_tail(STATE_UNDERRUN));
  CHECK(!cnc_write_publishes_tail(STATE_DISABLED));
  CHECK(!cnc_write_publishes_tail(STATE_FAULT));
}

/* The driver data is freed at the later of the remove and the final close
 * of a file open then; once the remove has marked it gone, every file
 * operation answers -ENODEV and an open takes no reference. */
static void test_driver_data_life(void)
{
  struct cnc_life l;

  /* No file open: the remove's own reference is the last. */
  cnc_life_init(&l);
  CHECK(cnc_life_errno(&l) == 0);
  cnc_life_mark_gone(&l);
  CHECK(cnc_life_put(&l));

  /* A file closed before the remove: its close frees nothing. */
  cnc_life_init(&l);
  CHECK(cnc_life_open(&l) == 0);
  CHECK(!cnc_life_put(&l));
  cnc_life_mark_gone(&l);
  CHECK(cnc_life_put(&l));

  /* A file open through the remove (the regulator's unbind): the remove
   * frees nothing, the file's operations answer -ENODEV, a second open
   * is refused with no reference taken, and the final close frees. */
  cnc_life_init(&l);
  CHECK(cnc_life_open(&l) == 0);
  cnc_life_mark_gone(&l);
  CHECK(!cnc_life_put(&l));
  CHECK(cnc_life_errno(&l) == -ENODEV);
  CHECK(cnc_life_open(&l) == -ENODEV);
  CHECK(cnc_life_put(&l));
}

/* The resume's value: signed or the unsigned form of a negative, the
 * magnitude under 2^28. */
static void test_resume_value(void)
{
  int32_t v = 7;

  CHECK(cnc_resume_value(0, &v) == 0 && v == 0);
  CHECK(cnc_resume_value(-1000, &v) == 0 && v == -1000);
  CHECK(cnc_resume_value(4294967295LL, &v) == 0 && v == -1);
  CHECK(cnc_resume_value((1LL << 28) - 1, &v) == 0 && v == (1 << 28) - 1);
  v = 7;
  CHECK(cnc_resume_value(1LL << 28, &v) == -EINVAL && v == 7);
  CHECK(cnc_resume_value(268435457LL, &v) == -EINVAL);
  CHECK(cnc_resume_value(-(1LL << 28), &v) == -EINVAL);
  CHECK(cnc_resume_value(4294967296LL, &v) == -EINVAL);
  CHECK(cnc_resume_value(-2147483649LL, &v) == -EINVAL);
}

/* A fatal fault the tasklet takes stops the driver into the fault state,
 * once, from every other state: a fault latched while disabled is a fault
 * an enable recovers, never a disabled driver whose enable refuses. */
static void test_fault_halts(void)
{
  CHECK(cnc_fault_halts(1u, 7u, STATE_RUNNING));
  CHECK(cnc_fault_halts(4u, 7u, STATE_IDLE));
  CHECK(cnc_fault_halts(1u, 7u, STATE_DISABLED));
  CHECK(cnc_fault_halts(1u, 7u, STATE_UNDERRUN));
  CHECK(!cnc_fault_halts(0u, 7u, STATE_RUNNING));
  CHECK(!cnc_fault_halts(8u, 7u, STATE_RUNNING));
  CHECK(!cnc_fault_halts(1u, 7u, STATE_FAULT));
}

/* The pending fault flags the tasklet's taking reads, as the interrupt
 * leaves them, and the lines it asked about. */
static unsigned long fk_pending;
static int fk_takes;
static bool k_take(void *c, unsigned int bit)
{
  bool was = ((fk_pending >> bit) & 1ul) != 0ul;

  (void)c;
  fk_takes++;
  fk_pending &= ~(1ul << bit);
  return was;
}

/* The stepper faults, from the edge to the stop. The interrupt's cookie
 * carries the driver data's address and the fault line, each read back as
 * given. The interrupt takes an edge only on a line that reads asserted
 * (low) and is not ignored, whatever other line is ignored. The
 * tasklet takes every pending fault in one pass over every line, clearing
 * each flag: each is latched beside the faults latched before and counted
 * as taken, and only one not latched before is new. With nothing pending
 * nothing is taken and nothing stops. A fault on any one line, taken under
 * a run, stops the driver into the fault state. */
static void test_fault_taking(void)
{
  const uint32_t x = 1u << FAULT_X, y2 = 1u << FAULT_Y2;
  struct cnc_fault_taken t;
  unsigned int line;

  CHECK(cnc_fault_edge_pends(0, 0u, FAULT_Y1));
  CHECK(!cnc_fault_edge_pends(1, 0u, FAULT_Y1));
  CHECK(!cnc_fault_edge_pends(0, 1u << FAULT_Y1, FAULT_Y1));
  CHECK(cnc_fault_edge_pends(0, x, FAULT_Y1));
  CHECK(cnc_fault_edge_pends(0, y2, FAULT_Y1));
  for (line = 0; line < NUM_FAULT_CONDITIONS; line++) {
    const uintptr_t self = (uintptr_t)0x80a5f3fcul;
    CHECK(cnc_fault_dev_line(cnc_fault_dev_id(self, line)) == line);
    CHECK(cnc_fault_dev_self(cnc_fault_dev_id(self, line)) == self);
  }

  fk_pending = x | y2;
  fk_takes = 0;
  t = cnc_fault_take(NUM_FAULT_CONDITIONS, k_take, NULL, y2);
  CHECK(t.taken == (x | y2) && t.fresh == x && t.triggered == (x | y2));
  CHECK(fk_pending == 0ul && fk_takes == NUM_FAULT_CONDITIONS);
  t = cnc_fault_take(NUM_FAULT_CONDITIONS, k_take, NULL, y2);
  CHECK(t.taken == 0u && t.fresh == 0u && t.triggered == y2);
  CHECK(!cnc_fault_halts(t.taken, CNC_FATAL_FAULTS, STATE_RUNNING));
  for (line = 0; line < NUM_FAULT_CONDITIONS; line++) {
    fk_pending = 1ul << line;
    t = cnc_fault_take(NUM_FAULT_CONDITIONS, k_take, NULL, 0u);
    CHECK(t.taken == (1u << line) && cnc_fault_halts(t.taken, CNC_FATAL_FAULTS, STATE_RUNNING));
  }
}

/* The driver loads disabled, whatever state its data held before the load's
 * read. A fault line asserted at the load is latched and the driver is in
 * the fault state; an ignored line seeds nothing. */
static void test_load_state(void)
{
  struct cnc_load l = cnc_load_faults(0u, 0u);

  CHECK(l.state == STATE_DISABLED && l.triggered == 0u);
  l = cnc_load_faults(1u << FAULT_Y1, 0u);
  CHECK(l.state == STATE_FAULT && l.triggered == (1u << FAULT_Y1));
  l = cnc_load_faults(1u << FAULT_Y1, 1u << FAULT_Y1);
  CHECK(l.state == STATE_DISABLED && l.triggered == 0u);
}

/* An oops the kernel goes on from, under a run: the shutdown pin set (the
 * drivers in reset), the state as it read, and the reboot stop's mark. A
 * halt then leaves idle, and an enable from that idle is refused with the
 * drivers still in reset (test_reboot_stop has the run start's refusal).
 * From the states an oops leaves, the run and that idle, the enable answers
 * under status_lock alone, named once: it never takes pulsebuf_lock, which
 * the task the oops killed may hold. */
static void test_marked_after_an_oops(void)
{
  fk_reset(STATE_RUNNING);
  fk.shut_down = 1;
  fk.drivers = 0;
  CHECK(cnc_cmd_enable(&k_ops, NULL) == -ESHUTDOWN && strcmp(fk.seq, "()") == 0 && fk.shut_notes == 1);
  CHECK(fk.state == STATE_RUNNING);
  CHECK(cnc_cmd_halt(&k_ops, NULL) == 0 && fk.state == STATE_IDLE);
  fk.n = 0;
  fk.seq[0] = '\0';
  CHECK(cnc_cmd_enable(&k_ops, NULL) == -ESHUTDOWN && fk.state == STATE_IDLE && !fk.drivers);
  CHECK(strcmp(fk.seq, "()") == 0 && fk.shut_notes == 2 && !fk.misuse);
}

int main(void)
{
  test_state_table();
  test_command_steps();
  test_enable_refusals();
  test_disable_parts_apart();
  test_command_text();
  test_enable_gate();
  test_disable_rail_off();
  test_motor_settings();
  test_open_resets();
  test_write_admission();
  test_driver_data_life();
  test_resume_value();
  test_fault_halts();
  test_fault_taking();
  test_load_state();
  test_marked_after_an_oops();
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
  test_the_stop_request_count();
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
