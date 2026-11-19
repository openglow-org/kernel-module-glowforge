// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * cnc_backtrack.h
 *
 * Bounds of a backward run over the pulse ring.
 *
 * A pause stops the program, walks back over ground the job already cut with
 * the laser off, and holds; the resume runs forward again and only re-enables
 * the beam once the head is back at feed and retracing cut material. Walking
 * backward is legal only over bytes that are all three of:
 *
 *   - genuinely part of this job (not ring memory from an earlier one),
 *   - already played, and
 *   - still physically in the ring.
 *
 * Both of the last two follow from the ring geometry. With an unplayed span
 * of ``u = in - out`` bytes:
 *
 *   played   = total bytes enqueued - u
 *   resident = ring size - u
 *
 * ``resident`` is the part of the ring that is not holding unplayed data: it
 * carries the most recently played bytes, oldest first in line to be reused,
 * and it is exactly the space the writer sees as free. The writer must leave
 * a gap of unwritten ring behind it (CNC_BUFFER_GAP_SIZE), so ``resident``
 * never falls below that gap. The retained gap IS the backtrack history,
 * which is what lets a live-fed job pause the same way a preloaded one does.
 *
 * A backward run reads the byte behind the play head and then moves the
 * head, so it plays, inverted, the bytes the forward run played, newest
 * first, and the resume replays them onto the same path. It stops dead at
 * the dead stop: the oldest byte that is all three of the above, which a
 * backward run still plays. Once a live feed has wrapped the ring, that
 * byte is one less than a whole ring behind the write index: the script
 * tests "empty" on masked indices, and a head a whole ring behind would
 * read as an empty ring that is also full, so every later run would end at
 * once and every write would be refused.
 *
 * The controlled deceleration runs on past the waypoint, so the distance a
 * run can be asked for is the span back to the dead stop less that tail:
 * the ticks the ramp plays, and two ramp intervals at the step frequency
 * for the waypoint's tasklet and the ramp updates coming late, at two
 * bytes a tick, because a backward run takes each power byte in the same
 * tick as the step byte after it, and the one byte the waypoint's own tick
 * can play after the waypoint. Asking for more would dead-stop the
 * engine at the oldest genuine byte instead of ramping it down, an
 * underrun under a live feed.
 *
 * The arithmetic is kept free of kernel dependencies so the host test can
 * pin it. The run-start gate's answer from what the ring reports, when a
 * failed channel-0 transfer leaves the engine's state unknown and halts it,
 * the run start's claim and its commit, the enable's commit, and the
 * reboot stop's rules live here for the same reason.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */
#ifndef KERNEL_SRC_CNC_BACKTRACK_H_
#define KERNEL_SRC_CNC_BACKTRACK_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#endif

#include "cnc_ramp.h"
#include "uapi/glowforge.h"

/** Flags for cnc_buffer_clear(). */
enum cnc_buffer_clear_flag {
  CNC_BUFFER_CLEAR_DATA = 1,
  CNC_BUFFER_CLEAR_POSITION = 2
};

/**
 * What a channel-0 transfer does to the ring's state, as cnc_engine_note
 * takes it from each call site:
 *
 * - CNC_XFER_KEEPS_RING: it leaves the ring alone (the head sync, the
 *   position and motor-lock reads and writes, the context print, the
 *   script check and reload, a clear of the step counters only).
 * - CNC_XFER_CHANGES_RING: it moves the ring's state (the tail publish, the
 *   run start's context writes).
 * - CNC_XFER_CLEARS_RING: a data clear, which writes the head and the tail
 *   the module then holds.
 */
enum cnc_xfer {
  CNC_XFER_KEEPS_RING,
  CNC_XFER_CHANGES_RING,
  CNC_XFER_CLEARS_RING
};

/**
 * Whether the engine's state is unknown after a channel-0 transfer, given
 * @unknown before it, the transfer's answer @err, whether it changes the
 * ring's state (@changes_ring: the tail publish, a data clear, the run
 * start's context writes) and whether it makes the ring's state known
 * again (@resyncs: a data clear, which writes the head and the tail the
 * module then holds).
 *
 * - A transfer that timed out (-ETIMEDOUT), or found channel 0 still busy
 *   with one that did (-EIO), leaves the state unknown, whatever it was
 *   for: a timed-out transfer is not stopped and may land late or never.
 * - A ring-changing transfer that fails in any other way leaves it unknown
 *   too: the module's view of the ring moved, and the engine's did not.
 * - Only a data clear that succeeds makes it known again.
 *
 * Nothing is rolled back: a timed-out transfer may still land, and a
 * rollback under a late landing overwrites bytes about to play.
 */
static inline bool cnc_engine_unknown_next(bool unknown, int err,
                                           bool changes_ring, bool resyncs)
{
  if (err == -ETIMEDOUT || err == -EIO) {
    return true;
  }
  if (err) {
    return unknown || changes_ring;
  }
  return resyncs ? false : unknown;
}

/** The kind of the context load a cnc_buffer_clear() with @flags makes. */
static inline enum cnc_xfer cnc_clear_xfer(unsigned int flags)
{
  return (flags & CNC_BUFFER_CLEAR_DATA) ? CNC_XFER_CLEARS_RING : CNC_XFER_KEEPS_RING;
}

/** cnc_engine_after's answer. */
struct cnc_engine_verdict {
  bool unknown;   /* the engine's state is unknown after the transfer */
  bool halt;      /* stop the engine now (a running engine whose state is unknown) */
};

/**
 * The engine after a channel-0 transfer of kind @kind that answered @err,
 * given @unknown before it and the driver's @state: the rule is
 * cnc_engine_unknown_next, and an engine that is running when its state
 * becomes unknown, or stays unknown, is halted at once. No other state is
 * touched: a disabled or faulted driver stays as it is.
 */
static inline struct cnc_engine_verdict cnc_engine_after(bool unknown, int err,
                                                         enum cnc_xfer kind,
                                                         enum cnc_state state)
{
  struct cnc_engine_verdict v;
  v.unknown = cnc_engine_unknown_next(unknown, err, kind != CNC_XFER_KEEPS_RING,
                                      kind == CNC_XFER_CLEARS_RING);
  v.halt = v.unknown && state == STATE_RUNNING;
  return v;
}

/**
 * The run-start gate's answer. @unknown is whether the engine's state is
 * unknown (cnc_engine_unknown_next), @sync_err the head sync's return (0
 * when the play position was read), @empty whether the ring then holds
 * nothing unplayed. An engine whose state is unknown never runs, and an
 * unreadable ring is never an empty one: a feeder takes -ENODATA at idle
 * for bytes it already played and then leaves what it shipped in the ring
 * for the next run, so both refuse the run as their own fault, -EIO.
 */
static inline int cnc_run_gate_errno(bool unknown, int sync_err, bool empty)
{
  if (unknown || sync_err) {
    return -EIO;
  }
  if (empty) {
    return -ENODATA;
  }
  return 0;
}

/**
 * The run start's claim and the stops that refuse it, kept under
 * status_lock. A run start takes the claim before anything about the run
 * changes and gives it back once it is over, committed or refused, its
 * own undo done. While one start holds the claim no other start begins,
 * and the step frequency and the ramp rate stay as that start read them.
 * Every stop request, in every state, moves the stop generation, and the
 * commit refuses a start whose generation moved since its claim, so a stop
 * answered while a run was starting is never followed by that run.
 */
struct cnc_start {
  unsigned int generation; /* moved by every stop request and driver stop */
  bool claimed;            /* a run start holds the claim */
};

/** A stop request (stop, halt, disable, the dead-man close) or a driver
 *  stop, in any state. */
static inline void cnc_start_stop(struct cnc_start *s)
{
  s->generation++;
}

/**
 * The claim, in the driver's @state: -EPERM while another start holds it,
 * or in any state but idle or disabled, and nothing changes; else the
 * claim is taken and *@gen holds the stop generation it was taken at.
 */
static inline int cnc_start_claim(struct cnc_start *s, enum cnc_state state,
                                  unsigned int *gen)
{
  if (s->claimed || (state != STATE_IDLE && state != STATE_DISABLED)) {
    return -EPERM;
  }
  s->claimed = true;
  *gen = s->generation;
  return 0;
}

/** Whether a stop landed since the claim taken at generation @gen. */
static inline bool cnc_start_stopped(const struct cnc_start *s, unsigned int gen)
{
  return s->generation != gen;
}

/** The claim given back. */
static inline void cnc_start_release(struct cnc_start *s)
{
  s->claimed = false;
}

/** A step frequency or ramp rate change in the driver's @state: -EBUSY
 *  while running or while a start holds the claim. */
static inline int cnc_start_rates_errno(const struct cnc_start *s, enum cnc_state state)
{
  return (state == STATE_RUNNING || s->claimed) ? -EBUSY : 0;
}

/**
 * Whether a stepper fault refuses the commit, each argument a bit per
 * fault line: one is latched (@triggered); one is pending in its tasklet
 * (@pending: the handler took an edge while bottom halves were off, as
 * they are under the commit's own lock, and the tasklet has not run); or a
 * fault line reads asserted now (@live) and is not ignored (@ignored).
 */
static inline bool cnc_start_faulted(uint32_t triggered, uint32_t pending,
                                     uint32_t live, uint32_t ignored)
{
  return (triggered | pending | (live & ~ignored)) != 0u;
}

/**
 * The run start's commit, taken under status_lock once the run's context
 * is written and the steppers are powered: @faulted, a fault refuses it
 * (cnc_start_faulted); @stopped, a stop landed since the claim
 * (cnc_start_stopped); @state, the driver's state; @unknown, whether the
 * engine's state is unknown (cnc_engine_after), which another caller's
 * failed transfer can make it in that window; @shut_down, the reboot stop
 * has run (cnc_shutdown_errno). -ESHUTDOWN once the reboot stop has run;
 * -EPERM for a fault, a stop that landed or a state that is neither idle
 * nor disabled; -EIO for an unknown engine; 0 to commit the run.
 */
static inline int cnc_run_commit_errno(bool faulted, bool stopped,
                                       enum cnc_state state, bool unknown,
                                       bool shut_down)
{
  if (shut_down) {
    return -ESHUTDOWN;
  }
  if (faulted) {
    return -EPERM;
  }
  if (stopped || (state != STATE_IDLE && state != STATE_DISABLED)) {
    return -EPERM;
  }
  if (unknown) {
    return -EIO;
  }
  return 0;
}

/**
 * The reboot stop (a halt, power-off or reboot, orderly or forced: the
 * reboot notifier, then the shutdown hook) marks the driver shut down, for
 * good: from then on an enable and a run start are refused with
 * -ESHUTDOWN (cnc_shutdown_errno at their start, and in their commits,
 * cnc_enable_commit_errno and cnc_run_commit_errno), and every stop takes
 * the shutdown pin set (cnc_stop_takes_shutdown_pins). The stop leaves the
 * state disabled, a fault kept as a fault so that it reads as one to the
 * end (cnc_reboot_stop_state).
 */
static inline int cnc_shutdown_errno(bool shut_down)
{
  return shut_down ? -ESHUTDOWN : 0;
}

/** The state the reboot stop leaves from @state. */
static inline enum cnc_state cnc_reboot_stop_state(enum cnc_state state)
{
  return state == STATE_FAULT ? STATE_FAULT : STATE_DISABLED;
}

/** Whether a stop to @next_state takes the shutdown pin set (FIRE Hi-Z,
 *  LASER_ON_HEAD and CHG_PUMP low, the laser latch reset asserted, the
 *  steppers in reset and asleep, their drivers disabled) rather than the
 *  stop set (FIRE Hi-Z, LASER_ON_HEAD and CHG_PUMP low, the step lines
 *  low): a disable's, and every stop once the driver is shut down. */
static inline bool cnc_stop_takes_shutdown_pins(enum cnc_state next_state, bool shut_down)
{
  return next_state == STATE_DISABLED || shut_down;
}

/**
 * The enable's commit, taken under status_lock once the steppers are
 * powered: @faulted, a fatal fault is triggered; @shut_down, the reboot
 * stop has run. -ESHUTDOWN once it has (the caller puts the shutdown pin
 * set back, which holds the drivers off, and leaves the 40 V rail as this
 * enable left it), -EPERM for a fault, 0 to commit.
 */
static inline int cnc_enable_commit_errno(bool faulted, bool shut_down)
{
  if (shut_down) {
    return -ESHUTDOWN;
  }
  return faulted ? -EPERM : 0;
}

/**
 * Ramp intervals at the step frequency the deceleration tail allows for
 * past the ramp itself: the waypoint's tasklet and each ramp update run in
 * softirq, and every interval that starts late plays more bytes.
 */
#define CNC_BACKTRACK_LATENCY_INTERVALS 2u

/**
 * Bytes a backward run plays in one tick, at most: a step byte and the
 * power byte before it. Running backward, the script applies no power
 * byte and takes each one in the same tick as the byte after it
 * (sdma.asm do_power), so a stream whose power bytes are spaced by step
 * bytes, as the feeder contract asks, plays at most two bytes a tick; a
 * run of k power bytes would play k + 1.
 */
#define CNC_BACKTRACK_BYTES_PER_TICK 2u

/**
 * Bytes a backward run plays past its waypoint at @step_freq (Hz) and
 * @ramp_rate (Hz/s): the ticks the controlled deceleration plays
 * (cnc_ramp_decel_bytes, one byte a tick) and
 * CNC_BACKTRACK_LATENCY_INTERVALS ramp intervals at @step_freq, each
 * counted whole, at CNC_BACKTRACK_BYTES_PER_TICK bytes a tick, and the
 * one byte the waypoint's own tick can play after it (a waypoint on a
 * power byte takes the step byte behind it in the same tick). A ramp rate
 * below one Hz per update never decelerates, so no history covers it (the
 * largest count).
 */
static inline uint32_t cnc_backtrack_decel_steps(uint32_t step_freq,
                                                 uint32_t ramp_rate)
{
  uint32_t ramp = cnc_ramp_decel_bytes(step_freq, ramp_rate / CNC_RAMP_UPDATES_PER_SEC);
  uint32_t latency = CNC_BACKTRACK_LATENCY_INTERVALS *
    ((step_freq + CNC_RAMP_UPDATES_PER_SEC - 1u) / CNC_RAMP_UPDATES_PER_SEC);
  uint32_t ticks = (ramp > ~(uint32_t)0u - latency) ? ~(uint32_t)0u : ramp + latency;
  return (ticks >= (~(uint32_t)0u - 1u) / CNC_BACKTRACK_BYTES_PER_TICK)
    ? ~(uint32_t)0u : ticks * CNC_BACKTRACK_BYTES_PER_TICK + 1u;
}

/**
 * Bytes from the write index back to the dead stop: the oldest byte a
 * backward run may play. Under the preload model that is the whole job;
 * once a live feed has wrapped the ring it is one byte less than the ring,
 * so the dead stop never masks to the write index.
 */
static inline uint32_t cnc_backtrack_span(uint32_t ring_size,
                                          uint64_t total_bytes)
{
  return (total_bytes < ring_size) ? (uint32_t)total_bytes : ring_size - 1u;
}

/**
 * The longest backward run that can be asked for: the bytes from the play
 * head back to the dead stop (cnc_backtrack_span), which are played,
 * genuine and still resident, less the deceleration tail.
 *
 * @ring_size:   size of the pulse ring in bytes
 * @unplayed:    bytes enqueued and not yet played (kfifo in - out)
 * @total_bytes: bytes enqueued since the last data clear
 * @decel_steps: tail from cnc_backtrack_decel_steps()
 */
static inline uint32_t cnc_backtrack_max_steps(uint32_t ring_size,
                                               uint32_t unplayed,
                                               uint64_t total_bytes,
                                               uint32_t decel_steps)
{
  uint32_t span = cnc_backtrack_span(ring_size, total_bytes);
  uint32_t genuine = (span > unplayed) ? span - unplayed : 0;
  return (genuine > decel_steps) ? genuine - decel_steps : 0;
}

#endif
