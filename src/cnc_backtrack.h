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
 * The controlled deceleration runs on past the waypoint, so the distance a
 * run can be asked for is the genuine span less that tail. Asking for more
 * would dead-stop the engine at the oldest genuine byte instead of ramping
 * it down.
 *
 * The arithmetic is kept free of kernel dependencies so the host test can
 * pin it. The run-start gate's answer from what the ring reports, when a
 * failed channel-0 transfer leaves the engine's state unknown and halts it,
 * and the run start's commit live here for the same reason.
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
 * The run start's commit, taken under status_lock once the run's context
 * is written and the steppers are powered: @faulted, a fault is
 * triggered; @stopped, a stop landed since the start began (the stop
 * generation moved); @state, the driver's state; @unknown, whether the
 * engine's state is unknown (cnc_engine_after), which another caller's
 * failed transfer can make it in that window. -EPERM for a fault, a stop
 * that landed or a state that is neither idle nor disabled; -EIO for an
 * unknown engine; 0 to commit the run.
 */
static inline int cnc_run_commit_errno(bool faulted, bool stopped,
                                       enum cnc_state state, bool unknown)
{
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
 * Steps consumed by a controlled deceleration from @step_freq (Hz) at
 * @ramp_rate (Hz/s): the v^2/2a tail the engine plays out after the
 * waypoint interrupt fires.
 *
 * Scaled through kHz so the product stays inside 32 bits - the driver side
 * of this runs on arm32, where a 64-bit divide is a libgcc call - and
 * rounded so the tail is overstated rather than understated.
 */
static inline uint32_t cnc_backtrack_decel_steps(uint32_t step_freq,
                                                 uint32_t ramp_rate)
{
  uint32_t f_khz = (step_freq + 999u) / 1000u;
  uint32_t r_khz = ramp_rate / 1000u;
  if (r_khz == 0u) { r_khz = 1u; }
  return (step_freq * f_khz) / (2u * r_khz);
}

/**
 * The longest backward run that can be asked for: genuine played bytes still
 * resident in the ring, less the deceleration tail.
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
  uint64_t played = (total_bytes > unplayed) ? total_bytes - unplayed : 0;
  uint32_t resident = ring_size - unplayed;
  uint32_t genuine = (played < resident) ? (uint32_t)played : resident;
  return (genuine > decel_steps) ? genuine - decel_steps : 0;
}

/**
 * Bytes behind the write index that are genuine job data, i.e. how far back
 * of ``in`` the engine may consume before it must come to a dead stop. Under
 * the preload model that is the whole job; under a live feed the ring has
 * wrapped and it is the ring itself.
 */
static inline uint32_t cnc_backtrack_span(uint32_t ring_size,
                                          uint64_t total_bytes)
{
  return (total_bytes < ring_size) ? (uint32_t)total_bytes : ring_size;
}

#endif
