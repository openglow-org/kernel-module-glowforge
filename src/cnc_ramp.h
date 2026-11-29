// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * cnc_ramp.h
 *
 * The controlled acceleration and deceleration, and what a resume's lead
 * must cover.
 *
 * A ramp changes the step frequency once per update interval (10 ms) by a
 * fixed delta (the ramp rate over the updates per second). A deceleration
 * falls from the step frequency to the floor, CNC_RAMP_MIN_HZ, and the run
 * stops there. An acceleration rises from the floor and ends the moment it
 * reaches the step frequency.
 *
 * A resume accelerates, and its laser-off lead (the waypoint counter) ends
 * after a count of bytes, whatever the speed is then. A lead that ends
 * inside the acceleration puts the job's FIRE bytes on the path below the
 * commanded speed, at the floor first: at a 10 kHz tick that is eleven
 * times the dwell per byte the job asked for. So the lead has to cover at
 * least the bytes the acceleration plays below the step frequency, and the
 * module refuses a shorter one. A feeder that computes its own minimum uses
 * this same arithmetic.
 *
 * A backward run decelerates past its waypoint, so how far back it may be
 * asked to go is the history less what that deceleration plays
 * (cnc_backtrack.h), counted here in ticks the way the ramp timer plays
 * them.
 *
 * A ramp's age (cnc_ramp_age_ms) is how long ago the last acceleration or
 * deceleration ended, 0 while one is under way.
 *
 * The arithmetic is kept free of kernel dependencies so the host test can
 * pin it; the ramp timer applies the same step functions.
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
#ifndef KERNEL_SRC_CNC_RAMP_H_
#define KERNEL_SRC_CNC_RAMP_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#endif

/** The ramp's floor: a deceleration stops here, an acceleration starts here. */
#define CNC_RAMP_MIN_HZ          900u
/** Ramp updates per second (one every 10 ms). */
#define CNC_RAMP_UPDATES_PER_SEC 100u

/**
 * One deceleration update from @freq by @delta. Saturating: the answer
 * never falls below the floor, so an unsigned underflow can never program
 * the timer with a degenerate divisor and turn the tail into a burst at the
 * highest rate. The caller stops the run once @freq is at the floor.
 */
static inline uint32_t cnc_ramp_decel_next(uint32_t freq, uint32_t delta)
{
  if (freq > CNC_RAMP_MIN_HZ + delta) {
    return freq - delta;
  }
  return CNC_RAMP_MIN_HZ;
}

/**
 * One acceleration update from @freq by @delta toward @step_freq. Clamped:
 * the answer never passes @step_freq, and @done is set once it is there,
 * which ends the acceleration.
 */
static inline uint32_t cnc_ramp_accel_next(uint32_t freq, uint32_t delta,
                                           uint32_t step_freq, bool *done)
{
  uint32_t next = freq + delta;
  *done = (next >= step_freq);
  return *done ? step_freq : next;
}

/** Where a controlled stop's deceleration starts (cnc_decel_from). */
enum cnc_decel_from {
  CNC_DECEL_UNDER_WAY,  /* a deceleration already under way: nothing changes */
  CNC_DECEL_FROM_STEP,  /* at speed: it falls from the step frequency */
  CNC_DECEL_FROM_RAMP   /* during the acceleration: from the frequency it reached */
};

/**
 * A controlled stop's start, from the ramp's flags (@accelerating,
 * @decelerating): a deceleration already under way goes on as it is; a
 * stop during the acceleration starts the deceleration there, from the
 * frequency the acceleration reached, so the step frequency never jumps
 * up; a stop at speed starts it from the step frequency. The caller parks
 * FIRE as a deceleration starts.
 */
static inline enum cnc_decel_from cnc_decel_from(bool accelerating, bool decelerating)
{
  if (decelerating) {
    return CNC_DECEL_UNDER_WAY;
  }
  return accelerating ? CNC_DECEL_FROM_RAMP : CNC_DECEL_FROM_STEP;
}

/**
 * Bytes a resume's acceleration plays below @step_freq: one update
 * interval at each frequency from the floor up, each counted whole, until
 * the acceleration reaches @step_freq. A zero @delta never reaches it, so
 * no lead covers it (the largest count).
 *
 * The count is in played bytes at one byte per tick. A power byte in the
 * lead is played in the same tick as the step byte after it, so a lead
 * that holds power bytes covers fewer ticks than it holds bytes.
 */
static inline uint32_t cnc_ramp_accel_bytes(uint32_t step_freq, uint32_t delta)
{
  uint32_t freq = CNC_RAMP_MIN_HZ;
  uint32_t bytes = 0;
  bool done = (freq >= step_freq);

  if (delta == 0u) {
    return ~(uint32_t)0u;
  }
  while (!done) {
    bytes += (freq + CNC_RAMP_UPDATES_PER_SEC - 1u) / CNC_RAMP_UPDATES_PER_SEC;
    freq = cnc_ramp_accel_next(freq, delta, step_freq, &done);
  }
  return bytes;
}

/**
 * Bytes a controlled deceleration from @step_freq plays at a ramp @delta
 * per update, as the ramp timer plays them: the first update comes one
 * interval after the deceleration starts, so one interval at @step_freq;
 * then one at each frequency the saturating step gives, down to the floor
 * and the floor's own interval (the update after it stops the run). Each
 * interval is counted whole. A zero @delta never reaches the floor, so no
 * history covers it (the largest count).
 *
 * The count is in played bytes at one byte per tick, as for
 * cnc_ramp_accel_bytes; a backward run takes a power byte in the same tick
 * as the step byte after it, and cnc_backtrack_decel_steps counts that.
 */
static inline uint32_t cnc_ramp_decel_bytes(uint32_t step_freq, uint32_t delta)
{
  uint32_t freq = step_freq;
  uint32_t bytes = 0;

  if (delta == 0u) {
    return ~(uint32_t)0u;
  }
  for (;;) {
    bytes += (freq + CNC_RAMP_UPDATES_PER_SEC - 1u) / CNC_RAMP_UPDATES_PER_SEC;
    if (freq <= CNC_RAMP_MIN_HZ) {
      return bytes;
    }
    freq = cnc_ramp_decel_next(freq, delta);
  }
}

/**
 * Whether a resume may run with a laser-off lead of @lead bytes at
 * @step_freq and a ramp @delta per update. A lead of 0 never re-enables the
 * laser and is always allowed; any other lead must cover the acceleration
 * (cnc_ramp_accel_bytes). A shorter lead is refused with -ERANGE, before
 * anything about the run changes.
 */
static inline int cnc_resume_lead_errno(uint32_t lead, uint32_t step_freq,
                                        uint32_t delta)
{
  if (lead == 0u) {
    return 0;
  }
  return (lead < cnc_ramp_accel_bytes(step_freq, delta)) ? -ERANGE : 0;
}

/** The ramp's age when none has ended since the module loaded, and the
 *  most an age can read. */
#define CNC_RAMP_AGE_NONE        0xFFFFFFFFu

/**
 * How long ago the last controlled ramp ended, in ms (cnc/ramp_age_ms): 0
 * while an acceleration or a deceleration is under way (@in_progress),
 * CNC_RAMP_AGE_NONE when none has ended since the module loaded
 * (@ended_once false), otherwise @since_end_ms, the time since the last
 * one ended, held to 0 .. CNC_RAMP_AGE_NONE. Each ramp changes the step
 * frequency in steps; the head accelerometer's abort tier has tripped on
 * the bench reference, at its default threshold, during a pause's ramps.
 * A reader that judges the head accelerometer over an interval asks
 * whether a ramp touched it.
 */
static inline uint32_t cnc_ramp_age_ms(bool in_progress, bool ended_once,
                                       int64_t since_end_ms)
{
  if (in_progress) {
    return 0u;
  }
  if (!ended_once) {
    return CNC_RAMP_AGE_NONE;
  }
  if (since_end_ms <= 0) {
    return 0u;
  }
  return (since_end_ms >= (int64_t)CNC_RAMP_AGE_NONE) ? CNC_RAMP_AGE_NONE
                                                       : (uint32_t)since_end_ms;
}

#endif
