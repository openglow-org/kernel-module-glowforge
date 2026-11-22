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
 * the run start's claim and its commit, the enable's commit, the reboot
 * stop's rules, what each command does in each state, the motor lock's
 * values, what a fresh open resets and the backward write's refusal live
 * here for the same reason.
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
  unsigned int requests;   /* moved by every stop request alone (cnc/stop_requests) */
};

/** A driver stop (the end of a run or a backward run, a fault, the
 *  underrun), in any state: the stop generation moves. */
static inline void cnc_start_stop(struct cnc_start *s)
{
  s->generation++;
}

/** A stop request (stop, halt, disable, the dead-man close), in any state,
 *  taken or refused: the stop generation moves, and so does the count of
 *  stop requests, which a driver stop never moves. A writer that knows its
 *  own requests tells another writer's stop from them by the count, at
 *  idle and under a ramp too, where a stop changes nothing. */
static inline void cnc_start_stop_request(struct cnc_start *s)
{
  s->generation++;
  s->requests++;
}

/** The count of stop requests since the module loaded, wrapping. */
static inline unsigned int cnc_start_requests(const struct cnc_start *s)
{
  return s->requests;
}

/**
 * The claim, in the driver's @state: -EPERM while another start holds it,
 * or in any state but idle, and nothing changes; else the claim is taken
 * and *@gen holds the stop generation it was taken at. A run, a resume and
 * a backward run start from idle only: the 40 V rail comes on at an enable
 * and nowhere else, and a run from disabled would power it.
 */
static inline int cnc_start_claim(struct cnc_start *s, enum cnc_state state,
                                  unsigned int *gen)
{
  if (s->claimed || state != STATE_IDLE) {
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
 * -EPERM for a fault, a stop that landed or a state that is not idle;
 * -EIO for an unknown engine; 0 to commit the run.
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
  if (stopped || state != STATE_IDLE) {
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
 * end (cnc_reboot_stop_state). An oops the kernel goes on from sets the
 * same mark, after the shutdown pin set and with the state left as it
 * reads: whatever a later stop or halt leaves, idle included, no run
 * starts from it.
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
 * powered: @faulted, a fatal fault is triggered; @rail_err, the power-on's
 * answer (0 once the 40 V rail reads on, else the regulator's error);
 * @shut_down, the reboot stop has run. -ESHUTDOWN once it has (the caller
 * puts the shutdown pin set back, which holds the drivers off, and leaves
 * the 40 V rail as this enable left it), -EPERM for a fault, the rail's
 * error when the rail did not come on (the caller powers the steppers off
 * again: idle always has the rail on, since no run powers it), 0 to commit.
 */
static inline int cnc_enable_commit_errno(bool faulted, int rail_err, bool shut_down)
{
  if (shut_down) {
    return -ESHUTDOWN;
  }
  if (faulted) {
    return -EPERM;
  }
  return rail_err < 0 ? rail_err : 0;
}

/**
 * What a command does in each state. The commands: stop, halt, disable,
 * enable, a single Z step and a data clear. The answer is the command's
 * errno and its act; the stop, halt, disable and enable do the act as
 * cnc_cmd.h's sequences, the Z step and the clear under status_lock. Every
 * stop, halt and disable is a stop request whatever its answer
 * (cnc_start_stop).
 *
 * - stop: running decelerates (a controlled stop); an underrun is
 *   acknowledged to idle; idle and disabled are left as they are; a fault
 *   is refused.
 * - halt: running stops at once, to idle; an underrun is acknowledged to
 *   idle, as a stop acknowledges it; idle and disabled are left; a fault is
 *   refused.
 * - disable: idle, running and an underrun stop at once to disabled, with
 *   the shutdown pin set, and the rail goes off; disabled and a fault are
 *   left as they are: a fault keeps its rail, its drivers and its latched
 *   faults, so no disable cycles the rail over a fault or resets a driver
 *   that latched one (an enable recovers the fault once its lines read
 *   clear). The disable answers its second part, under pulsebuf_lock, from
 *   this table too, on the state it reads there.
 * - enable: disabled powers on; a fault recovers once its lines read clear
 *   (cnc_enable_gate); idle is left; running and an underrun are refused.
 * - a Z step: taken in idle, disabled and an underrun; refused running or
 *   in a fault.
 * - a data clear: refused running, taken in every other state.
 *
 * Any state outside the driver's set is refused, -EPERM.
 */
enum cnc_cmd {
  CNC_CMD_STOP,
  CNC_CMD_HALT,
  CNC_CMD_DISABLE,
  CNC_CMD_ENABLE,
  CNC_CMD_Z_STEP,
  CNC_CMD_CLEAR,
  NUM_CNC_CMDS
};

enum cnc_act {
  CNC_ACT_NONE,          /* nothing to do */
  CNC_ACT_DECEL,         /* start the controlled deceleration */
  CNC_ACT_ACK,           /* an underrun acknowledged: the state to idle */
  CNC_ACT_STOP_IDLE,     /* the driver stopped at once, to idle */
  CNC_ACT_STOP_DISABLED, /* the driver stopped at once, to disabled; the rail off */
  CNC_ACT_POWER_ON,      /* the steppers powered from disabled */
  CNC_ACT_RECOVER,       /* a fault recovered to idle once its lines read clear */
  CNC_ACT_GO             /* the command's own work: the Z step, the clear */
};

struct cnc_cmd_answer {
  int ret;
  enum cnc_act act;
};

static inline struct cnc_cmd_answer cnc_cmd_answer(enum cnc_cmd cmd, enum cnc_state state)
{
  struct cnc_cmd_answer a = { -EPERM, CNC_ACT_NONE };
  bool known = (state == STATE_IDLE || state == STATE_RUNNING || state == STATE_DISABLED ||
                state == STATE_FAULT || state == STATE_UNDERRUN);

  if (!known) {
    return a;
  }
  switch (cmd) {
    case CNC_CMD_STOP:
    case CNC_CMD_HALT:
      if (state == STATE_FAULT) {
        return a;
      }
      a.ret = 0;
      if (state == STATE_RUNNING) {
        a.act = (cmd == CNC_CMD_STOP) ? CNC_ACT_DECEL : CNC_ACT_STOP_IDLE;
      } else if (state == STATE_UNDERRUN) {
        a.act = CNC_ACT_ACK;
      }
      return a;
    case CNC_CMD_DISABLE:
      a.ret = 0;
      if (state != STATE_DISABLED && state != STATE_FAULT) {
        a.act = CNC_ACT_STOP_DISABLED;
      }
      return a;
    case CNC_CMD_ENABLE:
      if (state == STATE_RUNNING || state == STATE_UNDERRUN) {
        return a;
      }
      a.ret = 0;
      a.act = (state == STATE_DISABLED) ? CNC_ACT_POWER_ON
            : (state == STATE_FAULT) ? CNC_ACT_RECOVER : CNC_ACT_NONE;
      return a;
    case CNC_CMD_Z_STEP:
      if (state == STATE_RUNNING || state == STATE_FAULT) {
        return a;
      }
      a.ret = 0;
      a.act = CNC_ACT_GO;
      return a;
    case CNC_CMD_CLEAR:
      if (state == STATE_RUNNING) {
        return a;
      }
      a.ret = 0;
      a.act = CNC_ACT_GO;
      return a;
    default:
      return a;
  }
}

/**
 * Whether an enable's act may go ahead, each fault argument a bit per
 * fault line: from disabled, refused (-EPERM) while a fatal fault is
 * latched (@triggered_fatal); a fault's recovery refused (-EPERM) while a
 * line still reads asserted and is not ignored (@live_unignored), so a
 * driver that still faults is never cleared blind. 0 otherwise.
 */
static inline int cnc_enable_gate(enum cnc_act act, uint32_t triggered_fatal,
                                  uint32_t live_unignored)
{
  if (act == CNC_ACT_POWER_ON && triggered_fatal) {
    return -EPERM;
  }
  if (act == CNC_ACT_RECOVER && live_unignored) {
    return -EPERM;
  }
  return 0;
}

/**
 * A disable takes the 40 V rail off after its act, outside status_lock
 * (the regulator may sleep) and under pulsebuf_lock, the lock a run start
 * holds from its context writes through its commit and an enable holds
 * through its power-on and commit: whether the rail goes off, from the
 * state read under status_lock inside that lock once the disable has acted
 * on it (@state, cnc_disable_rail in cnc_cmd.h). It goes off while the
 * driver reads disabled, never under a run and never in a fault: a fault
 * that lands between the disable's two parts keeps the rail on, as a
 * disable in a fault does.
 */
static inline bool cnc_disable_rail_off(enum cnc_state state)
{
  return state == STATE_DISABLED;
}

/**
 * A change to a motor setting (the microstep mode, the decay mode, the
 * motor lock) in the driver's @state: -EBUSY while running or while a run
 * start holds the claim (@s): the distance a step covers, or which motors
 * step, never changes under a run or a run's start.
 */
static inline int cnc_motor_setting_errno(const struct cnc_start *s, enum cnc_state state)
{
  return (state == STATE_RUNNING || s->claimed) ? -EBUSY : 0;
}

/** The motor lock's bits a write may carry. */
#define CNC_MOTOR_LOCK_ALL (MOTOR_LOCK_X | MOTOR_LOCK_Y1 | MOTOR_LOCK_Y2 | MOTOR_LOCK_Z)

/**
 * A motor lock value: 0 to 15, one bit per motor (MOTOR_LOCK_*), with the
 * two Y motors locked together or not at all, since one Y motor stepping
 * without the other racks the gantry. -EINVAL otherwise.
 */
static inline int cnc_motor_lock_errno(unsigned long value)
{
  if (value & ~(unsigned long)CNC_MOTOR_LOCK_ALL) {
    return -EINVAL;
  }
  if (!(value & MOTOR_LOCK_Y1) != !(value & MOTOR_LOCK_Y2)) {
    return -EINVAL;
  }
  return 0;
}

/**
 * Whether a fresh open of the pulse device puts the streaming flag the
 * last holder left back to off, in the driver's @state with a run start
 * holding the claim or not (@claimed): yes unless a run is in flight,
 * which keeps the flag it started with to its end. The ignored stepper
 * faults are put back to none at every open (the caller), the direction
 * that sees a fault; the motor lock carries over.
 */
static inline bool cnc_open_resets_run_settings(enum cnc_state state, bool claimed)
{
  return state != STATE_RUNNING && !claimed;
}

/**
 * A write to the ring while running backward is refused (-EBUSY): the
 * tail's publish rewrites the register a backward run holds its dead stop
 * in, and the engine could then replay up to a whole ring of stale data
 * backward. Any other write is taken (0).
 */
static inline int cnc_write_admit_errno(enum cnc_state state, bool running_backward)
{
  return (state == STATE_RUNNING && running_backward) ? -EBUSY : 0;
}

/**
 * Whether a write that was taken publishes the ring's new tail to the
 * engine (a channel-0 transfer): only while a run plays. The state is read
 * under pulsebuf_lock, which a run start holds through its commit, and
 * every run start publishes the tail itself (or the dead stop, backward),
 * so a run never starts on a tail a write left unpublished.
 */
static inline bool cnc_write_publishes_tail(enum cnc_state state)
{
  return state == STATE_RUNNING;
}

/**
 * Whether a write of @count bytes leaves the writer's gap (@gap bytes of
 * played history the writer must not overwrite) free behind it, with
 * @avail bytes free in the ring: -ENOMEM if not, 0 to take it. The gap is
 * the history a pause backs into.
 */
static inline int cnc_write_room_errno(uint32_t avail, uint64_t count, uint32_t gap)
{
  return ((uint64_t)avail < count + gap) ? -ENOMEM : 0;
}

/**
 * The resume attribute's value, @raw as written: signed, or the unsigned
 * form of a negative (from -2^31 to 2^32 - 1). The waypoint counter is a
 * 28-bit field, so a magnitude of 2^28 or more would truncate (268435457
 * would end a resume's laser-off lead after one byte). -EINVAL for a value
 * outside the range or a magnitude that does not fit; else 0, *@value the
 * signed count (negative: a backward run of that many bytes; otherwise a
 * resume whose laser-off lead is that many bytes).
 */
static inline int cnc_resume_value(long long raw, int32_t *value)
{
  int32_t v;
  int64_t magnitude;

  if (raw < -2147483648LL || raw > 4294967295LL) {
    return -EINVAL;
  }
  v = (int32_t)(uint32_t)(raw & 0xffffffffLL);
  magnitude = (v < 0) ? -(int64_t)v : v;
  if (magnitude >= (1 << 28)) {
    return -EINVAL;
  }
  *value = v;
  return 0;
}

/**
 * The stepper faults that stop the driver at once into the fault state, a
 * bit per fault line (enum fault_condition): every one. (A non-fatal class
 * would take a controlled deceleration into idle instead; none is defined.)
 */
#define CNC_FATAL_FAULTS ((1u << FAULT_X) | (1u << FAULT_Y1) | (1u << FAULT_Y2))

/**
 * Whether the fault interrupt takes an edge on fault line @line (its bit):
 * the line reads asserted (@level 0: the lines are active low, and one that
 * reads high again was a glitch) and is not ignored (@ignored, a bit per
 * line).
 */
static inline bool cnc_fault_edge_pends(int level, uint32_t ignored, unsigned int line)
{
  return level == 0 && (ignored & (1u << line)) == 0u;
}

/**
 * A fault interrupt's cookie: the driver data's address (@self, aligned to
 * four bytes or more) with the fault line in its two low bits, so one
 * handler serves every line. cnc_fault_dev_line and cnc_fault_dev_self take
 * it apart again.
 */
static inline uintptr_t cnc_fault_dev_id(uintptr_t self, unsigned int line)
{
  return self | (uintptr_t)(line & 3u);
}

/** The fault line a cookie carries. */
static inline unsigned int cnc_fault_dev_line(uintptr_t dev_id)
{
  return (unsigned int)(dev_id & 3u);
}

/** The driver data's address a cookie carries. */
static inline uintptr_t cnc_fault_dev_self(uintptr_t dev_id)
{
  return dev_id & ~(uintptr_t)3u;
}

/** What the fault tasklet took: the faults taken, those of them not latched
 *  before (each is logged once), and the latched faults with them. */
struct cnc_fault_taken {
  uint32_t taken;
  uint32_t fresh;
  uint32_t triggered;
};

/**
 * The fault tasklet's taking, over the first @nbits fault lines: @take
 * (@ctx, bit) tests and clears a line's pending flag, atomically against
 * the interrupt that sets it. Every pending fault is latched beside those
 * latched already (@triggered) and counted as taken.
 */
static inline struct cnc_fault_taken cnc_fault_take(unsigned int nbits,
                                                    bool (*take)(void *ctx, unsigned int bit),
                                                    void *ctx, uint32_t triggered)
{
  struct cnc_fault_taken t = { 0u, 0u, triggered };
  unsigned int bit;

  for (bit = 0; bit < nbits; bit++) {
    if (take(ctx, bit)) {
      if (!(t.triggered & (1u << bit))) {
        t.fresh |= (1u << bit);
      }
      t.triggered |= (1u << bit);
      t.taken |= (1u << bit);
    }
  }
  return t;
}

/**
 * Whether the stepper faults the fault tasklet just took (@taken, a bit
 * per fault line) stop the driver into the fault state: one of them is
 * fatal (@fatal) and the driver is not in the fault state already.
 */
static inline bool cnc_fault_halts(uint32_t taken, uint32_t fatal, enum cnc_state state)
{
  return (taken & fatal) != 0u && state != STATE_FAULT;
}

/** The driver as its fault lines leave it at the load: the faults latched,
 *  and the state. */
struct cnc_load {
  uint32_t triggered;
  enum cnc_state state;
};

/**
 * The driver loads disabled. A fault line that reads asserted at the load
 * (@live, a bit per line) and is not ignored (@ignored) is latched, and the
 * driver is then in the fault state: an ignored line seeds no fault.
 */
static inline struct cnc_load cnc_load_faults(uint32_t live, uint32_t ignored)
{
  struct cnc_load l = { live & ~ignored, STATE_DISABLED };

  if (l.triggered) {
    l.state = STATE_FAULT;
  }
  return l;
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
