/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc_cmd.h
 *
 * The stepper driver's stop, halt, disable and enable, as sequences of the
 * driver's steps (struct cnc_cmd_ops, in cnc.c), free of kernel
 * dependencies so they build and are tested on the host. cnc.c reaches
 * these commands only through them (tests/teardown_lint.pl holds the
 * commands and the ops whole). Each takes its answer from the state table
 * (cnc_cmd_answer, cnc_backtrack.h) and does its act:
 *
 * - stop: under status_lock, the stop request first (cnc_start_stop), then
 *   the act: a run decelerates; an underrun is acknowledged to idle.
 * - halt: the same, but a run stops at once, to idle.
 * - disable: under status_lock, the stop request first; a driver that is
 *   idle, running or in an underrun stops at once to disabled, with the
 *   shutdown pin set. Disabled and a fault are left as they are, and the
 *   disable ends there: a fault keeps its rail, its drivers and its
 *   latched faults. After a stop to disabled, under pulsebuf_lock, the
 *   lock an enable holds from its check through its power-on and commit
 *   and a run start holds through its commit, the state is read again
 *   under status_lock and the disable's act is done on what it reads: any
 *   state but disabled and a fault (an enable or a run that committed in
 *   between) stops at once to disabled. The 40 V rail then goes off,
 *   outside status_lock (the regulator may sleep), while the driver reads
 *   disabled (cnc_disable_rail_off); a fault that landed in between keeps
 *   it. A disable that lands in an enable's power-on finds the state the
 *   enable started from, disabled or a fault, and changes nothing.
 * - enable: refused once the driver is marked shut down (the reboot stop,
 *   or an oops the kernel goes on from), read under status_lock before
 *   pulsebuf_lock is taken: a task an oops killed inside this driver may
 *   hold that mutex for good, and an enable must answer, not wait on it.
 *   Then under pulsebuf_lock throughout. Under status_lock: the mark read
 *   again (cnc_shutdown_errno); else the answer and its
 *   gate (cnc_enable_gate: from disabled, no fatal fault latched; a
 *   fault's recovery, no unignored line asserted, the lines read in that
 *   hold), and a recovery clears the latched faults there. A power-on or a
 *   recovery then powers the steppers outside status_lock, and the commit
 *   (cnc_enable_commit_errno) decides under status_lock: once the reboot
 *   stop has run, the shutdown pin set again and the rail left as this
 *   enable left it; on 0, idle (from disabled or a fault); on a fault or a
 *   rail that did not come on, the steppers powered off again, outside
 *   status_lock. Idle always has the rail on. Every refusal for the mark
 *   is named in the log (CNC_NOTE_SHUT_DOWN).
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
#ifndef KERNEL_SRC_CNC_CMD_H_
#define KERNEL_SRC_CNC_CMD_H_

#include "cnc_backtrack.h"

/** What an enable's refusal names in the log. */
enum cnc_note {
  CNC_NOTE_FAULT_LATCHED,  /* from disabled: a fatal fault is latched */
  CNC_NOTE_LINE_ASSERTED,  /* a fault's recovery: a line still reads asserted */
  CNC_NOTE_POWER_ON,       /* the commit refused (a fault, or the rail's error) */
  CNC_NOTE_SHUT_DOWN       /* the driver is marked shut down: nothing until a restart */
};

/** The driver's steps; ctx is its own. */
struct cnc_cmd_ops {
  /** status_lock taken and released. */
  void (*lock)(void *ctx);
  void (*unlock)(void *ctx);
  /** pulsebuf_lock taken and released. Called as (o->mutex_lock)(ctx):
   * a lockdep kernel makes mutex_lock() a macro, and the parentheses keep
   * it from rewriting the call. */
  void (*mutex_lock)(void *ctx);
  void (*mutex_unlock)(void *ctx);
  /** Under status_lock: the stop request (cnc_start_stop). */
  void (*stop_request)(void *ctx);
  /** Under status_lock: the driver's state. */
  enum cnc_state (*state)(void *ctx);
  /** Under status_lock: the controlled deceleration started. */
  void (*decel)(void *ctx);
  /** Under status_lock: the state to idle, without a stop. */
  void (*to_idle)(void *ctx);
  /** Under status_lock: the driver stopped at once, to @next. */
  void (*driver_stop)(void *ctx, enum cnc_state next);
  /** Under status_lock: the shutdown pin set. */
  void (*shutdown_pins)(void *ctx);
  /** Outside status_lock: the 40 V rail off. */
  void (*rail_off)(void *ctx);
  /** Outside status_lock: the steppers powered (the rail and the startup
   *  pin set); 0 once the rail reads on, else the rail's error. */
  int (*power_on)(void *ctx);
  /** Outside status_lock: the rail off and the shutdown pin set. */
  void (*power_off)(void *ctx);
  /** Under status_lock: the fault lines that read asserted, the latched
   *  fatal faults, the ignored lines, a bit per line; whether the reboot
   *  stop has run. */
  uint32_t (*live_faults)(void *ctx);
  uint32_t (*triggered_fatal)(void *ctx);
  uint32_t (*ignored)(void *ctx);
  int (*reboot_stopped)(void *ctx);
  /** Under status_lock: the latched faults cleared. */
  void (*clear_faults)(void *ctx);
  /** An enable's refusal named in the log, with its errno. */
  void (*note)(void *ctx, enum cnc_note what, int err);
};

/** A stop: the answer's errno. */
static inline int cnc_cmd_stop(const struct cnc_cmd_ops *o, void *ctx)
{
  struct cnc_cmd_answer a;

  o->lock(ctx);
  o->stop_request(ctx);
  a = cnc_cmd_answer(CNC_CMD_STOP, o->state(ctx));
  if (a.act == CNC_ACT_DECEL) {
    o->decel(ctx);
  } else if (a.act == CNC_ACT_ACK) {
    o->to_idle(ctx);
  }
  o->unlock(ctx);
  return a.ret;
}

/** A halt: the answer's errno. */
static inline int cnc_cmd_halt(const struct cnc_cmd_ops *o, void *ctx)
{
  struct cnc_cmd_answer a;

  o->lock(ctx);
  o->stop_request(ctx);
  a = cnc_cmd_answer(CNC_CMD_HALT, o->state(ctx));
  if (a.act == CNC_ACT_STOP_IDLE) {
    o->driver_stop(ctx, STATE_IDLE);
  } else if (a.act == CNC_ACT_ACK) {
    o->to_idle(ctx);
  }
  o->unlock(ctx);
  return a.ret;
}

/** A disable's first part, under status_lock: the stop request and the
 *  stop to disabled. *@more is set when the part under pulsebuf_lock
 *  follows (cnc_disable_rail). The answer's errno. */
static inline int cnc_disable_stop(const struct cnc_cmd_ops *o, void *ctx, bool *more)
{
  struct cnc_cmd_answer a;

  o->lock(ctx);
  o->stop_request(ctx);
  a = cnc_cmd_answer(CNC_CMD_DISABLE, o->state(ctx));
  if (a.act == CNC_ACT_STOP_DISABLED) {
    o->driver_stop(ctx, STATE_DISABLED);
  }
  o->unlock(ctx);
  *more = (a.act == CNC_ACT_STOP_DISABLED);
  return a.ret;
}

/** A disable's second part, under pulsebuf_lock: the state read again,
 *  the disable's act on it, then the rail off while the driver reads
 *  disabled. */
static inline void cnc_disable_rail(const struct cnc_cmd_ops *o, void *ctx)
{
  struct cnc_cmd_answer a;
  bool rail_off;

  (o->mutex_lock)(ctx);
  o->lock(ctx);
  a = cnc_cmd_answer(CNC_CMD_DISABLE, o->state(ctx));
  if (a.act == CNC_ACT_STOP_DISABLED) {
    o->driver_stop(ctx, STATE_DISABLED);
  }
  rail_off = cnc_disable_rail_off(o->state(ctx));
  o->unlock(ctx);
  if (rail_off) {
    o->rail_off(ctx);
  }
  (o->mutex_unlock)(ctx);
}

/** A disable: the first part's errno. */
static inline int cnc_cmd_disable(const struct cnc_cmd_ops *o, void *ctx)
{
  bool more = false;
  int ret = cnc_disable_stop(o, ctx, &more);

  if (more) {
    cnc_disable_rail(o, ctx);
  }
  return ret;
}

/** An enable: 0, or its refusal (-ESHUTDOWN, -EPERM, or the rail's
 *  error). */
static inline int cnc_cmd_enable(const struct cnc_cmd_ops *o, void *ctx)
{
  struct cnc_cmd_answer a = { 0, CNC_ACT_NONE };
  uint32_t live;
  enum cnc_state st;
  int ret, rail;

  o->lock(ctx);
  ret = cnc_shutdown_errno(o->reboot_stopped(ctx));
  o->unlock(ctx);
  if (ret) {
    o->note(ctx, CNC_NOTE_SHUT_DOWN, ret);
    return ret;
  }
  (o->mutex_lock)(ctx);
  o->lock(ctx);
  live = o->live_faults(ctx);
  ret = cnc_shutdown_errno(o->reboot_stopped(ctx));
  if (!ret) {
    a = cnc_cmd_answer(CNC_CMD_ENABLE, o->state(ctx));
    ret = a.ret ? a.ret : cnc_enable_gate(a.act, o->triggered_fatal(ctx), live & ~o->ignored(ctx));
    if (!ret && a.act == CNC_ACT_RECOVER) {
      o->clear_faults(ctx);
    }
  }
  o->unlock(ctx);
  if (ret || (a.act != CNC_ACT_POWER_ON && a.act != CNC_ACT_RECOVER)) {
    if (ret == -ESHUTDOWN) {
      o->note(ctx, CNC_NOTE_SHUT_DOWN, ret);
    } else if (ret && a.act == CNC_ACT_POWER_ON) {
      o->note(ctx, CNC_NOTE_FAULT_LATCHED, ret);
    } else if (ret && a.act == CNC_ACT_RECOVER) {
      o->note(ctx, CNC_NOTE_LINE_ASSERTED, ret);
    }
    (o->mutex_unlock)(ctx);
    return ret;
  }
  rail = o->power_on(ctx);
  o->lock(ctx);
  ret = cnc_enable_commit_errno(o->triggered_fatal(ctx), rail, o->reboot_stopped(ctx));
  st = o->state(ctx);
  if (ret == -ESHUTDOWN) {
    o->shutdown_pins(ctx);
  } else if (!ret && (st == STATE_DISABLED || st == STATE_FAULT)) {
    o->to_idle(ctx);
  }
  o->unlock(ctx);
  if (ret == -ESHUTDOWN) {
    o->note(ctx, CNC_NOTE_SHUT_DOWN, ret);
  } else if (ret) {
    o->note(ctx, CNC_NOTE_POWER_ON, ret);
    o->power_off(ctx);
  }
  (o->mutex_unlock)(ctx);
  return ret;
}

#endif
