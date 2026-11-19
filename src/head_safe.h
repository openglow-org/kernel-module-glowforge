/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * head_safe.h
 *
 * The head's safe state and its shutdown, as sequences of the driver's
 * steps (struct head_safe_ops, in head.c), free of kernel dependencies so
 * they build and are tested on the host. head.c reaches the safe state
 * only through them (tests/teardown_lint.pl checks the call sites).
 *
 * - The safe state's steps, under the head's lock: the lens driver
 *   disabled at its low current, the measuring laser off, the UV LED off;
 *   each tried, the first error returned.
 * - The safe state (the probe, the dead man's switch, head/safe, remove):
 *   the steps in one hold of the lock, so no write lands between them,
 *   whether or not the shutdown has marked the head. The steps take no
 *   refusal, so after the mark they are a retry of the shutdown's: a step
 *   that did not hold there is tried again.
 * - The shutdown (halt, power-off, reboot): the head marked shut down and
 *   then made safe, in one hold of the lock. The mark comes first, so a
 *   write that waits for the lock through the steps finds it set and is
 *   refused (head_write_refused): only the safe state's own steps write
 *   the emitters and the lens after it, to the reset, which the head's
 *   registers outlast.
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
#ifndef KERNEL_SRC_HEAD_SAFE_H_
#define KERNEL_SRC_HEAD_SAFE_H_

/** The driver's steps; ctx is its own. */
struct head_safe_ops {
  /** The head's lock taken and released. */
  void (*lock)(void *ctx);
  void (*unlock)(void *ctx);
  /** The safe state named in the log. */
  void (*say)(void *ctx);
  /** Under the lock, with no refusal: the lens driver disabled at its low
   *  current, the measuring laser off, the UV LED off. 0, or a negative
   *  errno. */
  int (*lens_off)(void *ctx);
  int (*laser_off)(void *ctx);
  int (*uv_off)(void *ctx);
};

/** The safe state's steps, under the lock: each tried; the first error, or
 *  0. */
static inline int head_safe_steps_locked(const struct head_safe_ops *o, void *ctx)
{
  int ret, first = 0;

  o->say(ctx);
  ret = o->lens_off(ctx);
  if (ret < 0 && !first)
    first = ret;
  ret = o->laser_off(ctx);
  if (ret < 0 && !first)
    first = ret;
  ret = o->uv_off(ctx);
  if (ret < 0 && !first)
    first = ret;
  return first;
}

/** The safe state, in one hold of the lock, marked or not: the first
 *  step's error, or 0. */
static inline int head_safe_make(const struct head_safe_ops *o, void *ctx)
{
  int ret;

  o->lock(ctx);
  ret = head_safe_steps_locked(o, ctx);
  o->unlock(ctx);
  return ret;
}

/** Halt, power-off and reboot: the mark, then the safe state, in one hold
 *  of the lock. */
static inline int head_safe_shutdown(const struct head_safe_ops *o, void *ctx, int *shut_down)
{
  int ret;

  o->lock(ctx);
  *shut_down = 1;
  ret = head_safe_steps_locked(o, ctx);
  o->unlock(ctx);
  return ret;
}

#endif
