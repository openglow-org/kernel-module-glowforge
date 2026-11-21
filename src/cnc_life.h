/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc_life.h
 *
 * How long the stepper driver's data lives, free of kernel dependencies so
 * the rule builds and is tested on the host. The data has one reference
 * for the bound device, taken at probe and given back at the end of
 * remove, and one for each open file of the pulse device, taken at its
 * open and given back at its final close. It is freed when the last of
 * them is given back: at the end of remove, or at the final close of a
 * file still open then (root's unbind of a driver this one depends on runs
 * remove under an open file). Remove marks the data gone before it
 * releases any hardware; from then on every file operation answers
 * -ENODEV and touches nothing but the reference it gives back.
 *
 * The caller holds whatever guards the counts (cnc.c: life_lock); the
 * mark is set under fops_lock held for writing, so a file operation that
 * holds it for reading sees it stable for its whole run.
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
#ifndef KERNEL_SRC_CNC_LIFE_H_
#define KERNEL_SRC_CNC_LIFE_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#endif

/** The references and the mark. */
struct cnc_life {
  unsigned int refs;
  int gone;
};

/** At probe: the bound device's reference, not gone. */
static inline void cnc_life_init(struct cnc_life *l)
{
  l->refs = 1;
  l->gone = 0;
}

/** What a file operation answers before it does anything: 0, or -ENODEV
 *  once remove has marked the data gone. */
static inline int cnc_life_errno(const struct cnc_life *l)
{
  return l->gone ? -ENODEV : 0;
}

/** An open: its reference taken, or -ENODEV once gone, with none taken. */
static inline int cnc_life_open(struct cnc_life *l)
{
  int ret = cnc_life_errno(l);

  if (!ret) {
    l->refs++;
  }
  return ret;
}

/** Remove's mark, before it releases any hardware. */
static inline void cnc_life_mark_gone(struct cnc_life *l)
{
  l->gone = 1;
}

/** A reference given back (a final close's, or remove's at its end):
 *  whether it was the last, and the data is to be freed. */
static inline bool cnc_life_put(struct cnc_life *l)
{
  return --l->refs == 0;
}

#endif
