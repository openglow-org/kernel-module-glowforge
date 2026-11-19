/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * pic_sampler_policy.h
 *
 * The PIC sampler's judgments about time, free of kernel dependencies so
 * they build and are tested on the host. A read's time is taken as the read
 * starts, before its transfer, so a read never looks newer than it is.
 *
 * - The rate it runs at: the one asked for, held to PIC_SAMPLER_MAX_HZ.
 * - When its newest read is too old to report: one second, or two periods
 *   at a rate under 2 Hz, so a read on time is never refused.
 * - Whether a reader gets the newest read at all: only while the sampler
 *   runs, has a read, and that read is not too old.
 * - When a run of reads is broken: a gap of more than two periods since the
 *   last good read (a stall, an overrun, failed reads between). The windows
 *   then start over, so "the last second" holds only reads from the last
 *   second, never an old run with a new read on its end.
 * - When a recovery of the PIC is due: at most once a second, so a PIC that
 *   is gone costs the bus one resync a second, not one a read.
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
#ifndef KERNEL_SRC_PIC_SAMPLER_POLICY_H_
#define KERNEL_SRC_PIC_SAMPLER_POLICY_H_

#include "portable.h"

#ifdef __KERNEL__
#include <linux/kstrtox.h>
#endif

#define PIC_SAMPLER_NS_PER_S 1000000000LL

/** The most reads a second the sampler makes. */
#define PIC_SAMPLER_MAX_HZ 200

/** The reads a second the sampler makes unless the module parameter asks
 *  for another rate. */
#define PIC_SAMPLER_DEFAULT_HZ 50u

/** The rate the sampler runs at when @hz reads a second are asked for: 0
 *  (off) stays 0, and more than PIC_SAMPLER_MAX_HZ is held to it. */
static inline unsigned int pic_sampler_rate(unsigned int hz)
{
  return hz > PIC_SAMPLER_MAX_HZ ? PIC_SAMPLER_MAX_HZ : hz;
}

/** The rate the parameter *@hz asks for, held (pic_sampler_rate) and
 *  stored back, so the parameter reads back as the rate in use. Returns
 *  that rate. */
static inline unsigned int pic_sampler_rate_take(unsigned int *hz)
{
  *hz = pic_sampler_rate(*hz);
  return *hz;
}

/** The longest the CPU is kept busy before a PIC transaction, in
 *  microseconds: four times the default settle (500), and short against
 *  the bus lock every PIC reader waits on while it runs. */
#define PIC_SETTLE_MAX_US 2000u

/** The settle the parameter *@us asks for, held to PIC_SETTLE_MAX_US (0,
 *  off, stays 0) and stored back, so the parameter reads back as the
 *  settle in use. Returns it. */
static inline unsigned int pic_settle_take(unsigned int *us)
{
  if (*us > PIC_SETTLE_MAX_US) {
    *us = PIC_SETTLE_MAX_US;
  }
  return *us;
}

/** A run-time write of the settle's module parameter, @val as written: a
 *  decimal count read whole (kstrtouint, one optional trailing newline),
 *  held to PIC_SETTLE_MAX_US (pic_settle_take) into *@us. The parser's
 *  error for any other text, *@us left alone. */
static inline int pic_settle_parse(const char *val, unsigned int *us)
{
  unsigned int v;
  int ret = kstrtouint(val, 10, &v);

  if (ret) {
    return ret;
  }
  pic_settle_take(&v);
  *us = v;
  return 0;
}

/** The period at @hz reads a second, nanoseconds (@hz at least 1). A
 *  32-bit division: a second's nanoseconds fit, and 32-bit ARM has no
 *  64-bit divide in the kernel. */
static inline long long pic_sampler_period_ns(unsigned int hz)
{
  return (long long)(1000000000u / (hz ? hz : 1u));
}

/** The age past which the newest read is not reported. */
static inline long long pic_sampler_stale_ns(unsigned int hz)
{
  long long two = 2 * pic_sampler_period_ns(hz);
  return two > PIC_SAMPLER_NS_PER_S ? two : PIC_SAMPLER_NS_PER_S;
}

/** Whether the newest read is current enough to report at @now_ns: the
 *  sampler is @running, it has a read (@read_ns is its time, 0: none yet),
 *  and the read is no older than the stale age. */
static inline int pic_sampler_fresh(int running, long long read_ns, long long now_ns, unsigned int hz)
{
  return running && read_ns != 0 && now_ns - read_ns <= pic_sampler_stale_ns(hz);
}

/** Whether a good read at @now_ns breaks the run that ended at @prev_ns
 *  (0: no read yet, nothing to break). */
static inline int pic_sampler_run_broken(long long prev_ns, long long now_ns, unsigned int hz)
{
  return prev_ns != 0 && now_ns - prev_ns > 2 * pic_sampler_period_ns(hz);
}

/** The least time between two recoveries of the PIC (a resync, or its
 *  outputs written again). */
#define PIC_SAMPLER_RECOVER_NS PIC_SAMPLER_NS_PER_S

/** Whether a recovery is due at @now_ns, the last one tried at @last_ns
 *  (0: none yet). */
static inline int pic_sampler_recover_due(long long last_ns, long long now_ns)
{
  return last_ns == 0 || now_ns - last_ns >= PIC_SAMPLER_RECOVER_NS;
}

#endif
