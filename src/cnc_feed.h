/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc_feed.h
 *
 * When the charge-pump feed toggles. Each CHG_PUMP edge retriggers the
 * board's HV one-shot, and HV_ENABLE drops when the edges stop (about
 * 0.45 s on the bench reference), so the feed is what keeps the laser
 * supply armed through a run. It runs from a soft hrtimer, in softirq
 * context, and softirqs keep running when every process is starved: a
 * kernel bug that spins in task context with preemption off and
 * interrupts on still takes the timer interrupt, and the softirqs run at
 * its exit, while forgectrl's gates, its dead man and the controllers get
 * no CPU at all.
 *
 * So the feed also needs the liveness token: a stamp that a thread of the
 * module's own refreshes every CNC_LIVENESS_STAMP_MS. A thread is what such
 * a spin starves, whatever its priority. This one runs at SCHED_FIFO 50
 * (sched_set_fifo), above the pulse feeder's threads. Its stamp also stops,
 * while the CPU runs and the feed is still due, for:
 *
 * - console output flushed with preemption off: printk keeps preemption
 *   off across the whole backlog it flushes (interrupts are off only for
 *   each record), so one flush longer than the lease, about 11.5 KB at
 *   115200 baud, ends the feed;
 * - SCHED_FIFO 50 peers (threaded interrupt handlers, the watchdog core's
 *   worker), or anything at a higher real-time priority, running longer
 *   than the lease.
 *
 * Each of those ends the feed with the cut going on dark; none of them
 * keeps the feed alive. The real-time throttle, which, once real-time
 * threads have run 950 ms of a second, holds them off for the remaining
 * 50 ms, only delays a stamp. The rules:
 *
 * - The feed toggles only while a run is in progress.
 * - It toggles only while the token is no older than CNC_LIVENESS_LEASE_MS,
 *   taken in ticks of the kernel's tick counter (CNC_LIVENESS_LEASE_TICKS).
 *   The first feed that finds it older ends the feed for the rest of that
 *   run (the timer is not rearmed), and the supply drops one one-shot
 *   period after the last edge. The next run start primes the feed again.
 * - The token's age is taken modulo the counter's width, so a counter that
 *   wraps neither ends nor extends the feed, and a stamp that reads ahead
 *   of now reads as stale.
 *
 * The lease sits above the longest wait that thread sees in normal
 * operation (its 100 ms period, the throttle's 50 ms, and an oops-sized
 * console burst: a stack dump at 115200 baud is about 0.3 s), and the lease
 * plus the one-shot stays under the earliest soft-lockup report (about
 * 3.5 s with watchdog_thresh=2), which is the bound without the token.
 *
 * Free of kernel dependencies so it builds and is tested on the host; the
 * host defines HZ as the image's CONFIG_HZ before including it.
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
#ifndef KERNEL_SRC_CNC_FEED_H_
#define KERNEL_SRC_CNC_FEED_H_

#ifdef __KERNEL__
#include <linux/compiler.h>
#include <linux/jiffies.h>
#include <linux/types.h>
#define CNC_FEED_READ(x)     READ_ONCE(x)
#define CNC_FEED_WRITE(x, v) WRITE_ONCE(x, v)
#else
#include <stdbool.h>
#include <stdint.h>
#ifndef HZ
#error "define HZ (the image's CONFIG_HZ) before including cnc_feed.h"
#endif
#define CNC_FEED_READ(x)     (x)
#define CNC_FEED_WRITE(x, v) ((x) = (v))
#endif

#include "uapi/glowforge.h"

/** How often the liveness thread stamps the token. */
#define CNC_LIVENESS_STAMP_MS 100u
/** The oldest token the feed accepts. */
#define CNC_LIVENESS_LEASE_MS 1000u
/** The lease in ticks of the kernel's tick counter, rounded up. */
#define CNC_LIVENESS_LEASE_TICKS ((CNC_LIVENESS_LEASE_MS * (uint32_t)HZ + 999u) / 1000u)

/** The liveness token: the tick counter's low 32 bits at the last stamp. */
struct cnc_liveness {
  uint32_t stamp;
};

/**
 * Whether the feed may toggle now. @running: a run is in progress. @now and
 * @stamp: the free-running tick counter now and at the token's last stamp.
 * @lease: the lease in the same ticks.
 */
static inline int cnc_feed_allowed(int running, uint32_t now, uint32_t stamp,
                                   uint32_t lease)
{
  return running && (uint32_t)(now - stamp) <= lease;
}

/** The liveness thread's stamp, at tick @now. */
static inline void cnc_liveness_stamp(struct cnc_liveness *token, uint32_t now)
{
  CNC_FEED_WRITE(token->stamp, now);
}

/** The token's age at tick @now, in ticks. */
static inline uint32_t cnc_liveness_age(const struct cnc_liveness *token, uint32_t now)
{
  return (uint32_t)(now - CNC_FEED_READ(token->stamp));
}

/**
 * The feed's decision as its timer callback makes it: whether CHG_PUMP
 * toggles at tick @now with the driver in @state and the liveness @token.
 * False ends the feed for the rest of the run.
 */
static inline bool cnc_feed_now(enum cnc_state state,
                                const struct cnc_liveness *token, uint32_t now)
{
  return cnc_feed_allowed(state == STATE_RUNNING, now, CNC_FEED_READ(token->stamp),
                          CNC_LIVENESS_LEASE_TICKS);
}

#endif
