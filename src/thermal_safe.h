/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * thermal_safe.h
 *
 * The thermal driver's heat sources: their leased levels (struct
 * thermal_leases, heater_lease.h's rules), the writes and the timer's edge
 * that change them, their safe state, and the orders the driver is torn
 * down in, as sequences of the driver's steps (struct thermal_safe_ops, in
 * thermal.c). thermal.c reaches the leases and the TEC's pin only through
 * them (tests/teardown_lint.pl checks the call sites).
 *
 * - A write, under the heater's lock: the heater's duty (heater_lease_store)
 *   or the TEC's state. A TEC write takes its level first
 *   (tec_store_level: once the shutdown has begun a write of 1 is refused
 *   and changes nothing), then writes its lease (tec_lease_write) and then
 *   drives the pin, so the pin is never on without a lease that ends it.
 * - The timer's edge, under the same lock: the heater's look at its lease
 *   and its next level (heater_pwm_edge), then the TEC's look at its lease;
 *   the TEC's pin is driven low only where that look ended the lease. The
 *   heater's pin is the timer's to drive, after.
 * - The safe state (the dead man's switch): the leased levels to zero
 *   first, under the lock (the heater's duty and the TEC's state; a zero
 *   moves no lease and is no lapse), so the running timer holds the
 *   heater's pin low instead of raising it on its next edge and finds no
 *   TEC lease to end, then the heat sources' pins (heater and TEC) low. The
 *   pump and the fans are not part of it.
 * - Stopping the heater: its timer first, then its pin low, whatever the
 *   timer's last edge was. Only the timer raises the heater's pin, so once
 *   it has stopped no write of the duty can turn the heater on.
 * - Remove: the attributes first, so no write turns a heat source on
 *   between the safe state and the timer's end; then the safe state, the
 *   dead man's switch notifier, the panic and oops notifiers, the heater
 *   stopped, the lapse work.
 * - Shutdown (halt, power-off, reboot): the leases marked stopped first,
 *   under the lock, so a TEC write of 1 after it is refused (the device
 *   stays bound and its attributes stay, and a writer such as the cooling
 *   engine may still be running after a forced reboot or halt, with no
 *   timer left to end a lease); then the safe state and the heater
 *   stopped.
 * - Panic and oops: the heater's and the TEC's pins low and nothing else.
 *   Interrupts are off from the panic to the reset, so the heater's timer
 *   never takes another edge and its lease cannot end the heater; the pins
 *   are written directly, no lock is taken and nothing is canceled.
 *
 * Free of kernel dependencies so it builds and is tested on the host.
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
#ifndef KERNEL_SRC_THERMAL_SAFE_H_
#define KERNEL_SRC_THERMAL_SAFE_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif
#include "heater_lease.h"

/** The heat sources' leased levels (heater_lease.h), under the heater's
 *  lock, which the heater's timer takes from its hard IRQ too. */
struct thermal_leases {
  /** The heater's duty (0 to HEATER_DUTY_MAX), its lease's end, and the
   *  leases that ran out with it on. */
  unsigned short heater_duty;
  long long heater_until_ns;
  unsigned int heater_lapses;
  /** The level the timer last drove the heater's pin to: the next edge's
   *  phase, kept here, not read back from the pad. */
  int heater_level;
  /** The TEC's state (0 or 1), its lease's end, and the leases that ran
   *  out with it on. */
  unsigned short tec_on;
  long long tec_until_ns;
  unsigned int tec_lapses;
  /** Set by the shutdown's first step: a TEC write of 1 after it is
   *  refused. */
  int stopped;
};

/** The driver's steps; ctx is its own. */
struct thermal_safe_ops {
  /** The heater's lock taken and released. */
  void (*lock)(void *ctx);
  void (*unlock)(void *ctx);
  /** The heat sources' pins low: the heater and the TEC. */
  void (*pins_low)(void *ctx);
  /** The heater's PWM timer stopped; returns once no callback runs. */
  void (*stop_timer)(void *ctx);
  /** The heater's pin driven low. */
  void (*heater_pin_low)(void *ctx);
  /** The TEC's pin driven to @level (1: on). */
  void (*tec_pin)(void *ctx, int level);
  /** The sysfs attributes and the /sys/glowforge link removed. */
  void (*remove_attrs)(void *ctx);
  /** The dead man's switch notifier unregistered. */
  void (*unregister_dms)(void *ctx);
  /** The panic and oops notifiers unregistered. */
  void (*unregister_crash)(void *ctx);
  /** The lapse's log work canceled; returns once it does not run. */
  void (*cancel_lapse_work)(void *ctx);
};

/** The level a TEC write of @on (0 or 1) takes: once the shutdown has
 *  begun (@stopped), a write of 1 is refused (-ESHUTDOWN) and 0 is taken;
 *  before it, @on. */
static inline int tec_store_level(int stopped, int on)
{
  return stopped && on ? -ESHUTDOWN : on;
}

/** A TEC write of @on (0 or 1) at @now_ns, for a lease of @lease_ms, under
 *  the heater's lock: the level it takes (tec_store_level), then its lease
 *  written (tec_lease_write), then the pin driven to it. A refused write
 *  changes nothing. Returns 0, or -ESHUTDOWN. */
static inline int thermal_tec_store(const struct thermal_safe_ops *o, void *ctx,
                                    struct thermal_leases *l, int on, long long now_ns,
                                    unsigned int lease_ms)
{
  int level;

  o->lock(ctx);
  level = tec_store_level(l->stopped, on);
  if (level >= 0) {
    tec_lease_write(&l->tec_on, &l->tec_until_ns, level, now_ns, lease_ms);
    o->tec_pin(ctx, level);
  }
  o->unlock(ctx);
  return level < 0 ? level : 0;
}

/** A heater duty write of @value at @now_ns, for a lease of @lease_ms,
 *  under the heater's lock (heater_lease_store): 0, or -1 for a value over
 *  full scale, refused with nothing changed. The pin follows on the
 *  timer's next edge. */
static inline int thermal_heater_store(const struct thermal_safe_ops *o, void *ctx,
                                       struct thermal_leases *l, unsigned long value,
                                       long long now_ns, unsigned int lease_ms)
{
  int ret;

  o->lock(ctx);
  ret = heater_lease_store(&l->heater_duty, &l->heater_until_ns, value, now_ns, lease_ms);
  o->unlock(ctx);
  return ret;
}

/** One edge of the heater's timer at @now_ns, under the heater's lock: the
 *  heater's look at its lease and its next level from the level it kept
 *  (heater_pwm_edge: *@heater_level, *@next_ns, and the level kept for the
 *  next edge), then the TEC's look at its lease (heater_lease_tick), and
 *  the TEC's pin driven low only where that look ended the lease (a write
 *  drives it otherwise). Returns whether either look ended a lease. */
static inline int thermal_lease_edge(const struct thermal_safe_ops *o, void *ctx,
                                     struct thermal_leases *l, long long now_ns,
                                     int *heater_level, long long *next_ns)
{
  int lapsed, tec_lapsed;

  o->lock(ctx);
  lapsed = heater_pwm_edge(&l->heater_duty, l->heater_until_ns, now_ns, &l->heater_lapses,
                           l->heater_level, heater_level, next_ns);
  l->heater_level = *heater_level;
  tec_lapsed = heater_lease_tick(&l->tec_on, l->tec_until_ns, now_ns, &l->tec_lapses);
  if (tec_lapsed) {
    o->tec_pin(ctx, 0);
  }
  o->unlock(ctx);
  return lapsed || tec_lapsed;
}

/** The safe state. */
static inline void thermal_safe_state(const struct thermal_safe_ops *o, void *ctx,
                                      struct thermal_leases *l)
{
  o->lock(ctx);
  l->heater_duty = 0;
  l->tec_on = 0;
  o->unlock(ctx);
  o->pins_low(ctx);
}

/** The heater stopped. */
static inline void thermal_safe_stop_heater(const struct thermal_safe_ops *o, void *ctx)
{
  o->stop_timer(ctx);
  o->heater_pin_low(ctx);
}

/** Remove, up to the release of the pins, PWMs and interrupts. */
static inline void thermal_safe_remove(const struct thermal_safe_ops *o, void *ctx,
                                       struct thermal_leases *l)
{
  o->remove_attrs(ctx);
  thermal_safe_state(o, ctx, l);
  o->unregister_dms(ctx);
  o->unregister_crash(ctx);
  thermal_safe_stop_heater(o, ctx);
  o->cancel_lapse_work(ctx);
}

/** Halt, power-off and reboot. */
static inline void thermal_safe_shutdown(const struct thermal_safe_ops *o, void *ctx,
                                         struct thermal_leases *l)
{
  o->lock(ctx);
  l->stopped = 1;
  o->unlock(ctx);
  thermal_safe_state(o, ctx, l);
  thermal_safe_stop_heater(o, ctx);
}

/** A panic or an oops: the pins alone, from the atomic panic and die
 *  chains. */
static inline void thermal_safe_panic(const struct thermal_safe_ops *o, void *ctx)
{
  o->heater_pin_low(ctx);
  o->tec_pin(ctx, 0);
}

#endif
