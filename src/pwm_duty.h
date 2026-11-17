/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * pwm_duty.h
 *
 * A PWM channel's duty, free of kernel dependencies so it builds and is
 * tested on the host: the duty fraction's length in nanoseconds, and the
 * rule that the duty a channel stores, which its attribute reads back, is
 * the one the PWM took.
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
#ifndef KERNEL_SRC_PWM_DUTY_H_
#define KERNEL_SRC_PWM_DUTY_H_

#include "portable.h"

/** The high time, in ns, of duty fraction @duty over @period_ns: 0 is 0 %,
 *  and 1 to 65535 are (duty + 1) / 65536 of the period, so 65535 is the
 *  whole period. The product is 64-bit: a period of 65,536 ns or more
 *  would overflow 32 bits at full duty. */
static inline uint32_t pwm_duty_ns(uint32_t period_ns, uint16_t duty)
{
  if (duty == 0) {
    return 0;
  }
  return (uint32_t)(((uint64_t)period_ns * ((uint32_t)duty + 1u)) >> 16);
}

/** Applies @duty through @apply (the PWM's own configuration call, given
 *  the high time and the period in ns; 0 or a negative errno), and stores
 *  it in *@stored only when the PWM took it: what is stored, and read
 *  back, is the duty in force. Returns @apply's result. */
static inline int pwm_duty_set(uint16_t *stored, uint32_t period_ns, uint16_t duty,
                               int (*apply)(void *ctx, uint32_t duty_ns, uint32_t period_ns),
                               void *ctx)
{
  int ret = apply(ctx, pwm_duty_ns(period_ns, duty), period_ns);

  if (ret == 0) {
    *stored = duty;
  }
  return ret;
}

#endif
