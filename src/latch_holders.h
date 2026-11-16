/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * latch_holders.h
 *
 * The laser latch's holders. LATCH_RESET high sets the hardware button
 * latch (so LASER_ON stays blocked until a press taken with the line low),
 * and the driver parks the FIRE line in high impedance with it. The latch
 * is held by whoever has locked it and not released it since, each holder
 * through its own attribute:
 *
 * - the controller, cnc/laser_latch: the GRBL controller or the cloud
 *   client, and forgectrl's supervisor, which locks it for a controller
 *   it stops or that dies;
 * - the cooling engine, cnc/laser_latch_cooling: forgectrl's engine, at
 *   its fail tier and its dead-man locks.
 *
 * The rules:
 *
 * - Every holder holds at probe and after every final close of the pulse
 *   device.
 * - A lock sets the writer's bit and drives the line locked; a lock
 *   repeated drives it again. The cooling engine's lock sets the
 *   controller's bit as well, so whatever the controller had unlocked is
 *   undone with it.
 * - The cooling engine's release clears its own bit and never moves the
 *   line.
 * - The controller's unlock is refused while the cooling engine holds,
 *   and then changes nothing. Otherwise it clears the controller's bit and
 *   drives the line unlocked; the FIRE drive comes back with it only while
 *   no run or ramp is in flight.
 *
 * So the line goes from locked to unlocked only at a controller's unlock
 * made while no other holder holds, after the last lock of any holder: a
 * cooling lock is never undone by a controller, and its release never
 * reopens a latch the controller unlocked before it. The cooling bit is
 * never set without the controller's. FIRE is driven only while no holder
 * holds.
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
#ifndef KERNEL_SRC_LATCH_HOLDERS_H_
#define KERNEL_SRC_LATCH_HOLDERS_H_

/** The holders, one bit each. */
#define LATCH_HOLDER_CONTROLLER 0x1u
#define LATCH_HOLDER_COOLING    0x2u
#define LATCH_HOLDERS_ALL       (LATCH_HOLDER_CONTROLLER | LATCH_HOLDER_COOLING)

/** What a write asks of the line. */
enum latch_drive {
  /** The line stays as it is. */
  LATCH_DRIVE_NONE = 0,
  /** LATCH_RESET high and FIRE in high impedance. */
  LATCH_DRIVE_LOCK,
  /** LATCH_RESET low, and the FIRE drive back if latch_unlock_fire_drive
   *  says so. */
  LATCH_DRIVE_UNLOCK,
  /** The write is refused and nothing changed. */
  LATCH_DRIVE_REFUSED,
};

/** The holders after a final close of the pulse device: all of them. */
static inline unsigned int latch_holders_closed(void)
{
  return LATCH_HOLDERS_ALL;
}

/** A write by @holder (one LATCH_HOLDER_* bit) that locks (@lock nonzero)
 *  or unlocks, applied to *@holders. Returns what the line must do. The
 *  caller holds whatever guards *@holders and drives the line under it. */
static inline enum latch_drive latch_holders_write(unsigned int *holders,
                                                   unsigned int holder, int lock)
{
  if (lock) {
    *holders |= holder;
    if (holder == LATCH_HOLDER_COOLING) {
      *holders |= LATCH_HOLDER_CONTROLLER;
    }
    return LATCH_DRIVE_LOCK;
  }
  if (holder != LATCH_HOLDER_CONTROLLER) {
    *holders &= ~holder;
    return LATCH_DRIVE_NONE;
  }
  if (*holders & ~LATCH_HOLDER_CONTROLLER) {
    return LATCH_DRIVE_REFUSED;
  }
  *holders &= ~LATCH_HOLDER_CONTROLLER;
  return LATCH_DRIVE_UNLOCK;
}

/** Whether an unlock brings the FIRE drive back: never while a run or a
 *  ramp is in flight (a controlled stop plays the rest of its bytes with
 *  FIRE parked, and restoring the drive mid-run would play their fire
 *  bits at falling speed). */
static inline int latch_unlock_fire_drive(int running, int ramping)
{
  return !running && !ramping;
}

/** Whether a run start brings the FIRE drive back: only with no holder
 *  and the line reading unlocked (a disable or the panic pin set can hold
 *  the line high with no holder). */
static inline int latch_run_fire_drive(unsigned int holders, int line_level)
{
  return holders == 0 && line_level == 0;
}

#endif
