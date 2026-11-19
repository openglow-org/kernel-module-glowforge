// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * cnc_interlock.h
 *
 * Remote-interlock latch drive.
 *
 * The control board's interlock latch (a CD4043B R/S latch in the laser
 * safing chain) blocks the LASER_ON gate while its Q is set. Its RESET input
 * is the interlock loop itself (closed = reset), but its SET input is the
 * SoC's INTERLOCK_LATCH_RESET line: an open loop only releases the reset, so
 * the latch never trips unless the SoC sets it. This unit owns that line and
 * holds it high whenever the loop reads open - or whenever no switch device
 * reports the loop at all - so that an open interlock blocks emission in
 * hardware. Because the latch is set-dominant, it stays blocked until the
 * line is released again *and* the loop is closed.
 *
 * Each attached switch device keeps its own reading, and the line is
 * released only while every attached device reads the loop closed. A
 * device's reading comes from its events, and is checked against the
 * device's own switch state (the input core's bitmap, which it keeps
 * whoever else reads the device) at every run start and every
 * CNC_INTERLOCK_POLL_MS: the reading becomes the bitmap's, and a check
 * that found the two apart counts that device open until a check finds
 * them agreeing. So a grab alone (a reader that takes the device for
 * itself, which keeps every event from this handler) cannot hold the line
 * released past one check. A writer that injects a closed reading into
 * the device's event node moves the bitmap with it, and the check does
 * not catch that.
 *
 * The switch device is the one the device tree names: the cnc node's
 * CNC_INTERLOCK_SWITCHES_PROP property points at the machine's gpio-keys
 * node, and only an input device whose parent is that node is attached. A
 * cnc node without the property attaches nothing, so the line stays high.
 *
 * The policy is deliberately free of kernel dependencies so it can be built
 * and exercised on the host; the kernel glue (an input handler on the
 * gpio-keys switch device) is compiled only under __KERNEL__.
 *
 * Copyright 2020-2026 514 LLC d/b/a OpenGlow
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
#ifndef KERNEL_SRC_CNC_INTERLOCK_H_
#define KERNEL_SRC_CNC_INTERLOCK_H_

#ifdef __KERNEL__
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#else
#include <linux/input-event-codes.h>
#include <stdbool.h>
#endif

/**
 * EV_SW code the machine device tree assigns to the remote-interlock loop
 * (gpio-keys "interlock"; the switch reads active while the loop is OPEN).
 */
#define CNC_INTERLOCK_SW_CODE 5

/**
 * The cnc node's property that names the switch device the handler binds
 * to: a phandle to the machine's gpio-keys node. No other device that
 * happens to report the same switch code is attached.
 */
#define CNC_INTERLOCK_SWITCHES_PROP "interlock-switches"

/** How often each attached device's reading is checked against its own
 *  switch state, milliseconds. */
#define CNC_INTERLOCK_POLL_MS 10

struct cnc_interlock;

/** Writes the INTERLOCK_LATCH_RESET line: 1 = set the latch (block). */
typedef void (*cnc_interlock_drive_fn)(struct cnc_interlock *il, int level);

/** One switch device's view of the loop. */
struct cnc_interlock_dev {
  /** Attached: counted by the policy. */
  bool attached;
  /** Its reading: from its events, and from its switch state at a check. */
  bool open;
  /** The last check found its reading and its switch state apart. */
  bool mismatch;
};

struct cnc_interlock {
  cnc_interlock_drive_fn drive;
  /** Number of switch devices currently reporting the loop. */
  int attached;
  /** Number of attached devices counted open (reading open, or the last
   *  check found them apart). */
  int open;
  /** Level last handed to drive(); -1 until the first call. */
  int level;
#ifdef __KERNEL__
  /** Serializes the policy state between the input path, connect and
   *  disconnect, and the checks. */
  spinlock_t lock;
  struct input_handler handler;
  /** The attached handles, for the checks (under lock). */
  struct list_head handles;
  /** Runs the check every CNC_INTERLOCK_POLL_MS. */
  struct hrtimer poll_timer;
  /** The switch device's node (CNC_INTERLOCK_SWITCHES_PROP), held from
   *  register to unregister; NULL attaches nothing. */
  struct device_node *switches;
#endif
};

/* ---- policy (host-buildable) ---- */

/** Initializes the state and drives the fail-safe level (blocked). */
void cnc_interlock_init(struct cnc_interlock *il, cnc_interlock_drive_fn drive);
/** Switch device @dev now reports the loop; @loop_open is its current reading. */
void cnc_interlock_attach(struct cnc_interlock *il, struct cnc_interlock_dev *dev, bool loop_open);
/** Switch device @dev went away. A device not attached is ignored. */
void cnc_interlock_detach(struct cnc_interlock *il, struct cnc_interlock_dev *dev);
/** Feeds one input event from @dev; anything other than the interlock
 *  switch, or from a device not attached, is ignored. Any reading other
 *  than 0 is open. */
void cnc_interlock_event(struct cnc_interlock *il, struct cnc_interlock_dev *dev,
                         unsigned int type, unsigned int code, int value);
/** Checks @dev's reading against its own switch state, @state_open (the
 *  input core's bitmap): the reading becomes the state, and a check that
 *  found them apart counts @dev open until one finds them agreeing. A
 *  device not attached is ignored. */
void cnc_interlock_check(struct cnc_interlock *il, struct cnc_interlock_dev *dev, bool state_open);
/** The level the policy wants on the line for the current state. */
int cnc_interlock_level(const struct cnc_interlock *il);
/** Whether a device whose parent's device tree node is @parent_node (NULL:
 *  none) is the switch device the handler binds to: the node the cnc node
 *  names, @switch_node (NULL: none named, so no device is). */
bool cnc_interlock_is_switch_device(const void *parent_node, const void *switch_node);

#ifdef __KERNEL__
/* ---- kernel glue ---- */

/** Registers the input handler and starts the checks; call after
 *  cnc_interlock_init(). @switches is the switch device's node
 *  (CNC_INTERLOCK_SWITCHES_PROP), whose reference the handler takes; NULL
 *  attaches nothing. */
int cnc_interlock_register(struct cnc_interlock *il, const char *name, struct device_node *switches);
/** Stops the checks and unregisters the input handler; the line is left
 *  in the blocked state. */
void cnc_interlock_unregister(struct cnc_interlock *il);
/** Checks every attached device against its switch state now (a run
 *  start). */
void cnc_interlock_poll(struct cnc_interlock *il);
#endif

#endif
