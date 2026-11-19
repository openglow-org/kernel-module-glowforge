// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * cnc_interlock.c
 *
 * Remote-interlock latch drive: policy plus the kernel input-handler glue.
 * See cnc_interlock.h for the hardware background.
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
#include "cnc_interlock.h"

#ifdef __KERNEL__
#include <linux/bitops.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#else
#include <string.h>
#endif

/* ------------------------------------------------------------------------
 * Policy
 *
 * The line is high (latch set, emission blocked) unless at least one switch
 * device is attached AND every attached device is counted closed. Nothing
 * here sleeps or allocates: the kernel calls it from the input event path
 * and from a timer.
 * ---------------------------------------------------------------------- */

int cnc_interlock_level(const struct cnc_interlock *il)
{
  return (il->attached > 0 && il->open == 0) ? 0 : 1;
}

static void cnc_interlock_apply(struct cnc_interlock *il)
{
  int level = cnc_interlock_level(il);
  if (level != il->level) {
    il->level = level;
    il->drive(il, level);
  }
}

/* Whether a device counts open: its reading, or a check that found its
 * reading and its switch state apart. */
static int cnc_interlock_counted_open(const struct cnc_interlock_dev *dev)
{
  return dev->open || dev->mismatch;
}

void cnc_interlock_init(struct cnc_interlock *il, cnc_interlock_drive_fn drive)
{
#ifdef __KERNEL__
  spin_lock_init(&il->lock);
  INIT_LIST_HEAD(&il->handles);
#endif
  il->drive = drive;
  il->attached = 0;
  il->open = 0;
  il->level = -1;
  cnc_interlock_apply(il);
}

void cnc_interlock_attach(struct cnc_interlock *il, struct cnc_interlock_dev *dev, bool loop_open)
{
  if (dev->attached) {
    return;
  }
  dev->attached = true;
  dev->open = loop_open;
  dev->mismatch = false;
  il->attached++;
  il->open += cnc_interlock_counted_open(dev);
  cnc_interlock_apply(il);
}

void cnc_interlock_detach(struct cnc_interlock *il, struct cnc_interlock_dev *dev)
{
  if (!dev->attached) {
    return;
  }
  il->open -= cnc_interlock_counted_open(dev);
  il->attached--;
  dev->attached = false;
  cnc_interlock_apply(il);
}

void cnc_interlock_event(struct cnc_interlock *il, struct cnc_interlock_dev *dev,
                         unsigned int type, unsigned int code, int value)
{
  int was;
  if (type != EV_SW || code != CNC_INTERLOCK_SW_CODE || !dev->attached) {
    return;
  }
  was = cnc_interlock_counted_open(dev);
  dev->open = (value != 0);
  il->open += cnc_interlock_counted_open(dev) - was;
  cnc_interlock_apply(il);
}

void cnc_interlock_check(struct cnc_interlock *il, struct cnc_interlock_dev *dev, bool state_open)
{
  int was;
  if (!dev->attached) {
    return;
  }
  was = cnc_interlock_counted_open(dev);
  dev->mismatch = (dev->open != state_open);
  dev->open = state_open;
  il->open += cnc_interlock_counted_open(dev) - was;
  cnc_interlock_apply(il);
}

bool cnc_interlock_is_switch_device(const void *parent_node, const void *switch_node)
{
  return parent_node != NULL && parent_node == switch_node;
}


#ifdef __KERNEL__
/* ------------------------------------------------------------------------
 * Kernel glue: an input handler bound to the machine's gpio-keys switch
 * device (the node the cnc node's CNC_INTERLOCK_SWITCHES_PROP names) when
 * it exposes the interlock switch code. This leaves the GPIO owned by
 * gpio-keys - userspace keeps its EV_SW view.
 * ---------------------------------------------------------------------- */

struct cnc_interlock_handle {
  struct input_handle handle;
  struct cnc_interlock_dev dev;
  /** On il->handles while attached (under il->lock). */
  struct list_head node;
};

static void cnc_interlock_input_event(struct input_handle *handle,
  unsigned int type, unsigned int code, int value)
{
  /* Called with the device's event_lock held and interrupts disabled;
   * the drive callback is a plain memory-mapped GPIO write. */
  struct cnc_interlock *il = handle->private;
  struct cnc_interlock_handle *h = container_of(handle, struct cnc_interlock_handle, handle);
  spin_lock(&il->lock);
  cnc_interlock_event(il, &h->dev, type, code, value);
  spin_unlock(&il->lock);
}


/* Only the machine's own switch device: a device whose parent is the
 * gpio-keys node the cnc node names. A device another driver or a
 * userspace input device creates has no such parent, whatever switch
 * codes it reports, and neither has a second node with the same name. */
static bool cnc_interlock_input_match(struct input_handler *handler, struct input_dev *dev)
{
  struct cnc_interlock *il = container_of(handler, struct cnc_interlock, handler);
  struct device_node *np = dev->dev.parent ? dev->dev.parent->of_node : NULL;
  return cnc_interlock_is_switch_device(np, il->switches);
}


static int cnc_interlock_input_connect(struct input_handler *handler,
  struct input_dev *dev, const struct input_device_id *id)
{
  struct cnc_interlock *il = container_of(handler, struct cnc_interlock, handler);
  struct cnc_interlock_handle *h;
  unsigned long flags;
  bool loop_open;
  int err;

  h = kzalloc(sizeof(*h), GFP_KERNEL);
  if (!h) {
    return -ENOMEM;
  }
  h->handle.dev = dev;
  h->handle.handler = handler;
  h->handle.name = handler->name;
  h->handle.private = il;
  INIT_LIST_HEAD(&h->node);

  err = input_register_handle(&h->handle);
  if (err) {
    goto err_free;
  }
  err = input_open_device(&h->handle);
  if (err) {
    goto err_unregister;
  }

  /* Snapshot the loop state under the device's event lock: the input core
   * suppresses no-change EV_SW events, so an already-open loop would
   * otherwise never be reported to us. Lock order matches the event path
   * (dev->event_lock, then il->lock). */
  spin_lock_irqsave(&dev->event_lock, flags);
  loop_open = test_bit(CNC_INTERLOCK_SW_CODE, dev->sw);
  spin_lock(&il->lock);
  cnc_interlock_attach(il, &h->dev, loop_open);
  list_add_tail(&h->node, &il->handles);
  spin_unlock(&il->lock);
  spin_unlock_irqrestore(&dev->event_lock, flags);
  return 0;

err_unregister:
  input_unregister_handle(&h->handle);
err_free:
  kfree(h);
  return err;
}


static void cnc_interlock_input_disconnect(struct input_handle *handle)
{
  struct cnc_interlock *il = handle->private;
  struct cnc_interlock_handle *h = container_of(handle, struct cnc_interlock_handle, handle);
  unsigned long flags;

  /* Off the checks' list and detached (the line re-blocks if it was the
   * last device) before the handle goes: a check never reaches a handle
   * on its way out, and an event that still arrives finds it detached. */
  spin_lock_irqsave(&il->lock, flags);
  list_del_init(&h->node);
  cnc_interlock_detach(il, &h->dev);
  spin_unlock_irqrestore(&il->lock, flags);
  input_close_device(handle);
  input_unregister_handle(handle);
  kfree(h);
}


void cnc_interlock_poll(struct cnc_interlock *il)
{
  struct cnc_interlock_handle *h;
  unsigned long flags;

  /* The switch state is read without the device's event lock (the event
   * path takes that lock before il->lock, so taking it here would invert
   * the order). One bit read is atomic; a check that lands between the
   * input core's update of the bitmap and this handler's event counts the
   * device open for one period, never closed. */
  spin_lock_irqsave(&il->lock, flags);
  list_for_each_entry(h, &il->handles, node) {
    cnc_interlock_check(il, &h->dev, test_bit(CNC_INTERLOCK_SW_CODE, h->handle.dev->sw));
  }
  spin_unlock_irqrestore(&il->lock, flags);
}


static enum hrtimer_restart cnc_interlock_poll_timer_fn(struct hrtimer *timer)
{
  struct cnc_interlock *il = container_of(timer, struct cnc_interlock, poll_timer);
  cnc_interlock_poll(il);
  hrtimer_forward_now(timer, ms_to_ktime(CNC_INTERLOCK_POLL_MS));
  return HRTIMER_RESTART;
}


static const struct input_device_id cnc_interlock_ids[] = {
  {
    .flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_SWBIT,
    .evbit = { BIT_MASK(EV_SW) },
    .swbit = { [BIT_WORD(CNC_INTERLOCK_SW_CODE)] = BIT_MASK(CNC_INTERLOCK_SW_CODE) },
  },
  { },
};


int cnc_interlock_register(struct cnc_interlock *il, const char *name, struct device_node *switches)
{
  int ret;
  il->switches = switches;
  il->handler.event = cnc_interlock_input_event;
  il->handler.match = cnc_interlock_input_match;
  il->handler.connect = cnc_interlock_input_connect;
  il->handler.disconnect = cnc_interlock_input_disconnect;
  il->handler.name = name;
  il->handler.id_table = cnc_interlock_ids;
  ret = input_register_handler(&il->handler);
  if (ret) {
    of_node_put(il->switches);
    il->switches = NULL;
    return ret;
  }
  hrtimer_init(&il->poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
  il->poll_timer.function = cnc_interlock_poll_timer_fn;
  hrtimer_start(&il->poll_timer, ms_to_ktime(CNC_INTERLOCK_POLL_MS), HRTIMER_MODE_REL_SOFT);
  return 0;
}


void cnc_interlock_unregister(struct cnc_interlock *il)
{
  hrtimer_cancel(&il->poll_timer);
  /* Disconnects every handle, which detaches and re-blocks the line. */
  input_unregister_handler(&il->handler);
  of_node_put(il->switches);
  il->switches = NULL;
}
#endif /* __KERNEL__ */
