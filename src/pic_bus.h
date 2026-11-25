/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * pic_bus.h
 *
 * The rules of the PIC's bus, free of kernel dependencies so they build and
 * are tested on the host. pic.c gives them the lock, the SPI transfer and
 * the rewrite of the outputs (struct pic_bus_ops), and reaches the bus only
 * through them (tests/pic_bus_lint.pl checks the call sites).
 *
 * - A transfer (pic_bus_transfer), under the PIC's lock: once the bus is
 *   closed it is refused with -ESHUTDOWN and nothing is sent. Otherwise the
 *   output writes its frames carry are taken (pic_outputs_take) before it
 *   goes out, whatever its result: a write that failed part way may have
 *   landed, and what a recovery writes again is the last value sent.
 * - The close (pic_bus_close): under one hold of the lock, the pre-close
 *   op if one is given, then the flag, set whatever the op answered; and
 *   the shutdown's order (pic_close): the sampler stopped, the bus closed,
 *   the LED queue flushed, so the reset that follows cannot cut a transfer.
 * - The resync (pic_resync): every byte it sends it builds itself, zero, in
 *   the buffer it is handed, whatever that buffer held; a zero byte is a
 *   read of register 0 in any phase. The phase read, the padding, then the
 *   ID in step; every transfer goes through pic_bus_transfer.
 * - The ID (pic_bus_id): the PIC's ID word, latched once, by the probe's
 *   own read (pic_bus_id_latch) or, when that read is out of step, by the
 *   resync that brings the PIC back; every later reply and resync counts
 *   only with that word (pic_frame.h).
 * - Recovery (pic_bus_recover): under one hold of the lock, the resync and
 *   then, only once the ID reads, every output written again; a PIC still
 *   out of step gets no write. A resync that sent padding is counted.
 * - The driver touches the bus's state only through these functions
 *   (pic_bus_init, pic_bus_outputs, pic_bus_resyncs among them).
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
#ifndef KERNEL_SRC_PIC_BUS_H_
#define KERNEL_SRC_PIC_BUS_H_

#include "portable.h"
#include "pic_frame.h"
#include "uapi/glowforge.h"

/** The bus's state. Under the PIC's lock. */
struct pic_bus {
  /** Set at shutdown: every transfer after it is refused. */
  int closed;
  /** The value last sent to each output register, from
   *  PIC_FIRST_OUTPUT_REGISTER up, which a recovery writes again. */
  pic_value outputs[PIC_NUM_OUTPUT_REGISTERS];
  /** Resyncs that brought the PIC back in step with padding bytes. */
  unsigned int resyncs;
  /** The PIC's ID word, latched once (pic_bus_id_latch, pic_resync); 0
   *  until then, when no reply counts. */
  pic_value id;
};

/** The kernel's side; ctx is the caller's own. */
struct pic_bus_ops {
  /** The PIC's lock. */
  void (*lock)(void *ctx);
  void (*unlock)(void *ctx);
  /** One SPI transfer, under the lock: @len bytes of @tx out, the reply
   *  into @rx (NULL: not kept); 0, or a negative errno. Reached only
   *  through pic_bus_transfer. */
  int (*xfer)(void *ctx, const void *tx, void *rx, size_t len);
  /** Under the lock: every output written again with the value last sent
   *  (the bus's outputs), through pic_bus_transfer; 0, or a negative
   *  errno. */
  int (*restore)(void *ctx);
  /** Optional (NULL: none). Run by the close under the lock, before the
   *  flag, so what it writes goes out in the same hold of the lock as the
   *  close and nothing lands between them; 0, or a negative errno. The
   *  flag is set whatever it answers. */
  int (*pre_close)(void *ctx);
};

/** The bus as the probe leaves it, before the device is visible: open, no
 *  resync, and the outputs @frames (@len bytes, the probe's writes) carry;
 *  every other output 0. */
static inline void pic_bus_init(struct pic_bus *b, const void *frames, size_t len)
{
  memset(b, 0, sizeof(*b));
  pic_outputs_take(b->outputs, frames, len);
}

/** Under the lock: the outputs last sent, copied into @values
 *  (PIC_NUM_OUTPUT_REGISTERS of them, in register order). */
static inline void pic_bus_outputs(const struct pic_bus *b, pic_value *values)
{
  memcpy(values, b->outputs, sizeof(b->outputs));
}

/** Under the lock: the resyncs that sent padding. */
static inline unsigned int pic_bus_resyncs(const struct pic_bus *b)
{
  return b->resyncs;
}

/** Under the lock: the latched ID word (0: none yet). */
static inline pic_value pic_bus_id(const struct pic_bus *b)
{
  return b->id;
}

/** Under the lock: the probe's read of register 0 in two frames, @first
 *  and @second, latches their word as the PIC's ID when they show one
 *  (pic_frame_id_of, no ID latched). Only once: an ID already latched
 *  stays. Returns the ID latched, 0 when there is none. */
static inline pic_value pic_bus_id_latch(struct pic_bus *b, pic_value first, pic_value second)
{
  if (b->id == 0) {
    b->id = pic_frame_id_of(first, second, 0);
  }
  return b->id;
}

/** One transfer, under the lock: -ESHUTDOWN once @b is closed, with
 *  nothing sent and nothing taken; else the output writes of @tx (@len
 *  bytes) taken, then the transfer's result. */
static inline int pic_bus_transfer(struct pic_bus *b, const struct pic_bus_ops *o, void *ctx,
                                   const void *tx, void *rx, size_t len)
{
  if (b->closed) {
    return -ESHUTDOWN;
  }
  if (tx) {
    pic_outputs_take(b->outputs, tx, len);
  }
  return o->xfer(ctx, tx, rx, len);
}

/** The bus closed, under one hold of the lock: the transfer under way, if
 *  any, has ended; the pre-close op runs, if one is given, while the bus
 *  is still open; then the flag is set, whatever the op answered, and
 *  every later transfer is refused. Returns the op's result (0 with
 *  none). */
static inline int pic_bus_close(struct pic_bus *b, const struct pic_bus_ops *o, void *ctx)
{
  int ret = 0;

  o->lock(ctx);
  if (o->pre_close) {
    ret = o->pre_close(ctx);
  }
  b->closed = 1;
  o->unlock(ctx);
  return ret;
}

/** The tries a resync makes. */
#define PIC_RESYNC_TRIES 2

/** Brings a PIC that is out of step back in step, under the lock. Every
 *  byte sent is built here, in @tx (at least PIC_PHASE_READ_BYTES, whatever
 *  it held), and is zero: a zero byte is a read of register 0 in any phase,
 *  so nothing sent is a write. A write the PIC was already part way through
 *  completes with zero bytes, so its value is at most the low byte it had
 *  already taken. A try reads PIC_PHASE_READ_BYTES zero bytes for the phase
 *  (pic_frame_phase), sends as many zero bytes as the phase, which
 *  complete the PIC's transaction, and then reads register 0 twice in step
 *  (pic_frame_single_read(PIC_REG_DUMMY)); both frames must read the ID
 *  (pic_frame_id_twice): the latched one, or with none latched yet (the
 *  probe's read was out of step) the word the phase showed, which this
 *  latches. The phase too shows only with the latched ID. A reply that shows no
 *  phase sends nothing more. Two tries cover a PIC one or two bytes out of
 *  step. The replies go to @rx (at least PIC_PHASE_READ_BYTES). Returns the
 *  padding bytes sent over every try (0: it was in step), -ENODEV after
 *  PIC_RESYNC_TRIES tries without the ID, or a transfer's error at once
 *  (-ESHUTDOWN on a closed bus). */
static inline int pic_resync(struct pic_bus *b, const struct pic_bus_ops *o, void *ctx,
                             uint8_t *tx, uint8_t *rx)
{
  int pads = 0;
  int t, s, ret;
  pic_value id;

  for (t = 0; t < PIC_RESYNC_TRIES; t++) {
    memset(tx, 0, PIC_PHASE_READ_BYTES);
    ret = pic_bus_transfer(b, o, ctx, tx, rx, PIC_PHASE_READ_BYTES);
    if (ret) {
      return ret;
    }
    s = pic_frame_phase(rx, b->id);
    if (s < 0) {
      continue;
    }
    /* the word the phase showed: the confirming read must show it too */
    id = (pic_value)(rx[s + 1] | rx[s + 2] << 8);
    if (s > 0) {
      ret = pic_bus_transfer(b, o, ctx, tx, rx, (size_t)s);
      if (ret) {
        return ret;
      }
      pads += s;
    }
    pic_frame_single_read((struct pic_transaction *)tx, PIC_REG_DUMMY);
    ret = pic_bus_transfer(b, o, ctx, tx, rx, PIC_SINGLE_READ_FRAMES * PIC_FRAME_BYTES);
    if (ret) {
      return ret;
    }
    if (pic_frame_id_twice(rx, id)) {
      b->id = id;
      return pads;
    }
  }
  return -ENODEV;
}

/** A recovery, under one hold of the lock, so no other write lands
 *  between the resync and the outputs: the resync (pic_resync, in @tx and
 *  @rx), then, only once the ID reads, every output written again (*@restored
 *  its result; 0 when none ran). A PIC the resync did not bring back gets
 *  no write: out of step, it would take bytes of the write's frames as
 *  commands. A resync that sent padding is counted. Returns the resync's
 *  result. */
static inline int pic_bus_recover(struct pic_bus *b, const struct pic_bus_ops *o, void *ctx,
                                  uint8_t *tx, uint8_t *rx, int *restored)
{
  int pads;

  *restored = 0;
  o->lock(ctx);
  pads = pic_resync(b, o, ctx, tx, rx);
  if (pads > 0) {
    b->resyncs++;
  }
  if (pads >= 0) {
    *restored = o->restore(ctx);
  }
  o->unlock(ctx);
  return pads;
}

/** The driver's steps at shutdown; ctx is its own. */
struct pic_close_ops {
  /** The sampler stopped (pic_sampler_stop_core): returns once its thread,
   *  and the transfer or resync it was making, has ended. */
  void (*stop_sampler)(void *ctx);
  /** The bus closed (pic_bus_close). */
  void (*close_bus)(void *ctx);
  /** The LED queue flushed: returns once every brightness write queued
   *  before it has run. */
  void (*flush_leds)(void *ctx);
};

/** Halt, power-off and reboot. The sampler is stopped first, so its thread
 *  never finds the bus closed and takes the PIC for lost. The bus is
 *  closed next: every later transfer is refused (the LED trigger's,
 *  every attribute's, a controller's current write), so the reset that
 *  follows cannot cut one, and a PIC that keeps its power across the reset
 *  stays in step. The driver's pre-close op writes every output zero in
 *  the close's hold of the lock (pic.c's pic_bus_op_zero: the stepper
 *  current DACs, the lid lamp, the button LEDs), so the PIC keeps its
 *  outputs at zero across the reset. The LED queue is flushed last; what
 *  it holds is refused. */
static inline void pic_close(const struct pic_close_ops *o, void *ctx)
{
  o->stop_sampler(ctx);
  o->close_bus(ctx);
  o->flush_leds(ctx);
}

#endif
