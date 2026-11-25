/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * pic_frame.h
 *
 * The PIC's SPI frames and the rule for a reply, free of kernel
 * dependencies so they build and are tested on the host.
 *
 * - A frame is three bytes: a command (the register, shifted up one, with
 *   the top bit set for a write) and a 16-bit value. The PIC answers each
 *   frame within the same frame, so the reply to frame i is the register
 *   frame i named.
 * - A read frame carries a value of zero. In step the PIC ignores a read's
 *   value bytes; out of step by a byte or two it takes one of them as its
 *   next command, and a zero byte is then a read of register 0, never a
 *   write.
 * - The PIC's ID word, register 0, is a constant of its firmware build:
 *   the high byte is 'M' (0x4d) in every build, the low byte the build's
 *   own (pic_id_acceptable). The probe latches the word it reads, in step
 *   and the same in two frames (pic_frame_id_of), and from then on a
 *   reply counts only with that word where register 0 was read: the bus
 *   master never errors on a dead or reset PIC, it reads all zeros or all
 *   ones. A single register is therefore read with register 0 in the same
 *   transfer (pic_frame_single_read), and the sampler's read of every
 *   register is judged by the same rule (pic_reply_counts).
 * - The PIC frames by counting bytes, not by chip select, and keeps its
 *   power across a warm reboot of the SoC, so a transfer the reset cuts
 *   leaves it out of step: it takes a later byte of every frame as its
 *   command. A read of zero bytes is a read of register 0 in any phase, so
 *   where the ID's two bytes land in its reply gives the phase
 *   (pic_frame_phase), and that many zero bytes more complete the PIC's
 *   transaction (pic_resync, pic_bus.h).
 * - The outputs the driver last sent: every write frame of a transfer the
 *   bus admits, to a register from PIC_FIRST_OUTPUT_REGISTER to
 *   PIC_LAST_OUTPUT_REGISTER (pic_outputs_take, from pic_bus_transfer), so
 *   they can be written again once the PIC is back.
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
#ifndef KERNEL_SRC_PIC_FRAME_H_
#define KERNEL_SRC_PIC_FRAME_H_

#include "portable.h"
#include "uapi/glowforge.h"

#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif

#define REGISTER_READ_COMMAND(reg)  ((reg)<<1)
#define REGISTER_WRITE_COMMAND(reg) (0x80|((reg)<<1))

struct pic_transaction {
  pic_command cmd;
  pic_value value;
} __attribute__((packed));

/** The frames of a single register's read: register 0, then the register. */
#define PIC_SINGLE_READ_FRAMES 2

/** A read of @reg: its value bytes zero. */
static inline void pic_frame_read(struct pic_transaction *t, enum pic_register reg)
{
  t->cmd = REGISTER_READ_COMMAND(reg);
  t->value = 0;
}

/** A write of @value to @reg. */
static inline void pic_frame_write(struct pic_transaction *t, enum pic_register reg, pic_value value)
{
  t->cmd = REGISTER_WRITE_COMMAND(reg);
  t->value = value;
}

/** @n reads, from @first up, into @tx. */
static inline void pic_frame_read_range(struct pic_transaction *tx, enum pic_register first,
                                        unsigned int n)
{
  unsigned int i;

  for (i = 0; i < n; i++) {
    pic_frame_read(&tx[i], (enum pic_register)(first + i));
  }
}

/** A single register's read, PIC_SINGLE_READ_FRAMES frames: register 0
 *  (the PIC's ID word), then @reg. */
static inline void pic_frame_single_read(struct pic_transaction *tx, enum pic_register reg)
{
  pic_frame_read(&tx[0], PIC_REG_DUMMY);
  pic_frame_read(&tx[1], reg);
}

/** A verified write of @n registers from @first up: the @n writes of
 *  @values, then a read of each, 2 @n frames. */
static inline void pic_frame_verified_write(struct pic_transaction *tx, enum pic_register first,
                                            const pic_value *values, unsigned int n)
{
  unsigned int i;

  for (i = 0; i < n; i++) {
    pic_frame_write(&tx[i], (enum pic_register)(first + i), values[i]);
  }
  pic_frame_read_range(&tx[n], first, n);
}

/** The ID word's high byte in every firmware build: 'M'. */
#define PIC_ID_HIGH_BYTE 0x4d

/** Whether @w can be a PIC's ID word: the high byte PIC_ID_HIGH_BYTE, and
 *  a low byte that is neither 0x00 nor PIC_ID_HIGH_BYTE. A PIC one byte out
 *  of step answers a read of register 0 with the filler byte (0x00) where
 *  the low byte belongs and the low byte where the high byte belongs, so a
 *  low byte of 0x00 would let a build whose low byte is 0x4d pass out of
 *  step; and a low byte of 0x4d would let the phase search
 *  (pic_frame_phase) match two phases. */
static inline int pic_id_acceptable(pic_value w)
{
  const unsigned int lo = w & 0xff;

  return (w >> 8) == PIC_ID_HIGH_BYTE && lo != 0x00 && lo != PIC_ID_HIGH_BYTE;
}

/** The ID word two reads of register 0 show, @a and @b: the word when both
 *  are the same acceptable word (pic_id_acceptable) and, once an ID is
 *  latched (@id not 0), that word; else 0. */
static inline pic_value pic_frame_id_of(pic_value a, pic_value b, pic_value id)
{
  if (a != b || !pic_id_acceptable(a) || (id != 0 && a != id)) {
    return 0;
  }
  return a;
}

/** Whether a reply counts: @id_word is what register 0 read, @id the ID the
 *  probe latched (0: none yet, and no reply counts). */
static inline int pic_reply_counts(pic_value id_word, pic_value id)
{
  return id != 0 && id_word == id;
}

/** A single register's read as its caller gets it, from the reply @rx to
 *  pic_frame_single_read's frames, the transfer's result @status and the
 *  latched ID @id: the transfer's error as it is, -EIO when register 0 did
 *  not read that ID, else the register's value. */
static inline int pic_single_read_result(const struct pic_transaction *rx, int status, pic_value id)
{
  if (status != 0) {
    return status;
  }
  if (!pic_reply_counts(rx[0].value, id)) {
    return -EIO;
  }
  return rx[1].value;
}

/** The bytes of one frame. */
#define PIC_FRAME_BYTES 3

/** A read of this many zero bytes shows the PIC's phase (pic_frame_phase):
 *  three of its transactions, two of them whole in any phase. */
#define PIC_PHASE_READ_BYTES (3 * PIC_FRAME_BYTES)

/** The PIC's phase from its reply @rx to PIC_PHASE_READ_BYTES zero bytes:
 *  the byte of the transfer its transactions start at, 0 in step, 1 or 2
 *  when it takes that byte as its command; -1 when no phase shows. Each
 *  zero byte it takes as a command reads register 0, whose reply, the ID
 *  word's low byte then its high byte, comes back on the next two bytes,
 *  so a phase shows only where two whole replies of one ID land
 *  (pic_frame_id_of: an acceptable word, and the latched @id once there is
 *  one). Two phases cannot both show: the high byte is never a low byte
 *  (pic_id_acceptable), and each would need one byte to be both. */
static inline int pic_frame_phase(const uint8_t *rx, pic_value id)
{
  int s;

  for (s = 0; s < PIC_FRAME_BYTES; s++) {
    if (pic_frame_id_of((pic_value)(rx[s + 1] | rx[s + 2] << 8),
                        (pic_value)(rx[s + 1 + PIC_FRAME_BYTES] | rx[s + 2 + PIC_FRAME_BYTES] << 8), id)) {
      return s;
    }
  }
  return -1;
}

/** The ID word both frames of @rx, a reply to the zero bytes of
 *  pic_frame_single_read(PIC_REG_DUMMY), read, as bytes (pic_frame_id_of
 *  with the latched @id); 0 when they do not. */
static inline pic_value pic_frame_id_twice(const uint8_t *rx, pic_value id)
{
  return pic_frame_id_of((pic_value)(rx[1] | rx[2] << 8), (pic_value)(rx[4] | rx[5] << 8), id);
}

/** The output registers' values @tx (@len bytes, whole frames) sent: every
 *  write frame to a register from PIC_FIRST_OUTPUT_REGISTER to
 *  PIC_LAST_OUTPUT_REGISTER, taken into @outputs (PIC_NUM_OUTPUT_REGISTERS
 *  values, in register order). Reads, writes to other registers and a
 *  length that is not whole frames take nothing. */
static inline void pic_outputs_take(pic_value *outputs, const void *tx, size_t len)
{
  const uint8_t *b = tx;
  size_t i;

  if (len % PIC_FRAME_BYTES != 0) {
    return;
  }
  for (i = 0; i < len; i += PIC_FRAME_BYTES) {
    unsigned int reg = (b[i] & 0x7f) >> 1;

    if ((b[i] & 0x80) && reg >= PIC_FIRST_OUTPUT_REGISTER && reg <= PIC_LAST_OUTPUT_REGISTER) {
      outputs[reg - PIC_FIRST_OUTPUT_REGISTER] = (pic_value)(b[i + 1] | b[i + 2] << 8);
    }
  }
}

#endif
