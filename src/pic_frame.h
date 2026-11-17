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
 * - A reply counts only with the PIC's ID word where register 0 was read:
 *   the bus master never errors on a dead or reset PIC, it reads all zeros
 *   or all ones. A single register is therefore read with register 0 in
 *   the same transfer (pic_frame_single_read), and the sampler's read of
 *   every register is judged by the same rule (pic_reply_counts).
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

/** Whether a reply counts: @id_word is what register 0 read. */
static inline int pic_reply_counts(pic_value id_word)
{
  return id_word == PIC_MAGIC_NUMBER;
}

/** A single register's read as its caller gets it, from the reply @rx to
 *  pic_frame_single_read's frames and the transfer's result @status: the
 *  transfer's error as it is, -EIO when register 0 did not read the PIC's
 *  ID, else the register's value. */
static inline int pic_single_read_result(const struct pic_transaction *rx, int status)
{
  if (status != 0) {
    return status;
  }
  if (!pic_reply_counts(rx[0].value)) {
    return -EIO;
  }
  return rx[1].value;
}

#endif
