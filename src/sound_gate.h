/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * sound_gate.h
 *
 * The rules of the speaker's sound, kernel-independent so the host tests
 * run them (tests/sound_test.c).
 *
 * The gate: a sound and a run never play together. The gate lives in the
 * pulse engine's data, under the engine's status_lock, the lock a run
 * commits under. A sound starts only while no run plays and no run start
 * holds the claim, and its start happens inside that hold, so no run can
 * commit between the answer and the first sample. A run's commit silences
 * a playing sound before the engine's timer starts: a run never waits for
 * a sound.
 *
 * The feed: what goes into the PWM's sample FIFO, a slot at a time. A
 * sound opens with a lead of mid-level samples while the amplifier is off,
 * so the output's coupling settles unheard; the amplifier comes on when
 * the lead is spent, and the queue's samples follow.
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
#ifndef KERNEL_SRC_SOUND_GATE_H_
#define KERNEL_SRC_SOUND_GATE_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#endif

/** What the gate asks of the sound. Each runs under the engine's
 *  status_lock, in atomic context. */
struct sound_gate_ops {
  /** The sound's hardware starts. */
  void (*start)(void *ctx);
  /** A run starts: the sound's hardware stops and what is queued is
   *  dropped. */
  void (*silence)(void *ctx);
  /** The sound's own end. With @cut, the same as silence. Without, the
   *  hardware stops only if nothing more was queued since the end was
   *  asked: true if it stopped, false if the sound plays on. */
  bool (*finish)(void *ctx, bool cut);
};

/** The gate, in the engine's data under status_lock. */
struct sound_gate {
  bool playing;
  const struct sound_gate_ops *ops;
  void *ctx;
};

/**
 * A sound's start: -EBUSY while a run plays (@running) or a run start
 * holds the claim (@claimed), with nothing started; 0 with the sound's
 * hardware started and the gate marked. A sound already playing is
 * answered 0 and left as it is.
 */
static inline int sound_gate_start(struct sound_gate *g, bool running, bool claimed,
                                   const struct sound_gate_ops *ops, void *ctx)
{
  if (running || claimed) {
    return -EBUSY;
  }
  if (!g->playing) {
    g->ops = ops;
    g->ctx = ctx;
    g->playing = true;
    ops->start(ctx);
  }
  return 0;
}

/** A run's commit, and the engine's removal: a playing sound is silenced
 *  here, before the caller goes on. */
static inline void sound_gate_motion(struct sound_gate *g)
{
  if (g->playing) {
    g->playing = false;
    g->ops->silence(g->ctx);
  }
}

/** The sound's own end, asked by the sound @ctx: the gate opens when the
 *  sound says its hardware stopped. A sound the gate does not hold (a run
 *  silenced it first) is left alone. */
static inline void sound_gate_end(struct sound_gate *g, void *ctx, bool cut)
{
  if (g->playing && g->ctx == ctx && g->ops->finish(ctx, cut)) {
    g->playing = false;
  }
}


/** The PWM's sample FIFO holds four. */
#define SOUND_FIFO_DEPTH        4
/** The period in counter ticks: a sample is 8 bits, 0 the output low for
 *  the whole period and 255 high for 255 ticks of 256. The period register
 *  holds the count less two. */
#define SOUND_PERIOD_TICKS      256
#define SOUND_PERIOD_REG        (SOUND_PERIOD_TICKS - 2)
/** Periods each sample plays for (the control register's highest repeat). */
#define SOUND_REPEAT            8
/** The level of silence: half scale. */
#define SOUND_MID               128
/** The clock divider: its range, and the one a load starts with. */
#define SOUND_PRESCALE_MIN      1
#define SOUND_PRESCALE_MAX      4
#define SOUND_PRESCALE_DEFAULT  2
/** The lead, milliseconds: its ceiling, and the one a load starts with. */
#define SOUND_LEAD_MS_MAX       500
#define SOUND_LEAD_MS_DEFAULT   50
/** The settle, milliseconds: its ceiling, and the one a load starts with. */
#define SOUND_SETTLE_MS_MAX     500
#define SOUND_SETTLE_MS_DEFAULT 150

/** Samples a second the PWM plays, from its clock and the divider. */
static inline unsigned int sound_rate_hz(unsigned long clk_hz, unsigned int prescale)
{
  return (unsigned int)(clk_hz / ((unsigned long)prescale * SOUND_PERIOD_TICKS * SOUND_REPEAT));
}

/** Samples in @ms at @rate_hz. */
static inline unsigned int sound_ms_samples(unsigned int rate_hz, unsigned int ms)
{
  /* In two parts: no 64-bit division, which 32-bit ARM makes as a call. */
  return rate_hz / 1000 * ms + rate_hz % 1000 * ms / 1000;
}

/** Free slots in the FIFO, from the status register's low three bits (the
 *  count it holds; a count above the depth reads as full). */
static inline unsigned int sound_fifo_room(uint32_t status)
{
  unsigned int held = status & 0x7;
  return held >= SOUND_FIFO_DEPTH ? 0 : SOUND_FIFO_DEPTH - held;
}

/** What the feed takes from the driver. */
struct sound_feed_ops {
  /** The queue's next sample: false when the queue is empty. */
  bool (*take)(void *ctx, uint8_t *sample);
  /** A sample into the FIFO. */
  void (*put)(void *ctx, uint8_t sample);
  /** The amplifier on. */
  void (*amp_on)(void *ctx);
};

/** A sound's feed: the lead and the settle still owed, and whether the
 *  amplifier is on. */
struct sound_feed {
  unsigned int lead_left;
  unsigned int settle_left;
  bool amp;
};

/** At a sound's start. */
static inline void sound_feed_init(struct sound_feed *f, unsigned int lead_samples,
                                   unsigned int settle_samples)
{
  f->lead_left = lead_samples;
  f->settle_left = settle_samples;
  f->amp = false;
}

/**
 * Fills up to @room FIFO slots: lead samples while the lead is owed, then
 * the amplifier on, once, then settle samples while the settle is owed (the
 * amplifier passes no sound for a moment after its enable), then the
 * queue's samples. Lead and settle samples are silence. Returns false when
 * the queue ran empty before the slots were full (nothing is put for an
 * empty queue: the PWM holds its last sample), true otherwise.
 */
static inline bool sound_feed(struct sound_feed *f, const struct sound_feed_ops *ops,
                              void *ctx, unsigned int room)
{
  while (room--) {
    uint8_t sample = SOUND_MID;
    if (f->lead_left) {
      f->lead_left--;
    } else {
      if (!f->amp) {
        f->amp = true;
        ops->amp_on(ctx);
      }
      if (f->settle_left) {
        f->settle_left--;
      } else if (!ops->take(ctx, &sample)) {
        return false;
      }
    }
    ops->put(ctx, sample);
  }
  return true;
}

#endif
