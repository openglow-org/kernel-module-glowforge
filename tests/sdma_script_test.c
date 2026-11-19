// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * sdma_script_test.c
 *
 * Host-side test of the SDMA step-streaming script (asm/sdma.asm), run as
 * assembled: the tests' Makefile assembles the script with the module's own
 * assembler, and this file plays the words on a model of the SDMA core with
 * the host as the second processor. The host side does what the driver does
 * at a run start (scratch5 to scratch7, the laser inhibit word and the
 * mailbox, with the script yielded) and at a stop (no more timer events,
 * the script left where it yielded); the core runs the script one timer
 * event at a time and records every GPIO word it writes and every PWM duty.
 *
 * The cases pin:
 *
 *   - every GPIO word the script writes while a byte plays carries that
 *     byte's own laser state (FIRE and LASER_ON_HEAD set only for a FIRE
 *     byte played forward with no inhibit standing), across stops on a lit
 *     byte and the backward runs, resumes and plain runs that follow them;
 *     no word carries a stopped run's laser bits into the next run;
 *   - a power byte at a run's first tick is applied, whatever the stopped
 *     run's last tick did (two power bytes in a row there included);
 *   - a backward run plays, inverted, exactly the bytes the forward run
 *     played, newest first, never the unplayed byte at the head, across the
 *     ring's start on a ring a live feed has wrapped, down to and including
 *     the byte at the module's dead stop (cnc_backtrack_span), and never a
 *     slot behind the job's first byte; the next forward run plays on from
 *     the head it leaves, which never reads as empty;
 *   - over a stream with a power byte before every step byte, a backward
 *     run asked for the longest run the module allows stops inside its
 *     history after the deceleration and two intervals of latency
 *     (cnc_backtrack_decel_steps counts two bytes a tick).
 *
 * The model covers the instructions the script uses. An instruction or a
 * functional-unit access it does not model, or a branch on a flag no
 * instruction set, fails the test rather than guessing.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "cnc_backtrack.h"
#include "cnc_sdma_pins.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const uint32_t script_words[] = {
#include "sdma.asm.h"
};
#define N_INSN (2u * (sizeof(script_words) / sizeof(script_words[0])))

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* ------------------------------------------------------------ the model */

/* Addresses as the driver hands them to the script (arbitrary but distinct). */
#define GPIO_ADDR    0x020a0000u
#define PWMSAR_ADDR  0x02080010u
#define EPIT_SR_ADDR 0x020d0004u
#define MAILBOX_ADDR 0x10000000u
#define FIFO_PHYS    0x20000000u
#define RING_SIZE    256u            /* a power of two; the mask is size - 1 */
#define CTX          0x400u          /* the channel context, a word address */
#define MEM_WORDS    0x800u

/* Context words the script reads and writes, by offset from r7. */
#define W_MOTOR_LOCK 18
#define W_INHIBIT    20
#define W_MAILBOX    21
#define W_X          24              /* scratch0: the X step counter */
#define W_Z          26              /* scratch2: the Z step counter */
#define W_HEAD       28              /* scratch4 */
#define W_TAIL       29              /* scratch5 */
#define W_DIR        30              /* scratch6 */
#define W_WAYPOINT   31              /* scratch7 */

/* The script's bits are the module's table (cnc_sdma_pins.h), which the
 * probe checks the device tree against: every check below reads them. */
#define LASER_BITS   ((1u << CNC_SDMA_BIT_LASER_ON) | (1u << CNC_SDMA_BIT_LASER_ON_HEAD))

/* The pulse byte: bit 7 a power level, else bit 4 FIRE, bit 0 X step, bit 1
 * X direction (set: the counter counts down). */
#define FIRE_X       0x11u
#define DARK_X       0x01u
#define DARK_X_BACK  0x03u
#define POWER(d)     (0x80u | (d))

enum flag { T_FALSE, T_TRUE, T_UNSET };

struct gpio_write {
  uint32_t word;
  bool lit_expected;
};

struct core {
  uint16_t insn[N_INSN];
  unsigned pc;
  uint32_t r[8];
  enum flag t;
  uint32_t mda, msa, pda;
  uint32_t mem[MEM_WORDS];
  uint8_t ring[RING_SIZE];
  uint32_t mailbox;
  unsigned notifies;
  /* What the script wrote. */
  struct gpio_write writes[4096];
  unsigned n_writes;
  int duties[256];
  unsigned n_duties;
  /* The byte being played: set at each FIFO read, cleared at each event. */
  bool have_byte;
  uint8_t byte;
  bool fault;
};

static void model_fail(struct core *c, const char *what)
{
  if (!c->fault) {
    fprintf(stderr, "FAIL model: %s at pc %u (0x%04x)\n", what, c->pc,
            c->pc < N_INSN ? c->insn[c->pc] : 0u);
    failures++;
  }
  c->fault = true;
}

/* What a GPIO word written now should carry: the byte's own laser state. */
static bool lit_expected(const struct core *c)
{
  bool forward = !(c->mem[CTX + W_DIR] & 0x80000000u);
  bool inhibited = (c->mem[CTX + W_INHIBIT] & LASER_BITS) != 0;
  return c->have_byte && !(c->byte & 0x80u) && (c->byte & 0x10u) && forward && !inhibited;
}

static void unit_store(struct core *c, uint32_t v, unsigned u)
{
  switch (u) {
    case 0x2b:                                   /* MD|SZ32|FL: burst write */
      if (c->mda == GPIO_ADDR) {
        if (c->n_writes < sizeof(c->writes) / sizeof(c->writes[0])) {
          c->writes[c->n_writes].word = v;
          c->writes[c->n_writes].lit_expected = lit_expected(c);
          c->n_writes++;
        }
      } else if (c->mda == MAILBOX_ADDR) {
        c->mailbox = v;
      } else {
        model_fail(c, "burst write to an unknown destination");
      }
      break;
    case 0x14: c->mda = v; break;                /* MDA, frozen */
    case 0x10: c->msa = v; break;                /* MSA, frozen */
    case 0xd3: c->pda = v; break;                /* PDA|SZ32|F */
    case 0xc8:                                   /* PD write */
      if (c->pda == PWMSAR_ADDR) {
        if (c->n_duties < sizeof(c->duties) / sizeof(c->duties[0])) {
          c->duties[c->n_duties++] = (int)v;
        }
      } else if (c->pda != EPIT_SR_ADDR) {
        model_fail(c, "peripheral write to an unknown destination");
      }
      break;
    default:
      model_fail(c, "unmodeled stf unit");
  }
}

static uint32_t unit_load(struct core *c, unsigned u)
{
  switch (u) {
    case 0x09: {                                 /* MD|SZ8: read a ring byte */
      uint32_t off = c->msa - FIFO_PHYS;
      if (off >= RING_SIZE) {
        model_fail(c, "ring read outside the ring");
        return 0;
      }
      c->have_byte = true;
      c->byte = c->ring[off];
      return c->byte;
    }
    case 0x04: return c->mda;                    /* MDA */
    case 0xd0: return c->pda;                    /* PDA */
    default:
      model_fail(c, "unmodeled ldf unit");
      return 0;
  }
}

static uint32_t *mem_at(struct core *c, uint32_t addr)
{
  if (addr >= MEM_WORDS) {
    model_fail(c, "data memory access out of range");
    return &c->mem[0];
  }
  return &c->mem[addr];
}

static bool take_branch(struct core *c, bool want)
{
  if (c->t == T_UNSET) {
    model_fail(c, "branch on a flag no instruction set");
    return false;
  }
  return (c->t == T_TRUE) == want;
}

/* Runs until the script yields (done) or the model fails. */
static void run_to_yield(struct core *c)
{
  unsigned budget = 100000;

  while (!c->fault && budget--) {
    uint16_t w;
    unsigned ra, rb;
    uint32_t imm;

    if (c->pc >= N_INSN) {
      model_fail(c, "pc past the script");
      return;
    }
    w = c->insn[c->pc];
    ra = (w >> 8) & 7u;
    rb = w & 7u;
    imm = w & 0xffu;

    if ((w & 0xf8ffu) == 0x0000u) {              /* done */
      c->pc++;
      return;
    }
    if ((w & 0xf8ffu) == 0x0001u) {              /* notify */
      c->notifies++;
      c->pc++;
      continue;
    }
    if ((w & 0xf8e0u) == 0x0020u) { c->r[ra] &= ~(1u << (w & 31u)); c->pc++; continue; }  /* bclri */
    if ((w & 0xf8e0u) == 0x0040u) { c->r[ra] |= (1u << (w & 31u)); c->pc++; continue; }   /* bseti */
    if ((w & 0xf8e0u) == 0x0060u) {              /* btsti */
      c->t = ((c->r[ra] >> (w & 31u)) & 1u) ? T_TRUE : T_FALSE;
      c->pc++;
      continue;
    }
    switch (w & 0xf8f8u) {
      case 0x0088: c->r[ra] = c->r[rb]; c->pc++; continue;                      /* mov */
      case 0x0098: c->r[ra] += c->r[rb]; c->t = T_UNSET; c->pc++; continue;      /* add */
      case 0x00b0: c->r[ra] &= ~c->r[rb]; c->t = T_UNSET; c->pc++; continue;     /* andn */
      case 0x00b8: c->r[ra] &= c->r[rb]; c->t = T_UNSET; c->pc++; continue;      /* and */
      case 0x00c8: c->t = (c->r[ra] == c->r[rb]) ? T_TRUE : T_FALSE; c->pc++; continue; /* cmpeq */
      default: break;
    }
    switch (w & 0xf800u) {
      case 0x0800: c->r[ra] = imm; c->pc++; continue;                           /* ldi */
      case 0x1000: c->r[ra] ^= imm; c->t = T_UNSET; c->pc++; continue;          /* xori */
      case 0x1800: c->r[ra] += imm; c->t = T_UNSET; c->pc++; continue;          /* addi */
      case 0x2000:                                                              /* subi */
        c->r[ra] -= imm;
        c->t = (c->r[ra] == 0) ? T_TRUE : T_FALSE;
        c->pc++;
        continue;
      case 0x3800: c->r[ra] &= imm; c->t = T_UNSET; c->pc++; continue;          /* andi */
      case 0x4800: c->t = (c->r[ra] == imm) ? T_TRUE : T_FALSE; c->pc++; continue; /* cmpeqi */
      case 0x5000: c->r[ra] = *mem_at(c, c->r[rb] + ((w >> 3) & 31u)); c->pc++; continue; /* ld */
      case 0x5800: *mem_at(c, c->r[rb] + ((w >> 3) & 31u)) = c->r[ra]; c->pc++; continue; /* st */
      case 0x6000: c->r[ra] = unit_load(c, imm); c->pc++; continue;             /* ldf */
      case 0x6800: unit_store(c, c->r[ra], imm); c->pc++; continue;            /* stf */
      default: break;
    }
    if ((w & 0xfc00u) == 0x7800u) {              /* loop n, f: the body r0 times */
      unsigned n = w & 0xffu;
      unsigned body = c->pc + 1u;
      uint32_t count = c->r[0];
      for (unsigned i = body; i < body + n; i++) {
        if ((c->insn[i] & 0xf8f8u) != 0x0088u) {
          model_fail(c, "loop body other than mov");
          return;
        }
      }
      (void)count;                               /* mov r1, r1 bodies change nothing */
      c->r[0] = 0;
      c->t = T_TRUE;                             /* the core sets T once r0 reaches 0 */
      c->pc = body + n;
      continue;
    }
    if ((w & 0xfe00u) == 0x7c00u) {              /* bf / bt */
      bool want = (w & 0x0100u) != 0;
      int8_t disp = (int8_t)(w & 0xffu);
      if (take_branch(c, want)) {
        c->pc = (unsigned)((int)c->pc + 1 + disp);
      } else {
        c->pc++;
      }
      continue;
    }
    model_fail(c, "unmodeled instruction");
    return;
  }
  if (!c->fault) {
    model_fail(c, "no yield within the budget");
  }
}

/* The driver's probe: load the script, the initial context, and let the
 * script run its first, empty iteration. */
static void probe(struct core *c)
{
  memset(c, 0, sizeof(*c));
  for (unsigned i = 0; i < N_INSN; i++) {
    uint32_t word = script_words[i / 2u];
    c->insn[i] = (i % 2u == 0u) ? (uint16_t)(word >> 16) : (uint16_t)(word & 0xffffu);
  }
  c->r[4] = RING_SIZE - 1u;
  c->r[5] = PWMSAR_ADDR;
  c->r[6] = FIFO_PHYS;
  c->r[7] = CTX;
  c->pda = EPIT_SR_ADDR;
  c->mda = GPIO_ADDR;
  c->mem[CTX + W_MAILBOX] = MAILBOX_ADDR;
  c->mem[CTX + W_DIR] = 1u;
  c->t = T_UNSET;
  run_to_yield(c);
}

/* The host enqueues bytes at the tail. */
static void enqueue(struct core *c, uint32_t *in, const uint8_t *bytes, unsigned n)
{
  for (unsigned i = 0; i < n; i++) {
    c->ring[(*in)++ & (RING_SIZE - 1u)] = bytes[i];
  }
}

/* The driver's run start (cnc_run_with_options): the script is yielded. */
static void start_run(struct core *c, uint32_t tail, bool backward, uint32_t waypoint,
                      bool inhibit)
{
  c->mem[CTX + W_TAIL] = tail;
  c->mem[CTX + W_DIR] = backward ? 0xffffffffu : 1u;
  c->mem[CTX + W_WAYPOINT] = waypoint;
  c->mem[CTX + W_INHIBIT] = inhibit ? LASER_BITS : 0u;
  c->mailbox = 0;
}

/* Timer events while the EPIT runs. A stop is simply no more of them. */
static void ticks(struct core *c, unsigned n)
{
  while (n-- && !c->fault) {
    c->have_byte = false;
    run_to_yield(c);
  }
}

/* Every word written so far carries the byte's own laser state. */
static unsigned count_wrong_words(const struct core *c, unsigned from)
{
  unsigned wrong = 0;
  for (unsigned i = from; i < c->n_writes; i++) {
    bool lit = (c->writes[i].word & LASER_BITS) == LASER_BITS;
    bool dark = (c->writes[i].word & LASER_BITS) == 0u;
    if (c->writes[i].lit_expected ? !lit : !dark) {
      wrong++;
    }
  }
  return wrong;
}

/* ------------------------------------------------------------ the cases */

static struct core core;

/*
 * A lit stretch stopped mid-way, then each way a run starts after it: a
 * backward retrace (a pause), a resume with its laser-off lead (after a
 * refused retrace, nothing in between), and a plain run whose first byte
 * is dark (a stop mid-cut, then the next job). Each run starts on the word
 * the lit stop left, and each of its words must carry only its own byte's
 * laser state: dark backward, dark inside the lead, lit from the byte after
 * the waypoint, dark for a dark byte.
 */
static void test_every_word_carries_its_own_bytes_laser_state(void)
{
  struct core *c = &core;
  uint8_t prog[96];
  uint32_t in = 0;
  unsigned i;

  probe(c);
  prog[0] = POWER(40);
  for (i = 1; i < 41; i++) { prog[i] = FIRE_X; }     /* lit */
  for (; i < 61; i++) { prog[i] = DARK_X; }          /* a dark stretch */
  for (; i < 96; i++) { prog[i] = FIRE_X; }          /* lit again */
  enqueue(c, &in, prog, sizeof(prog));

  /* A lit stretch, stopped on a lit byte. */
  start_run(c, in, false, 0, false);
  ticks(c, 20);
  CHECK(c->n_writes > 0);
  CHECK((c->writes[c->n_writes - 1].word & LASER_BITS) == LASER_BITS);

  /* A resume straight away (a refused retrace): its lead is dark. */
  start_run(c, in, false, 5, true);
  ticks(c, 3);                                       /* stopped inside the lead */

  /* A lit stop again, then the pause's backward retrace from it. */
  start_run(c, in, false, 0, false);
  ticks(c, 4);
  start_run(c, 0 /* the dead stop: the program's start */, true, 6, false);
  ticks(c, 6);

  /* The resume: dark for its 6-byte lead, lit from the byte after. */
  start_run(c, in, false, 6, true);
  ticks(c, 10);
  CHECK(c->notifies == 2);                           /* both waypoints were reached */
  CHECK(c->mem[CTX + W_INHIBIT] == 0u);              /* the lead is over */

  /* On to the last lit byte before the dark stretch, stopped there; a plain
   * run whose first byte is dark writes it dark. */
  ticks(c, 9);
  CHECK((c->writes[c->n_writes - 1].word & LASER_BITS) == LASER_BITS);
  start_run(c, in, false, 0, false);
  ticks(c, 12);

  /* Played to the end of the data: end of data writes the lines low. */
  ticks(c, 60);
  CHECK(c->mailbox == 1);
  CHECK((c->writes[c->n_writes - 1].word & LASER_BITS) == 0u);

  CHECK(!c->fault);
  CHECK(count_wrong_words(c, 0) == 0);
}

/*
 * The stopped run's last tick played two power bytes in a row (the second
 * one is dropped, as the script drops a second power level in one tick).
 * The next run's first tick starts on a power byte: it is applied before
 * the FIRE byte after it plays.
 */
static void test_a_runs_first_power_byte_is_applied_after_a_stop(void)
{
  struct core *c = &core;
  const uint8_t first[] = { POWER(10), POWER(11) };
  const uint8_t second[] = { POWER(77), FIRE_X, FIRE_X };
  uint32_t in = 0;

  probe(c);
  enqueue(c, &in, first, sizeof(first));
  start_run(c, in, false, 0, false);
  ticks(c, 1);                                       /* 10 applied, 11 dropped */
  CHECK(c->n_duties == 1 && c->duties[0] == 10);

  /* The next run's bytes, and the run. */
  enqueue(c, &in, second, sizeof(second));
  start_run(c, in, false, 0, false);
  ticks(c, 2);

  /* 77 applied in the run's first tick, so its FIRE bytes play at 77. */
  CHECK(c->n_duties == 2 && c->duties[1] == 77);
  CHECK(c->n_writes > 0 && (c->writes[0].word & LASER_BITS) == LASER_BITS);
  CHECK(!c->fault);
}

/* A byte of the patterned stream: an X step forward (DARK_X), back
 * (DARK_X_BACK) or none (0x00), from a fixed LCG, so that the step counter
 * after a run tells exactly which bytes it played. */
static uint8_t pattern_byte(uint32_t i)
{
  switch (((i * 1103515245u + 12345u) >> 16) % 3u) {
    case 0: return DARK_X;
    case 1: return DARK_X_BACK;
    default: return 0x00u;
  }
}

/* The net X step of bytes [from, to). */
static int32_t net_x(const uint8_t *bytes, uint32_t from, uint32_t to)
{
  int32_t x = 0;
  for (uint32_t i = from; i < to; i++) {
    if (bytes[i] & 0x01u) {
      x += (bytes[i] & 0x02u) ? -1 : 1;
    }
  }
  return x;
}

/*
 * A live feed that has wrapped the ring (300 bytes through 256), its head at
 * 290. A backward run of 60 bytes crosses the ring's start and plays exactly
 * bytes 289 down to 230, never the unplayed byte at the head. On from there
 * it plays down to and including the byte at the module's dead stop
 * (cnc_backtrack_span) and stops on it. The forward run after it plays
 * everything from there to the write index: the counter ends at the whole
 * stream's net, and the head never masked to the tail.
 */
static void test_a_backward_run_retraces_the_bytes_played_across_the_ring_start(void)
{
  struct core *c = &core;
  uint8_t bytes[300];
  uint32_t in = 0, dead;
  int32_t x;

  for (uint32_t i = 0; i < sizeof(bytes); i++) {
    bytes[i] = pattern_byte(i);
  }
  probe(c);
  enqueue(c, &in, bytes, 200);
  start_run(c, in, false, 0, false);
  ticks(c, 200);
  enqueue(c, &in, bytes + 200, 100);                 /* 300 bytes: wrapped */
  start_run(c, in, false, 0, false);
  ticks(c, 90);
  x = net_x(bytes, 0, 290);
  CHECK(c->mem[CTX + W_HEAD] == 290u && (int32_t)c->mem[CTX + W_X] == x);

  /* Every byte enqueued is this job's, so the total is the write index. */
  dead = in - cnc_backtrack_span(RING_SIZE, in);
  start_run(c, dead, true, 0, false);
  ticks(c, 60);
  CHECK(c->mem[CTX + W_HEAD] == 230u);
  CHECK((int32_t)c->mem[CTX + W_X] == x - net_x(bytes, 230, 290));
  ticks(c, 300);                                     /* to the dead stop, then parked */
  CHECK(c->mem[CTX + W_HEAD] == dead);
  CHECK((int32_t)c->mem[CTX + W_X] == x - net_x(bytes, dead, 290));

  start_run(c, in, false, 0, false);
  ticks(c, 1u + (in - dead));                        /* the restart's empty tick, then the ring */
  CHECK(c->mem[CTX + W_HEAD] == in);
  CHECK((int32_t)c->mem[CTX + W_X] == net_x(bytes, 0, 300));
  CHECK(!c->fault);
}

/*
 * A preloaded job, the ring's other slots never written (0x7f there: every
 * step and direction bit). A backward run to the dead stop, the job's first
 * byte, plays down to and including it and reads no slot behind it: the
 * counters come back to zero, with no Z step taken from an unwritten slot.
 */
static void test_a_backward_run_to_the_job_start_reads_nothing_unwritten(void)
{
  struct core *c = &core;
  uint8_t bytes[100];
  uint32_t in = 0;

  for (uint32_t i = 0; i < sizeof(bytes); i++) {
    bytes[i] = pattern_byte(i + 7u);
  }
  probe(c);
  memset(c->ring, 0x7f, sizeof(c->ring));
  enqueue(c, &in, bytes, sizeof(bytes));
  start_run(c, in, false, 0, false);
  ticks(c, 40);
  CHECK((int32_t)c->mem[CTX + W_X] == net_x(bytes, 0, 40));

  start_run(c, in - cnc_backtrack_span(RING_SIZE, in), true, 0, false);
  ticks(c, 60);                                      /* to the dead stop, then parked */
  CHECK(c->mem[CTX + W_HEAD] == 0u);
  CHECK(c->mem[CTX + W_X] == 0u && c->mem[CTX + W_Z] == 0u);
  CHECK(!c->fault);
}

/* The module's slowest step frequency and ramp rate: a deceleration short
 * enough for the model's ring. */
#define SLOW_HZ      1000u
#define SLOW_RAMP    10000u

/* Ticks a deceleration from @freq at @ramp_rate (Hz/s) plays as the ramp
 * timer plays it (one 10 ms interval at @freq, then down by the update to
 * the 900 Hz floor, the floor's interval included), each interval counted
 * whole, and two more intervals at @freq for the waypoint's tasklet and the
 * ramp updates coming late. */
static unsigned decel_ticks(uint32_t freq, uint32_t ramp_rate)
{
  uint32_t delta = ramp_rate / 100u;
  uint32_t f = freq;
  unsigned t = 2u * ((freq + 99u) / 100u);

  for (;;) {
    t += (f + 99u) / 100u;
    if (f <= 900u) {
      return t;
    }
    f = (f > 900u + delta) ? f - delta : 900u;
  }
}

/*
 * A stream with a power byte before every step byte (no two power bytes in
 * a row). A backward run takes each power byte in the same tick as the step
 * byte behind it: two bytes a tick, and a waypoint on a power byte takes
 * one more byte in its own tick. Asked for the longest run the module
 * allows at its slowest step frequency and ramp (cnc_backtrack_max_steps
 * with cnc_backtrack_decel_steps), and for one byte less, so the waypoint
 * falls on a step byte once and on a power byte once, and then played on
 * for the deceleration's ticks and two intervals of latency, it stops
 * inside its history: it never reaches the dead stop, and no end of data
 * is signaled.
 */
static void test_a_backward_run_over_power_bytes_stops_inside_its_history(void)
{
  struct core *c = &core;
  uint8_t prog[200];
  uint32_t in, out, max, k, n;
  unsigned i;

  for (i = 0; i < sizeof(prog); i += 2) {
    prog[i] = POWER(i % 100u);
    prog[i + 1] = DARK_X;
  }
  for (k = 0; k < 2u; k++) {
    probe(c);
    in = 0;
    enqueue(c, &in, prog, sizeof(prog));
    start_run(c, in, false, 0, false);
    ticks(c, 80);                                    /* two bytes a tick */
    out = c->mem[CTX + W_HEAD];
    CHECK(out == 160u);

    max = cnc_backtrack_max_steps(RING_SIZE, in - out, in,
                                  cnc_backtrack_decel_steps(SLOW_HZ, SLOW_RAMP));
    CHECK(max > 1u);
    start_run(c, in - cnc_backtrack_span(RING_SIZE, in), true, max - k, false);
    n = c->notifies;
    for (i = 0; i < 500u && c->notifies == n; i++) {
      ticks(c, 1);                                   /* to the waypoint */
    }
    ticks(c, decel_ticks(SLOW_HZ, SLOW_RAMP));
    CHECK(c->mailbox == 0u && c->mem[CTX + W_DIR] != 0u);
    CHECK(!c->fault);
  }
}

/*
 * The bits the script writes are the module's table, the one the probe
 * checks the device tree against: two forward bytes with every step and
 * FIRE, the first with every direction bit set and the second with none.
 * Over each byte's GPIO words, the table's bits read exactly as the byte
 * asks: each step bit pulsed, FIRE and LASER_ON_HEAD lit, X_DIR inverted,
 * Y2_DIR as asked and Y1_DIR its inverse, Z_DIR as asked.
 */
static void test_the_script_writes_the_tables_bits(void)
{
  struct core *c = &core;
  const uint8_t prog[] = { POWER(0), 0x7fu, 0x35u };
  const uint32_t steps = (1u << CNC_SDMA_BIT_X_STEP) | (1u << CNC_SDMA_BIT_Y1_STEP) |
                         (1u << CNC_SDMA_BIT_Y2_STEP) | (1u << CNC_SDMA_BIT_Z_STEP) | LASER_BITS;
  const uint32_t dirs = (1u << CNC_SDMA_BIT_X_DIR) | (1u << CNC_SDMA_BIT_Y1_DIR) |
                        (1u << CNC_SDMA_BIT_Y2_DIR) | (1u << CNC_SDMA_BIT_Z_DIR);
  const uint32_t all = steps | dirs;
  /* 0x7f: X_DIR, Y_DIR and Z_DIR asked; 0x35: none of them. */
  const uint32_t want[2] = {
    steps | (1u << CNC_SDMA_BIT_Y2_DIR) | (1u << CNC_SDMA_BIT_Z_DIR),
    steps | (1u << CNC_SDMA_BIT_X_DIR) | (1u << CNC_SDMA_BIT_Y1_DIR),
  };
  uint32_t in = 0;
  unsigned int b;

  probe(c);
  enqueue(c, &in, prog, sizeof(prog));
  start_run(c, in, false, 0, false);
  ticks(c, 1);                                       /* the power byte, then the first */
  for (b = 0; b < 2; b++) {
    unsigned from = c->n_writes;
    uint32_t seen = 0, steady = all;
    if (b == 1) {
      ticks(c, 1);
    }
    if (b == 0) {
      from = 0;
    }
    for (unsigned i = from; i < c->n_writes; i++) {
      seen |= c->writes[i].word & all;
      steady &= c->writes[i].word;
    }
    if (seen != want[b] || (steady & dirs) != (want[b] & dirs)) {
      fprintf(stderr, "FAIL byte %u: bits 0x%08x (steady 0x%08x), want 0x%08x\n",
              b, seen, steady & dirs, want[b]);
      failures++;
    }
    CHECK(c->n_writes > from);
  }
  CHECK(!c->fault);
}

int main(void)
{
  test_the_script_writes_the_tables_bits();
  test_every_word_carries_its_own_bytes_laser_state();
  test_a_runs_first_power_byte_is_applied_after_a_stop();
  test_a_backward_run_retraces_the_bytes_played_across_the_ring_start();
  test_a_backward_run_to_the_job_start_reads_nothing_unwritten();
  test_a_backward_run_over_power_bytes_stops_inside_its_history();

  if (failures) {
    fprintf(stderr, "sdma_script_test: %d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  printf("sdma_script_test: all checks passed\n");
  return EXIT_SUCCESS;
}
