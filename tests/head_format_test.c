// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * head_format_test.c
 *
 * Host-side test for the text of the head's read-only attributes
 * (src/head_format.h): a register reads as a decimal line and a failed
 * read as its errno, never as a number; the beam detector's coefficients
 * read as five four-digit hex words, and the first failed read ends them,
 * with no partial line and no read after it. The safe attribute takes a 1
 * and refuses anything else. Once the head's shutdown has run, an emitter or
 * lens write is refused with -ESHUTDOWN and any other write is taken. The
 * head's identity: a laser head of generation 2 or later is taken, an
 * earlier one refused as unsupported, any other ID word refused. And
 * the head's safe state and shutdown (src/head_safe.h), over the driver's
 * recorded steps: every step in one hold of the lock; at the shutdown the
 * mark first, so a writer waiting at any step is refused; every step tried
 * and the first failing step's error returned. The safe state takes no
 * mark, so it runs its steps after the shutdown's as well (teardown_lint
 * holds head_make_safe to that one call). The level, on/off and laser
 * latch writes (src/attr_parse.h): a level is 0 to 1023 read whole, an
 * on/off is exactly 0 or 1, and a latch unlocks on 0 alone, any other text
 * locking it.
 *
 * Copyright 2026 514 LLC d/b/a OpenGlow
 * Written by Scott Wiederhold
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include "head_format.h"
#include "head_safe.h"
#include "attr_parse.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

#define CHECK(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; \
  } \
} while (0)

/* The head's coefficient registers, one of which may fail; counts reads. */
struct fake_head {
  int fail_reg;
  int reads;
};

static int read_word(void *ctx, int reg)
{
  struct fake_head *h = ctx;

  h->reads++;
  if (reg == h->fail_reg) {
    return -EIO;
  }
  switch (reg) {
  case 0x22: return 0x4000;
  case 0x24: return 0xf333;
  case 0x26: return 0x0078;
  case 0x28: return 0x00c0;
  case 0x2a: return 0x0190;
  default: return -ENXIO;
  }
}

/* The safe attribute: a 1 (a newline after it or not) asks for the safe
 * state; a 0, any other byte and an empty write do not. */
static void test_safe_asked(void)
{
  CHECK(head_safe_asked("1", 1));
  CHECK(head_safe_asked("1\n", 2));
  CHECK(!head_safe_asked("0", 1));
  CHECK(!head_safe_asked("0\n", 2));
  CHECK(!head_safe_asked("2", 1));
  CHECK(!head_safe_asked("safe", 4));
  CHECK(!head_safe_asked("1", 0));
}

/* After the head's shutdown: the emitter and lens writes refused, the rest
 * taken; before it, every write taken. */
static void test_write_refused(void)
{
  CHECK(head_write_refused(1, 1) == -ESHUTDOWN);
  CHECK(head_write_refused(1, 0) == 0);
  CHECK(head_write_refused(0, 1) == 0);
  CHECK(head_write_refused(0, 0) == 0);
}

/* The head's identity: a laser head (low byte 0x4c) of generation 2 or
 * later is taken, its generation the high byte; one of generation 0 or 1
 * is a laser head refused as unsupported; any other word, or a failed
 * read, is no laser head. */
static void test_id_check(void)
{
  unsigned int gen = 99;

  CHECK(head_id_check(0x044c, &gen) == 0 && gen == 4);
  CHECK(head_id_check(0x034c, &gen) == 0 && gen == 3);
  CHECK(head_id_check(0x104c, &gen) == 0 && gen == 0x10);
  CHECK(head_id_check(0x024c, &gen) == 0 && gen == 2);
  CHECK(head_id_check(0x014c, &gen) == -EOPNOTSUPP && gen == 1);
  CHECK(head_id_check(0x004c, &gen) == -EOPNOTSUPP && gen == 0);
  CHECK(head_id_check(0x0453, &gen) == -ENODEV);
  CHECK(head_id_check(0x4c04, &gen) == -ENODEV);
  CHECK(head_id_check(0xffff, &gen) == -ENODEV && head_id_check(0, &gen) == -ENODEV);
  CHECK(head_id_check(-EIO, &gen) == -ENODEV);
  /* outside a word, though the low byte is a laser head's */
  CHECK(head_id_check(-180, &gen) == -ENODEV && head_id_check(0x1044c, &gen) == -ENODEV);
}

/* The driver's steps, recorded: the lock '(' and ')', the log 'S', the
 * lens 'Z', the laser 'L', the UV LED 'U'. At each step a writer that waits
 * for the lock is answered as head_write_refused answers it with the mark
 * as it stands; one let through is counted. */
static char hs[16];
static int hn, h_mark, h_locked, h_let_through, h_unlocked;
static const char *h_fail;      /* the steps that fail, each with its own errno */

static void hstep(char c)
{
  if (hn < (int)sizeof(hs) - 1) {
    hs[hn++] = c;
    hs[hn] = '\0';
  }
}
static void h_lock(void *ctx) { (void)ctx; h_locked = 1; hstep('('); }
static void h_unlock(void *ctx) { (void)ctx; h_locked = 0; hstep(')'); }
static void h_say(void *ctx) { (void)ctx; hstep('S'); }
static int h_do(char c)
{
  hstep(c);
  h_unlocked += !h_locked;
  h_let_through += head_write_refused(h_mark, 1) == 0;
  if (!h_fail || !strchr(h_fail, c))
    return 0;
  return c == 'Z' ? -EIO : c == 'L' ? -EREMOTEIO : -ENXIO;
}
static int h_lens(void *ctx) { (void)ctx; return h_do('Z'); }
static int h_laser(void *ctx) { (void)ctx; return h_do('L'); }
static int h_uv(void *ctx) { (void)ctx; return h_do('U'); }
static const struct head_safe_ops h_ops = {
  .lock = h_lock, .unlock = h_unlock, .say = h_say,
  .lens_off = h_lens, .laser_off = h_laser, .uv_off = h_uv,
};

static void h_reset(int mark, const char *fail)
{
  hn = 0;
  hs[0] = '\0';
  h_mark = mark;
  h_locked = h_let_through = h_unlocked = 0;
  h_fail = fail;
}

static void test_safe_sequences(void)
{
  h_reset(0, NULL);
  CHECK(head_safe_shutdown(&h_ops, NULL, &h_mark) == 0);
  CHECK(strcmp(hs, "(SZLU)") == 0 && h_mark == 1 && h_unlocked == 0 && h_let_through == 0);

  h_reset(0, "L");
  CHECK(head_safe_shutdown(&h_ops, NULL, &h_mark) == -EREMOTEIO && strcmp(hs, "(SZLU)") == 0);

  h_reset(0, NULL);
  CHECK(head_safe_make(&h_ops, NULL) == 0);
  CHECK(strcmp(hs, "(SZLU)") == 0 && h_unlocked == 0);

  /* A step that fails, and every step still tried: its error. Two that
   * fail: the first one's. */
  h_reset(0, "Z");
  CHECK(head_safe_make(&h_ops, NULL) == -EIO && strcmp(hs, "(SZLU)") == 0);
  h_reset(0, "ZU");
  CHECK(head_safe_make(&h_ops, NULL) == -EIO && strcmp(hs, "(SZLU)") == 0);
  h_reset(0, "LU");
  CHECK(head_safe_shutdown(&h_ops, NULL, &h_mark) == -EREMOTEIO && strcmp(hs, "(SZLU)") == 0);
}

/* A level attribute takes 0 to 1023, read whole by the 16-bit parser: a
 * value past 16 bits is refused, never stored modulo 65536 (66559 would
 * be 1023, 65556 would be 20), and a refusal stores nothing. */
static void test_level(void)
{
  uint16_t v = 7;

  CHECK(attr_parse_level("0", 1, &v) == 0 && v == 0);
  CHECK(attr_parse_level("1023\n", 5, &v) == 0 && v == 1023);
  v = 7;
  CHECK(attr_parse_level("1024", 4, &v) == -EINVAL && v == 7);
  CHECK(attr_parse_level("66559", 5, &v) != 0 && v == 7);
  CHECK(attr_parse_level("65556", 5, &v) != 0 && v == 7);
  CHECK(attr_parse_level("12abc", 5, &v) != 0 && v == 7);
  CHECK(attr_parse_level("", 0, &v) == -EINVAL && v == 7);
  /* a run of levels written together takes the same limit */
  {
    const uint16_t ok[3] = { 0, 1023, 5 };
    const uint16_t over[3] = { 0, 1024, 5 };
    CHECK(attr_levels_errno(ok, 3) == 0);
    CHECK(attr_levels_errno(over, 3) == -EINVAL);
    CHECK(attr_levels_errno(over, 1) == 0);
  }
}

/* An on/off attribute takes 0 or 1, one trailing newline at most. */
static void test_bit(void)
{
  int on = 7;

  CHECK(attr_parse_bit("1", 1, &on) == 0 && on == 1);
  CHECK(attr_parse_bit("0\n", 2, &on) == 0 && on == 0);
  on = 7;
  CHECK(attr_parse_bit("10", 2, &on) == -EINVAL && on == 7);
  CHECK(attr_parse_bit("1abc", 4, &on) == -EINVAL && on == 7);
  CHECK(attr_parse_bit("01", 2, &on) == -EINVAL && on == 7);
  CHECK(attr_parse_bit("1\n\n", 3, &on) == -EINVAL && on == 7);
  CHECK(attr_parse_bit("x", 1, &on) == -EINVAL && on == 7);
  CHECK(attr_parse_bit("", 0, &on) == -EINVAL && on == 7);
}

/* A laser latch unlocks on "0" alone, one trailing newline at most, and
 * locks on "1"; any other text locks it and is refused. */
static void test_latch(void)
{
  int lock = 7;

  CHECK(attr_parse_latch("0\n", 2, &lock) == 0 && lock == 0);
  CHECK(attr_parse_latch("1", 1, &lock) == 0 && lock == 1);
  lock = 0;
  CHECK(attr_parse_latch("01", 2, &lock) == -EINVAL && lock == 1);
  lock = 0;
  CHECK(attr_parse_latch("0x1", 3, &lock) == -EINVAL && lock == 1);
  lock = 0;
  CHECK(attr_parse_latch("", 0, &lock) == -EINVAL && lock == 1);
}

int main(void)
{
  test_level();
  test_bit();
  test_latch();
  test_safe_asked();
  test_write_refused();
  test_id_check();
  test_safe_sequences();
  static const int regs[HEAD_BEAM_COEFFS] = { 0x22, 0x24, 0x26, 0x28, 0x2a };
  struct fake_head h = { -1, 0 };
  char buf[64];

  /* A register reads as a decimal line; a failed read is its errno. */
  CHECK(head_format_value(buf, sizeof(buf), 1234) == 5 && strcmp(buf, "1234\n") == 0);
  memset(buf, 0, sizeof(buf));
  CHECK(head_format_value(buf, sizeof(buf), -EIO) == -EIO && buf[0] == '\0');

  /* The coefficients in register order; the first failed read ends them. */
  CHECK(head_format_coeffs(buf, sizeof(buf), regs, read_word, &h) == 25);
  CHECK(strcmp(buf, "4000 f333 0078 00c0 0190\n") == 0);
  memset(buf, 0, sizeof(buf));
  h.fail_reg = 0x26;
  h.reads = 0;
  CHECK(head_format_coeffs(buf, sizeof(buf), regs, read_word, &h) == -EIO);
  CHECK(h.reads == 3 && buf[0] == '\0');

  if (failures) {
    fprintf(stderr, "head_format_test: %d failure(s)\n", failures);
    return 1;
  }
  printf("head_format_test: all passed\n");
  return 0;
}
