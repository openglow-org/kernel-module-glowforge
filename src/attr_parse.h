/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * attr_parse.h
 *
 * The text a level attribute and an on/off attribute take. A level (the
 * head's emitters and air assist, the PIC's stepper currents and lamps) is
 * a decimal count of 0 to 1023, read whole by the kernel's 16-bit parser:
 * a value that does not fit is refused, never stored modulo 65536, and so
 * is trailing text. An on/off attribute takes exactly 0 or 1, with one
 * optional trailing newline: "10", "1abc" and "01" are refused, never read
 * as their first character. A laser latch takes the same two texts, read
 * fail-safe: any other text locks it and is refused. A command attribute
 * that starts something (run, enable) takes exactly 1 the same way; one
 * that stops something (stop, halt, disable) is read by its first
 * character, so text after its 1 never refuses it.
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
#ifndef KERNEL_SRC_ATTR_PARSE_H_
#define KERNEL_SRC_ATTR_PARSE_H_

#include "portable.h"

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/kstrtox.h>
#else
#include <errno.h>
#endif

/** The largest level a level attribute takes: the 10-bit DACs and PWMs. */
#define ATTR_LEVEL_MAX 0x03ffu

/**
 * A level attribute's write of @count bytes at @buf (sysfs ends it with a
 * NUL): 0 and *@level the count, or the parser's error (-EINVAL for text
 * that is no decimal count, -ERANGE for one past 16 bits), or -EINVAL for
 * a count above ATTR_LEVEL_MAX. *@level is left alone on every refusal.
 */
static inline int attr_parse_level(const char *buf, size_t count, uint16_t *level)
{
  uint16_t v;
  int ret;

  if (count == 0) {
    return -EINVAL;
  }
  ret = kstrtou16(buf, 10, &v);
  if (ret) {
    return ret;
  }
  if (v > ATTR_LEVEL_MAX) {
    return -EINVAL;
  }
  *level = v;
  return 0;
}

/**
 * A run of @n levels written together (the PIC's outputs): -EINVAL if any
 * is above ATTR_LEVEL_MAX, else 0. The same limit as one level's.
 */
static inline int attr_levels_errno(const uint16_t *levels, unsigned int n)
{
  unsigned int i;

  for (i = 0; i < n; i++) {
    if (levels[i] > ATTR_LEVEL_MAX) {
      return -EINVAL;
    }
  }
  return 0;
}

/**
 * An on/off attribute's write of @count bytes at @buf: "0" or "1", with
 * one optional trailing newline, gives 0 and *@on; anything else is
 * -EINVAL and leaves *@on alone.
 */
static inline int attr_parse_bit(const char *buf, size_t count, int *on)
{
  if (count < 1 || (buf[0] != '0' && buf[0] != '1')) {
    return -EINVAL;
  }
  if (count > 2 || (count == 2 && buf[1] != '\n')) {
    return -EINVAL;
  }
  *on = (buf[0] == '1');
  return 0;
}

/**
 * A laser latch write of @count bytes at @buf (laser_latch,
 * laser_latch_cooling), read fail-safe: "0", with one optional trailing
 * newline, is the one text that unlocks (*@lock 0); "1" the same way locks
 * (*@lock 1); both give 0. Any other text locks as well (*@lock 1) and is
 * -EINVAL, so a malformed write never leaves a latch unlocked: "01", "0x1"
 * and "0abc" lock.
 */
static inline int attr_parse_latch(const char *buf, size_t count, int *lock)
{
  int on;

  if (attr_parse_bit(buf, count, &on)) {
    *lock = 1;
    return -EINVAL;
  }
  *lock = on;
  return 0;
}

/**
 * Whether the pulse engine's command attribute named @name (its sysfs
 * file: cnc/run and the four beside it) starts something. A stop, a halt
 * and a disable do not; every other name does, run and enable among them,
 * so a name this rule does not know is read the strict way.
 */
static inline int attr_command_starts(const char *name)
{
  return strcmp(name, "stop") != 0 && strcmp(name, "halt") != 0 && strcmp(name, "disable") != 0;
}

/**
 * A write of @count bytes at @buf to the command attribute named @name: 0
 * when the command takes the text, else -EINVAL, the error a laser latch
 * write answers for a text it refuses. A command that starts something
 * (attr_command_starts: a run, an enable) takes "1" alone, with one
 * optional trailing newline, as an on/off attribute reads its 1: "1abc",
 * "10", "11" and "0" are refused. A stop, a halt and a disable are read by
 * their first character: any text that begins with 1 is taken ("1abc",
 * "10"), so text after the 1 never refuses one of them, and a text that
 * does not begin with 1, an empty one included, is refused.
 */
static inline int attr_parse_command(const char *name, const char *buf, size_t count)
{
  int on;

  if (attr_command_starts(name)) {
    return (attr_parse_bit(buf, count, &on) || !on) ? -EINVAL : 0;
  }
  return (count < 1 || buf[0] != '1') ? -EINVAL : 0;
}

/**
 * A command attribute's write, whole: @act(@ctx), the command, is called
 * only for a text the attribute named @name takes, and its answer
 * returned. A refused text is -EINVAL with @act never called, so it
 * changes nothing. The rule goes by the name of the file written, so the
 * file named run cannot carry a stop's rule.
 */
static inline int attr_command(const char *name, const char *buf, size_t count,
                               int (*act)(void *ctx), void *ctx)
{
  int ret = attr_parse_command(name, buf, count);

  if (ret) {
    return ret;
  }
  return act(ctx);
}

#endif
