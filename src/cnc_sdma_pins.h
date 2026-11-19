/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc_sdma_pins.h
 *
 * The lines the SDMA script drives, as the script writes them: one GPIO
 * data register, and in it a constant bit per line (asm/sdma.asm). The
 * device tree names the lines, so the probe checks the tree against the
 * script before anything runs: every line in one bank, the register the
 * script writes taken from that bank's controller, and each line at the
 * bit the script writes for it. A tree that disagrees fails the probe: a
 * step or FIRE word written to another bank, or to another bit, drives a
 * line nobody meant.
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
#ifndef KERNEL_SRC_CNC_SDMA_PINS_H_
#define KERNEL_SRC_CNC_SDMA_PINS_H_

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdint.h>
#endif

/** The bit the script writes for each line, in the bank's data register. */
#define CNC_SDMA_BIT_Z_DIR         17u
#define CNC_SDMA_BIT_Y1_DIR        18u
#define CNC_SDMA_BIT_X_DIR         19u
#define CNC_SDMA_BIT_Y1_STEP       20u
#define CNC_SDMA_BIT_Z_STEP        21u
#define CNC_SDMA_BIT_X_STEP        22u
#define CNC_SDMA_BIT_Y2_DIR        28u
#define CNC_SDMA_BIT_Y2_STEP       29u
#define CNC_SDMA_BIT_LASER_ON      30u
#define CNC_SDMA_BIT_LASER_ON_HEAD 31u

/** The lines the script drives. */
#define CNC_SDMA_NUM_PINS 10u

/** One line as the device tree and gpiolib place it, and as the script
 *  writes it. */
struct cnc_sdma_slot {
  uint32_t bank;      /* the register address of the line's GPIO controller (its reg) */
  uint32_t offset;    /* the line's offset in that controller (the tree's GPIO cell) */
  uint32_t gpio_bit;  /* the line's bit by its GPIO number (the motor lock and the
                         laser inhibit masks are built from it) */
  uint32_t want;      /* the bit the script writes for the line */
};

/**
 * The register the script writes, from the @n slots of its lines: every
 * line on one controller, each at the bit the script writes for it, by
 * its tree offset and by its GPIO number alike. 0 and *@bank the
 * controller's register address, or -EINVAL and *@bad the first slot
 * that disagrees (no slots at all is -EINVAL with *@bad 0).
 */
static inline int cnc_sdma_slots_errno(const struct cnc_sdma_slot *s, unsigned int n,
                                       uint32_t *bank, unsigned int *bad)
{
  unsigned int i;

  *bad = 0;
  if (n == 0u) {
    return -EINVAL;
  }
  for (i = 0; i < n; i++) {
    if (s[i].bank != s[0].bank || s[i].offset != s[i].want || s[i].gpio_bit != s[i].want) {
      *bad = i;
      return -EINVAL;
    }
  }
  *bank = s[0].bank;
  return 0;
}

#endif
