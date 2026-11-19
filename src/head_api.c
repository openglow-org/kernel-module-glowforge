// SPDX-License-Identifier: GPL-2.0-or-later
/**
 * head_api.c
 *
 * Head userspace API handlers.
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

#include "head_private.h"
#include "head_format.h"
#include "attr_parse.h"
#include "device_attr.h"
#include "uapi/glowforge.h"

#define BYTE_TO_BINARY(byte)  \
  (byte & 0x80 ? '1' : '0'), \
  (byte & 0x40 ? '1' : '0'), \
  (byte & 0x20 ? '1' : '0'), \
  (byte & 0x10 ? '1' : '0'), \
  (byte & 0x08 ? '1' : '0'), \
  (byte & 0x04 ? '1' : '0'), \
  (byte & 0x02 ? '1' : '0'), \
  (byte & 0x01 ? '1' : '0')

static ssize_t head_write_bit_ascii(struct device *dev, int reg, int bit, int value)
{
  struct i2c_client *client = to_i2c_client(dev);
  return head_write_bits_held(client, reg, bit, value);
}


static ssize_t head_read_bit_ascii(struct device *dev, int reg, int bit, char *buf)
{
  struct i2c_client *client = to_i2c_client(dev);
  int value = head_read_i2c_byte(client, reg);
  if (value < 0)
    return value;
  return scnprintf(buf, PAGE_SIZE, "%d\n", (value & bit) ? 1 : 0);
}


static ssize_t head_read_dword_ascii(struct device *dev, int reg, char *buf)
{
  struct i2c_client *client = to_i2c_client(dev);
  return head_format_value(buf, PAGE_SIZE, head_read_i2c_word(client, reg));
}


static ssize_t head_write_dword_ascii(struct device *dev, int reg, const char *buf, size_t count)
{
  struct i2c_client *client = to_i2c_client(dev);
  uint16_t new_value = 0;
  int ret;
  /* Error if the entire buffer is used; we need a null-terminator */
  if (count >= PAGE_SIZE)
    return -E2BIG;

  /* 0 to 1023, read whole (attr_parse.h). */
  ret = attr_parse_level(buf, count, &new_value);
  if (ret)
    return ret;

  ret = head_write_word_held(client, reg, new_value);
  return (ret >= 0) ? count : ret;
}


static ssize_t info_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  struct i2c_client *client = to_i2c_client(dev);
  int id, v1, v2, v3, v4, reg5, reg6, serial_lsb, serial_msb;
  uint32_t serial;

  id = head_read_i2c_word(client, HEAD_REG_ID);
  if (id < 0)
    return -EIO;

  v1 = head_read_i2c_byte(client, HEAD_REG_VER_1);
  v2 = head_read_i2c_byte(client, HEAD_REG_VER_2);
  v3 = head_read_i2c_byte(client, HEAD_REG_VER_3);
  v4 = head_read_i2c_byte(client, HEAD_REG_VER_4);
  if (v1 < 0 || v2 < 0 || v3 < 0 || v4 < 0)
    return -EIO;

  serial_lsb = head_read_i2c_word(client, HEAD_REG_SER_LSB);
  serial_msb = head_read_i2c_word(client, HEAD_REG_SER_MSB);
  if (serial_lsb < 0 || serial_msb < 0)
    return -EIO;
  serial = (uint32_t)serial_lsb | ((uint32_t)serial_msb << 16);

  reg5 = head_read_i2c_byte(client, HEAD_REG_RO_GRP);
  reg6 = head_read_i2c_byte(client, HEAD_REG_RW_GRP);
  if (reg5 < 0 || reg6 < 0)
    return -EIO;

  return scnprintf(buf, PAGE_SIZE,
    "id=%04x\nserial=%u\nversion=%02x%02x%02x%02x\nreg5=%c%c%c%c%c%c%c%c\nreg6=%c%c%c%c%c%c%c%c\n",
    id, serial, v1, v2, v3, v4, BYTE_TO_BINARY(reg5), BYTE_TO_BINARY(reg6));
}
static DEVICE_ATTR(info, S_IRUSR, info_show, NULL);


static int head_read_coeff(void *client, int reg)
{
  return head_read_i2c_word(client, reg);
}

/* The beam detector's five coefficients as the head holds them (its
 * firmware's own; head.c leaves them alone), as four-digit hex. */
static ssize_t beam_coeffs_show(struct device *dev, struct device_attribute *attr, char *buf)
{
  static const int regs[HEAD_BEAM_COEFFS] = {
    HEAD_REG_LAMBDA_K, HEAD_REG_LAMBDA_T, HEAD_REG_THETA_R, HEAD_REG_THETA_T, HEAD_REG_E_T,
  };
  return head_format_coeffs(buf, PAGE_SIZE, regs, head_read_coeff, to_i2c_client(dev));
}
static DEVICE_ATTR(beam_coeffs, S_IRUSR, beam_coeffs_show, NULL);


static ssize_t head_read_byte_ascii(struct device *dev, int reg, char *buf)
{
  struct i2c_client *client = to_i2c_client(dev);
  return head_format_value(buf, PAGE_SIZE, head_read_i2c_byte(client, reg));
}


#define DEFINE_HEAD_RO_BYTE_ATTR(name, reg) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return head_read_byte_ascii(dev, reg, buf); } \
  static DEVICE_ATTR(name, S_IRUSR, name##_show, NULL)

#define DEFINE_HEAD_RO_BOOL_ATTR(name, reg, bit) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return head_read_bit_ascii(dev, reg, bit, buf); } \
  static DEVICE_ATTR(name, S_IRUSR, name##_show, NULL)

/* A head bit's write: exactly 0 or 1 (attr_parse_bit), through the
 * refusal (head_write_bit_ascii). */
static ssize_t head_write_bool_ascii(struct device *dev, int reg, int bit, const char *buf, size_t count)
{
  int on;
  ssize_t ret = attr_parse_bit(buf, count, &on);
  if (ret) { return ret; }
  ret = head_write_bit_ascii(dev, reg, bit, on);
  return (ret < 0) ? ret : count;
}

#define DEFINE_HEAD_RW_BOOL_ATTR(name, reg, bit) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return head_read_bit_ascii(dev, reg, bit, buf); } \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    return head_write_bool_ascii(dev, reg, bit, buf, count); } \
  static DEVICE_ATTR(name, S_IRUSR | S_IWUSR, name##_show, name##_store)

#define DEFINE_HEAD_RO_DWORD_ATTR(name, reg) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return head_read_dword_ascii(dev, reg, buf); } \
  static DEVICE_ATTR(name, S_IRUSR, name##_show, NULL)

#define DEFINE_HEAD_RW_DWORD_ATTR(name, reg) \
  static ssize_t name##_show(struct device *dev, struct device_attribute *attr, char *buf) { \
    return head_read_dword_ascii(dev, reg, buf); } \
  static ssize_t name##_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count) { \
    return head_write_dword_ascii(dev, reg, buf, count); } \
  static DEVICE_ATTR(name, S_IRUSR | S_IWUSR, name##_show, name##_store)

DEFINE_HEAD_RO_BOOL_ATTR(ATTR_HALL_SENSOR, HEAD_REG_RO_GRP, HEAD_REG_RO_HALL_SENSOR);
DEFINE_HEAD_RO_BOOL_ATTR(ATTR_ACCEL_IRQ, HEAD_REG_RO_GRP, HEAD_REG_RO_ACCEL_IRQ);
DEFINE_HEAD_RO_BOOL_ATTR(ATTR_BEAM_DETECT_DIGITAL, HEAD_REG_RO_GRP, HEAD_REG_RO_BEAM_DET_DIG);

DEFINE_HEAD_RW_BOOL_ATTR(ATTR_Z_ENABLE, HEAD_REG_RW_GRP, HEAD_REG_RW_Z_ENABLE);
DEFINE_HEAD_RW_BOOL_ATTR(ATTR_Z_CURRENT, HEAD_REG_RW_GRP, HEAD_REG_RW_Z_CURRENT);
DEFINE_HEAD_RW_BOOL_ATTR(ATTR_Z_MODE, HEAD_REG_RW_GRP, HEAD_REG_RW_Z_MODE);
DEFINE_HEAD_RW_BOOL_ATTR(ATTR_PURGE_AIR, HEAD_REG_RW_GRP, HEAD_REG_RW_PURGE_AIR);

DEFINE_HEAD_RO_DWORD_ATTR(ATTR_AIR_ASSIST_TACH, HEAD_REG_AIR_ASSIST_TACH);
DEFINE_HEAD_RO_DWORD_ATTR(ATTR_PURGE_CURRENT, HEAD_REG_PURGE_AIR_CUR);
DEFINE_HEAD_RO_DWORD_ATTR(ATTR_BEAM_DETECT_ANALOG, HEAD_REG_BEAM_DET_ANA);
DEFINE_HEAD_RO_DWORD_ATTR(ATTR_BEAM_SAMPLES, HEAD_REG_BEAM_SAMPLES);
DEFINE_HEAD_RO_DWORD_ATTR(ATTR_BEAM_BASELINE, HEAD_REG_BEAM_BASELINE);
DEFINE_HEAD_RO_BYTE_ATTR(ATTR_HEAD_FLAGS, HEAD_REG_RO_GRP);

DEFINE_HEAD_RW_DWORD_ATTR(ATTR_AIR_ASSIST_PWM, HEAD_REG_AIR_ASSIST_PWM);
DEFINE_HEAD_RW_DWORD_ATTR(ATTR_WHITE_LED, HEAD_REG_WHITE_LED);
DEFINE_HEAD_RW_DWORD_ATTR(ATTR_UV_LED, HEAD_REG_UV_LED);
DEFINE_HEAD_RW_DWORD_ATTR(ATTR_MEASURE_LASER, HEAD_REG_MSR_LASER);

/* A write of 1 takes the head to its safe state (head_make_safe): the
 * lens driver disabled at low current, the measuring laser and the UV LED
 * off. The control daemon writes it at every controller exit, since a
 * controller that leaves holds none of the pulse device's closes. It runs
 * after the shutdown too, as a retry of its steps. The write fails with
 * the first step's error that did not hold. */
static ssize_t head_safe_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
  struct head_data *self = i2c_get_clientdata(to_i2c_client(dev));
  int ret;
  if (!head_safe_asked(buf, count))
    return -EINVAL;
  ret = head_make_safe(self);
  return ret < 0 ? ret : count;
}
DEFINE_DEVICE_ATTR(ATTR_HEAD_SAFE, S_IWUSR, NULL, head_safe_store);

static struct attribute *head_attrs[] = {
  DEV_ATTR_PTR(ATTR_INFO),
  DEV_ATTR_PTR(ATTR_HALL_SENSOR),
  DEV_ATTR_PTR(ATTR_ACCEL_IRQ),
  DEV_ATTR_PTR(ATTR_BEAM_DETECT_DIGITAL),
  DEV_ATTR_PTR(ATTR_Z_ENABLE),
  DEV_ATTR_PTR(ATTR_Z_CURRENT),
  DEV_ATTR_PTR(ATTR_Z_MODE),
  DEV_ATTR_PTR(ATTR_PURGE_AIR),
  DEV_ATTR_PTR(ATTR_AIR_ASSIST_TACH),
  DEV_ATTR_PTR(ATTR_PURGE_CURRENT),
  DEV_ATTR_PTR(ATTR_BEAM_DETECT_ANALOG),
  DEV_ATTR_PTR(ATTR_BEAM_SAMPLES),
  DEV_ATTR_PTR(ATTR_BEAM_BASELINE),
  DEV_ATTR_PTR(ATTR_BEAM_COEFFS),
  DEV_ATTR_PTR(ATTR_HEAD_FLAGS),
  DEV_ATTR_PTR(ATTR_AIR_ASSIST_PWM),
  DEV_ATTR_PTR(ATTR_WHITE_LED),
  DEV_ATTR_PTR(ATTR_UV_LED),
  DEV_ATTR_PTR(ATTR_MEASURE_LASER),
  DEV_ATTR_PTR(ATTR_HEAD_SAFE),
  NULL
};


const struct attribute_group head_attr_group = {
  .attrs = head_attrs
};
