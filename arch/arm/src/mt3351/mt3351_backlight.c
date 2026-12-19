/****************************************************************************
 * arch/arm/src/mt3351/mt3351_backlight.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * LCD backlight brightness for the nuvi52 via the on-chip PWM block
 * (0x8002b000; LIVE-confirmed 2026-11-22
 * with baremetal/nuvi52/ramprog/bltest.c).
 *
 * The boot loader leaves the PWM block configured: channels 0 and 1 enabled
 * (PWM_ENABLE = 3), pattern mode, 64-bit patterns (CON bits 14:9 = 63).
 *   ch0 (0x8002b010) 100 Hz:  duty = brightness (0 bits = off, 64 = full)
 *   ch1 (0x8002b050) 100 kHz: inverted current limit (64 bits = off)
 * The duty of a channel is the number of one bits in its 64-bit pattern
 * (+0x20 low word, +0x24 high word).  Only the pattern words are written.
 *
 * Brightness levels 0..100: ch0 rises exponentially from 1/64 to full duty
 * at level 50; above that ch1 lowers the current limit from 60 % to 11 %.
 *
 * /dev/backlight: read -> "NN\n", write "NN" (0..100) sets the level,
 * "off" switches the LEDs off (level kept), "on" restores the level.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"

#define PWM_CH0_DATA  0x8002b030
#define PWM_CH1_DATA  0x8002b070

#define CH1_DIM       60      /* ch1 % for levels 0..50 */
#define CH1_BRIGHT    11      /* ch1 % at level 100 (brightest) */

static int g_level = 37;      /* ~ what the boot loader leaves (24/64 bits) */

static void pwm_set_pct(uint32_t reg, int pct)
{
  int k = (pct * 64 + 50) / 100;         /* number of one bits, 0..64 */

  putreg32(k >= 32 ? 0xffffffffu : (1u << k) - 1, reg);
  putreg32(k >= 64 ? 0xffffffffu : k > 32 ? (1u << (k - 32)) - 1 : 0,
           reg + 4);
}

/* ch1 percentage: CH1_DIM up to level 50, then linear to CH1_BRIGHT. */

static int ch1_pct(int level)
{
  if (level <= 50)
    {
      return CH1_DIM;
    }

  return CH1_DIM - ((CH1_DIM - CH1_BRIGHT) * (level - 50) + 25) / 50;
}

/* ch0 one-bits for levels 0..50: exponential from 1/64 to 64/64 (doubling
 * every 50/6 levels).
 */

static int ch0_bits(int level)
{
  /* 2^(x/8.333) for x = 0..50 via a 7-entry power table + interpolation */

  static const uint8_t pow2[7] = { 1, 2, 4, 8, 16, 32, 64 };
  int x = level * 6;                     /* 0..300, step = 50 */
  int i = x / 50;
  int f = x % 50;

  if (level >= 50)
    {
      return 64;
    }

  return (pow2[i] * (50 - f) + pow2[i + 1] * f + 25) / 50;
}

static void pwm_set_bits(uint32_t reg, int k)
{
  putreg32(k >= 32 ? 0xffffffffu : (1u << k) - 1, reg);
  putreg32(k >= 64 ? 0xffffffffu : k > 32 ? (1u << (k - 32)) - 1 : 0,
           reg + 4);
}

void mt3351_backlight_set(int level)
{
  irqstate_t flags;

  if (level < 0)
    {
      level = 0;
    }
  else if (level > 100)
    {
      level = 100;
    }

  flags = enter_critical_section();
  pwm_set_pct(PWM_CH1_DATA, ch1_pct(level));
  pwm_set_bits(PWM_CH0_DATA, ch0_bits(level));
  g_level = level;
  leave_critical_section(flags);
}

int mt3351_backlight_get(void)
{
  return g_level;
}

static ssize_t bl_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char tmp[8];
  int n = snprintf(tmp, sizeof(tmp), "%d\n", g_level);

  if (filep->f_pos >= n)
    {
      return 0;
    }

  n -= filep->f_pos;
  if ((size_t)n > len)
    {
      n = len;
    }

  memcpy(buf, tmp + filep->f_pos, n);
  filep->f_pos += n;
  return n;
}

static ssize_t bl_write(FAR struct file *filep, FAR const char *buf,
                        size_t len)
{
  char tmp[8];
  size_t n = len < sizeof(tmp) - 1 ? len : sizeof(tmp) - 1;
  char *end;
  long v;

  memcpy(tmp, buf, n);
  tmp[n] = '\0';

  /* "off": LEDs off (ch0 0 bits), level kept; "on": back to the level */

  if (strncmp(tmp, "off", 3) == 0)
    {
      irqstate_t flags = enter_critical_section();
      pwm_set_bits(PWM_CH0_DATA, 0);
      leave_critical_section(flags);
      return len;
    }

  if (strncmp(tmp, "on", 2) == 0)
    {
      mt3351_backlight_set(g_level);
      return len;
    }

  v = strtol(tmp, &end, 10);
  if (end == tmp)
    {
      return -EINVAL;
    }

  mt3351_backlight_set((int)v);
  return len;
}

static const struct file_operations g_bl_fops =
{
  .read  = bl_read,
  .write = bl_write,
};

int mt3351_backlight_initialize(void)
{
  return register_driver("/dev/backlight", &g_bl_fops, 0666, NULL);
}
