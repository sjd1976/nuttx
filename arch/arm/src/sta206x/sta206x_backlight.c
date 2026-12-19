/****************************************************************************
 * arch/arm/src/sta206x/sta206x_backlight.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Backlight = PMIC LED driver.  This unit is PMIC variant 3 (reg 0x00 =
 * 4): control reg 0x16 (bit 7 = on; loader leaves 0x98), duty reg 0x17
 * (loader leaves 29 = its 29 % level).  /dev/backlight: read = level,
 * write "0".."100" / "off" / "on" (same interface as the nuvi 52).
 ****************************************************************************/

#include <nuttx/config.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <nuttx/fs/fs.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"
#include "sta206x_pmic.h"

#define BL_CTRL  0x16
#define BL_DUTY  0x17

static int g_level = 29;

static void bl_set(int level)
{
  level = level < 0 ? 0 : level > 100 ? 100 : level;
  g_level = level;
  sta206x_pmic_write(BL_DUTY, (uint8_t)(level < 1 ? 1 : level > 99 ? 99 : level));
}

static void bl_onoff(int on)
{
  int c = sta206x_pmic_read(BL_CTRL);

  if (c >= 0)
    {
      sta206x_pmic_write(BL_CTRL, on ? (c | 0x80) : (c & ~0x80));
    }
}

/* PL110 power sequence: LCDPWR off, wait, LCDEN off; on in reverse.  The
 * loader leaves control = 0x000d0829 (EN, 16 bpp, TFT, PWR + ST bits).
 */

static void lcd_power(int on)
{
  uint32_t c = getreg32(STA_LCD_CONTROL);

  if (on)
    {
      if ((c & 0x801) == 0x801)
        {
          return;
        }

      putreg32(c | 0x001, STA_LCD_CONTROL);
      nxsig_usleep(20000);
      putreg32(c | 0x801, STA_LCD_CONTROL);
    }
  else
    {
      if ((c & 0x801) == 0)
        {
          return;
        }

      putreg32(c & ~0x800, STA_LCD_CONTROL);
      nxsig_usleep(20000);
      putreg32(c & ~0x801, STA_LCD_CONTROL);
    }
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
  n = (size_t)n > len ? (int)len : n;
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

  if (strncmp(tmp, "lcdoff", 6) == 0)
    {
      lcd_power(0);
      return len;
    }

  if (strncmp(tmp, "lcdon", 5) == 0)
    {
      lcd_power(1);
      return len;
    }

  if (strncmp(tmp, "off", 3) == 0)
    {
      bl_onoff(0);
#ifdef CONFIG_STA206X_LCD_SLEEP
      lcd_power(0);
#endif
      return len;
    }

  if (strncmp(tmp, "on", 2) == 0)
    {
#ifdef CONFIG_STA206X_LCD_SLEEP
      lcd_power(1);
#endif
      bl_onoff(1);
      bl_set(g_level);
      return len;
    }

  v = strtol(tmp, &end, 10);
  if (end == tmp)
    {
      return -EINVAL;
    }

  bl_set((int)v);
  return len;
}

static const struct file_operations g_bl_fops =
{
  .read  = bl_read,
  .write = bl_write,
};

int sta206x_backlight_initialize(void)
{
  int d = sta206x_pmic_read(BL_DUTY);

  if (d > 0 && d <= 100)
    {
      g_level = d;
    }

  return register_driver("/dev/backlight", &g_bl_fops, 0666, NULL);
}
