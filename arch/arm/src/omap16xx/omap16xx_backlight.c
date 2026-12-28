/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_backlight.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Backlight of the nuvi 350: PWM output of general purpose timer 3.
 * /dev/backlight: read = level, write "0".."100" / "off" / "on" (same
 * interface as the other two boards).
 *
 * The output toggles at overflow and at match, 200 counts per period.  The
 * stock firmware never exceeds 46 % duty on this panel, so neither do we.
 * On the nuvi 200 it is the same timer with 60000 counts (prescaler on), the
 * stock software uses 0-100 % and stops the timer with the output high at
 * full brightness, which is how the loader leaves it.
 *
 * The timer is stopped while the match value changes: a missed match would
 * invert the output and with it the duty.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"

#define T3(o)      (0xfffb2400 + (o))
#define TCLR       T3(0x24)
#define TCRR       T3(0x28)
#define TLDR       T3(0x2c)
#define TWPS       T3(0x34)                      /* posted writes pending */
#define TMAR       T3(0x38)

#ifdef CONFIG_ARCH_BOARD_NUVI200
#  define TCLR_RUN 0x1863                        /* PWM toggle, both events */
#  define TCLR_ON  0x18e2                        /* stopped, output high */
#  define PERIOD   60000
#  define DUTY_MAX 100
#else
#  define TCLR_RUN 0x1843
#  define PERIOD   200
#  define DUTY_MAX 46
#endif

static int g_level;
static bool g_off;

static void bl_apply(void)
{
  irqstate_t flags = enter_critical_section();

  putreg32(TCLR_RUN & ~1, TCLR);
#ifdef TCLR_ON
  if (!g_off && g_level >= 100)
    {
      putreg32(TCLR_ON, TCLR);
    }
  else
#endif
  if (!g_off)
    {
      /* Quadratic: even steps for the eye; 1 % duty at the bottom */

      int duty = 1 + (DUTY_MAX - 1) * g_level * g_level / 10000;

      putreg32((uint32_t)-PERIOD, TLDR);
      putreg32((uint32_t)(duty * PERIOD / 100 - PERIOD), TMAR);
      putreg32(0xfffffffe, TCRR);
      for (int i = 0; i < 1000 && getreg32(TWPS) != 0; i++)
        {
        }

      putreg32(TCLR_RUN, TCLR);
    }

  leave_critical_section(flags);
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
  FAR char *end;
  long v;

  memcpy(tmp, buf, n);
  tmp[n] = '\0';

  if (strncmp(tmp, "off", 3) == 0)
    {
      g_off = true;
    }
  else if (strncmp(tmp, "on", 2) == 0)
    {
      g_off = false;
    }
  else
    {
      v = strtol(tmp, &end, 10);
      if (end == tmp)
        {
          return -EINVAL;
        }

      g_level = v < 0 ? 0 : v > 100 ? 100 : (int)v;
    }

  bl_apply();
  return len;
}

static const struct file_operations g_bl_fops =
{
  .read  = bl_read,
  .write = bl_write,
};

int omap16xx_backlight_initialize(void)
{
  int duty;

  /* The loader leaves it running with a 200 count period */

  if (getreg32(TLDR) != (uint32_t)-PERIOD)
    {
      return -ENODEV;
    }

#ifdef TCLR_ON
  if (getreg32(TCLR) == TCLR_ON)
    {
      g_level = 100;
      return register_driver("/dev/backlight", &g_bl_fops, 0666, NULL);
    }
#endif

  if ((getreg32(TCLR) & 1) == 0)
    {
      return -ENODEV;
    }

  duty = ((int32_t)getreg32(TMAR) + PERIOD) * 100 / PERIOD;
  while (g_level < 100 &&
         1 + (DUTY_MAX - 1) * g_level * g_level / 10000 < duty)
    {
      g_level++;
    }

  return register_driver("/dev/backlight", &g_bl_fops, 0666, NULL);
}
