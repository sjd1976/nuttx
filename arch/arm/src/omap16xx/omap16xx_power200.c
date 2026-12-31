/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power200.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 200 power: switch (GPIO3.0, 0 = pushed), external power (GPIO2.11,
 * 0 = present) and power hold (GPIO4.8).  The battery voltage comes from the
 * GPS receiver, whose service writes "bat MILLIVOLTS" here.  GPIO3.9 (USB
 * current or charging, not known) stays high as the loader leaves it.
 *
 * /dev/power: the line of omap16xx_power.c; write "off" to switch off
 * (-EBUSY on external power).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"

#define G2           0xfffbec00
#define G3           0xfffbb400
#define G4           0xfffbbc00
#define PIN_KEY      (1u << 0)                   /* G3 */
#define PIN_NOEXT    (1u << 11)                  /* G2 */
#define PIN_HOLD     (1u << 8)                   /* G4 */

#define POLL_MS      20
#define SHORT_MS     1000
#define LONG_MS      1500
#define BAT_STALE    SEC2TICK(11 * 60)           /* measured every 10 min */

static bool g_key;
static uint32_t g_presses;
static uint32_t g_longs;
static int g_mv;
static clock_t g_mv_time;

static bool ext_power(void)
{
  return (getreg32(G2 + OMAP_GPIO_IN) & PIN_NOEXT) == 0;
}

static bool key_down(void)
{
  return (getreg32(G3 + OMAP_GPIO_IN) & PIN_KEY) == 0;
}

static int pct_from_mv(int mv)
{
  static const int16_t t[][2] =
  {
    {3300, 0}, {3500, 3}, {3600, 8}, {3690, 15}, {3740, 25}, {3780, 36},
    {3830, 48}, {3900, 60}, {3980, 72}, {4070, 84}, {4150, 95}, {4190, 100}
  };

  for (unsigned i = 0; i < sizeof(t) / sizeof(t[0]); i++)
    {
      if (mv < t[i][0])
        {
          return i == 0 ? 0 : t[i - 1][1] + (mv - t[i - 1][0]) *
                 (t[i][1] - t[i - 1][1]) / (t[i][0] - t[i - 1][0]);
        }
    }

  return 100;
}

static void pwr_off(void)
{
  sync();
  while (key_down())
    {
      nxsig_usleep(20000);
    }

  nxsig_usleep(100000);
  up_irq_save();
  putreg32(PIN_HOLD, G4 + OMAP_GPIO_CLR);
  for (; ; )
    {
    }
}

static int pwr_thread(int argc, FAR char *argv[])
{
  int held = 0;
  bool ext = ext_power();

  for (; ; )
    {
      if (ext_power() != ext)
        {
          ext = !ext;
          g_mv = 0;                    /* supply and battery differ */
        }

      g_key = key_down();
      if (g_key)
        {
          held += POLL_MS;
          if (held == LONG_MS)
            {
              g_longs++;
            }
        }
      else
        {
          if (held > POLL_MS && held < SHORT_MS)
            {
              g_presses++;
            }

          held = 0;
        }

      nxsig_usleep(POLL_MS * 1000);
    }

  return 0;
}

static ssize_t pwr_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char tmp[256];
  bool known = g_mv > 0 && clock_systime_ticks() - g_mv_time < BAT_STALE;
  bool ext = ext_power();
  int n;

  /* On external power the reading is the supply, not the charge */

  n = snprintf(tmp, sizeof(tmp),
               "bat_mv=%d bat_pct=%d ext=%d chg_ma=0 key=%d presses=%lu "
               "longs=%lu raw_mv=%d low=0 temp=-99 chgen=0 gauge=0 "
               "acr_mah=0 chg=off why=- chg_s=0 chg_now_ma=0\n",
               known ? g_mv : 0, known && !ext ? pct_from_mv(g_mv) : -1, ext,
               g_key, (unsigned long)g_presses, (unsigned long)g_longs,
               known ? g_mv : 0);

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

static ssize_t pwr_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  char tmp[16];
  int mv;

  if (len >= 3 && strncmp(buf, "off", 3) == 0)
    {
      if (ext_power())
        {
          return -EBUSY;
        }

      pwr_off();
    }

  if (len < 5 || len >= sizeof(tmp) || strncmp(buf, "bat ", 4) != 0)
    {
      return -EINVAL;
    }

  memcpy(tmp, buf, len);
  tmp[len] = '\0';
  mv = atoi(tmp + 4);
  if (mv < 0 || mv > 6000)
    {
      return -EINVAL;
    }

  g_mv = mv;
  g_mv_time = clock_systime_ticks();
  return len;
}

static const struct file_operations g_pwr_fops =
{
  .read  = pwr_read,
  .write = pwr_write,
};

int omap16xx_power_initialize(void)
{
  int ret;

  if ((getreg32(G3 + OMAP_GPIO_DIR) & PIN_KEY) == 0 ||
      (getreg32(G2 + OMAP_GPIO_DIR) & PIN_NOEXT) == 0 ||
      (getreg32(G4 + OMAP_GPIO_DIR) & PIN_HOLD) != 0)
    {
      return -ENODEV;
    }

  ret = register_driver("/dev/power", &g_pwr_fops, 0666, NULL);
  if (ret < 0)
    {
      return ret;
    }

  ret = kthread_create("power", 100, 2048, pwr_thread, NULL);
  return ret < 0 ? ret : OK;
}
