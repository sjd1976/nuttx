/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Power button, charger status and power off of the nuvi 350 and 200.  What
 * measures the battery differs: omap16xx_power350.c, omap16xx_power200.c.
 *
 *   button    350: GPIO1.3, 200: GPIO3.0 (0 = pressed)
 *   GPIO4.8   power hold: 0 switches the unit off when on battery
 *   GPIO4.14  status output of the charger chip, which works by itself: low =
 *             charging, high = finished, 1..2 Hz = temperature fault, 5..7 Hz
 *             = battery fault.  Low and high seen on a 200; the 350 only
 *             reports it (stat=), its gauge decides.
 *
 * /dev/power, read: one line "bat_mv= bat_pct= ext= chg_ma= key= presses=
 * longs= raw_mv= low= temp= chg= why= chg_s= stat=", then what only this unit
 * has.  bat_pct=-1, temp=-99: not known.  chg: off, wait, pause, charge, full
 * or fault.
 * write "off": switch off (returns with -EBUSY on external power).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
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
#include "omap16xx_power.h"

#ifdef CONFIG_ARCH_BOARD_NUVI200
#  define KEY_PORT   PWR_G3
#  define PIN_KEY    (1u << 0)
#else
#  define KEY_PORT   PWR_G1
#  define PIN_KEY    (1u << 3)
#endif

#define PIN_HOLD     (1u << 8)                   /* G4 */
#define PIN_STAT     (1u << 14)                  /* G4 */

#define POLL_MS      20
#define SHORT_MS     1000
#define LONG_MS      1500
#define STAT_WINDOW  SEC2TICK(2)

struct pwr_s g_pwr =
{
  .pct = -1,
  .temp = TEMP_NONE,
  .chg = "off",
  .why = "-"
};

static bool g_key;
static uint32_t g_presses;
static uint32_t g_longs;

static bool key_down(void)
{
  return (getreg32(KEY_PORT + OMAP_GPIO_IN) & PIN_KEY) == 0;
}

int pwr_curve(const struct pwr_curve_s *t, int mv)
{
  if (mv <= t->mv)
    {
      return t->pct;
    }

  for (; t->pct < 100; t++)
    {
      if (mv < t[1].mv)
        {
          return t->pct + (mv - t->mv) * (t[1].pct - t->pct) /
                 (t[1].mv - t->mv);
        }
    }

  return 100;
}

/* Level changes in 2 s: 1..2 Hz gives 4..8, 5..7 Hz gives 20..28 */

static enum chgstat_e stat_from_edges(int edges, bool high)
{
  return edges == 0 ? (high ? CHGSTAT_DONE : CHGSTAT_CHARGE) :
         edges >= 3 && edges <= 10 ? CHGSTAT_TEMP :
         edges >= 16 && edges <= 32 ? CHGSTAT_BATTERY : CHGSTAT_ODD;
}

/* Two windows in a row must agree: a single change is no blinking */

static void stat_poll(void)
{
  static bool last;
  static int edges;
  static clock_t start;
  static enum chgstat_e before = CHGSTAT_WAIT;
  bool high = (getreg32(PWR_G4 + OMAP_GPIO_IN) & PIN_STAT) != 0;
  clock_t now = clock_systime_ticks();

  if (!g_pwr.ext)
    {
      g_pwr.stat = CHGSTAT_WAIT;
      before = CHGSTAT_WAIT;
      edges = 0;
      start = now;
      last = high;
      return;
    }

  edges += high != last;
  last = high;
  if (now - start >= STAT_WINDOW)
    {
      enum chgstat_e s = stat_from_edges(edges, high);

      if (s == before)
        {
          g_pwr.stat = s;
        }

      before = s;
      edges = 0;
      start = now;
    }
}

static void pwr_off(void)
{
  sync();
  while (key_down())
    {
      nxsig_usleep(20000);                       /* wait for the button */
    }

  nxsig_usleep(100000);
  up_irq_save();
  putreg32(2, OMAP_LASTTICK + 20);               /* no crash record */
  putreg32(PIN_HOLD, PWR_G4 + OMAP_GPIO_CLR);
  for (; ; )
    {
    }
}

static int pwr_thread(int argc, FAR char *argv[])
{
  int held = 0;

  for (int n = 0; ; n++)
    {
      g_pwr.ext = pwr_board_ext();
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

      stat_poll();
      if (n % (1000 / POLL_MS) == 0)
        {
          pwr_board_update();
          if (g_pwr.low < 0)
            {
              pwr_off();
            }
        }

      nxsig_usleep(POLL_MS * 1000);
    }

  return 0;
}

static ssize_t pwr_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  static const char * const stats[] =
  {
    "wait", "low", "high", "slow", "fast", "odd"
  };

  char tmp[320];
  int low = g_pwr.low;
  int n = snprintf(tmp, sizeof(tmp),
                   "bat_mv=%d bat_pct=%d ext=%d chg_ma=%d key=%d "
                   "presses=%lu longs=%lu raw_mv=%d low=%d temp=%d "
                   "chg=%s why=%s chg_s=%d stat=%s",
                   g_pwr.mv, g_pwr.pct, g_pwr.ext, g_pwr.ma, g_key,
                   (unsigned long)g_presses, (unsigned long)g_longs,
                   g_pwr.raw_mv, low < 0 ? 0 : low, g_pwr.temp, g_pwr.chg,
                   g_pwr.why, g_pwr.chg_s, stats[g_pwr.stat]);

  n += pwr_board_extra(tmp + n, sizeof(tmp) - n - 1);
  tmp[n++] = '\n';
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
  int ret;

  if (len >= 3 && strncmp(buf, "off", 3) == 0)
    {
      if (pwr_board_ext())
        {
          return -EBUSY;
        }

      pwr_off();
    }

  if (len >= sizeof(tmp))
    {
      return -EINVAL;
    }

  memcpy(tmp, buf, len);
  tmp[len] = '\0';
  ret = pwr_board_write(tmp);
  return ret < 0 ? ret : (ssize_t)len;
}

static const struct file_operations g_pwr_fops =
{
  .read  = pwr_read,
  .write = pwr_write,
};

int omap16xx_power_initialize(void)
{
  int ret;

  ret = pwr_board_init();
  if (ret < 0)
    {
      return ret;
    }

  ret = kthread_create("power", 110, 2048, pwr_thread, NULL);
  if (ret < 0)
    {
      return ret;
    }

  return register_driver("/dev/power", &g_pwr_fops, 0666, NULL);
}
