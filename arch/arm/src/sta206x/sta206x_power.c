/****************************************************************************
 * arch/arm/src/sta206x/sta206x_power.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * /dev/power: one text line in the nuvi52 format (nuvihome parses it):
 *   bat_mv=N bat_pct=N ext=0|1 chg_ma=N key=0|1 presses=N longs=N raw_mv=N low=0|1
 * Battery = PMIC ADC input 9, mV = raw * 6000 / 1024 (live: 4060 mV);
 * external power = PMIC reg 0x01 bit 7; power key = GPIO 14 active high.
 * A kthread polls the key every 50 ms (presses = released < 1 s, longs =
 * held >= 1.5 s, counted once while held) and the battery every 5 s.
 * Charger: READ-ONLY, like the stock navigator (
 * the loader configures the charger at every boot - 0x01=0x61, 0x04=0xb1,
 * 0x05=0x86, 0x06=0xb8 on PMIC variant 3 - and nothing changes it later;
 * charging and the NTC cut-offs run in hardware).  Decode (TPS6507x-like):
 *   0x00 variant: != 0 -> variant 3 (this unit, reg0 = 4)
 *   0x01 PPATH1 b7 external power (Garmin polls this bit)
 *   0x03 CHGCONFIG0 b5 thermal suspend, b4 termination, b2/b1 timeouts
 *   0x04 CHGCONFIG1 b0 charger enable
 *   0x06 CHGCONFIG3 charger active = b0 on variant 3, b1 on variants 1/2
 *   ADC ch5 charge current, mA = raw * 500 >> 10 (Garmin's scaling)
 * Battery % = our own Li-ion curve (mv_to_pct).  low=N (nuvi52 ABI): low-battery
 * shutdown in N s, 0 = none.  On battery below LOW_MV for LOW_SECS a
 * OFF_SECS countdown starts, then board_power_off(); external power or
 * the voltage recovering cancels it.  LOW_MV = 3300 mV: Garmin's loader
 * refuses to boot below it.
 * Write "off": power off now (board_power_off; on USB power the loader
 * restarts the unit at once, so the launcher only uses it on battery).
 * Appended to the line: chg=off|charge|full|pause|fault why=... chg_s=N
 * mv10=N (battery 0.1 mV, 16-sample mean) wfi=0|1.
 * Write "wfi 0|1": idle WFI off/on at run time (power measurements).
 ****************************************************************************/

#include <nuttx/config.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <nuttx/board.h>
#include <nuttx/fs/fs.h>
#include <syslog.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"
#include "sta206x_pmic.h"

#define KEY_POLL_MS  50
#define SHORT_MS     1000
#define LONG_MS      1500
#define BAT_EVERY    (5000 / KEY_POLL_MS)
#define LOW_MV       3300
#define LOW_MIN_MV   2000                        /* below: no valid reading */
#define LOW_SECS     30
#define OFF_SECS     15

#ifdef CONFIG_STA206X_IDLE_WFI
extern volatile bool g_sta206x_idle_wfi;
#endif

static struct
{
  int      bat_mv;
  int      bat_pct;
  int      ext;
  int      chg_ma;
  int      low;
  int      variant3;
  int      key;
  uint32_t presses;
  uint32_t longs;
  const char *chg;
  const char *why;
  uint32_t chg_s;
  int      bat_mv10;                             /* 0.1 mV, 16-sample mean */
} g_pwr = { -1, -1, -1, 0, 0, 1, 0, 0, 0, "off", "-", 0, -10 };

static void chg_sample(void)
{
  int c0 = sta206x_pmic_read(0x03);
  int c1 = sta206x_pmic_read(0x04);
  int c3 = sta206x_pmic_read(0x06);

  if (c0 < 0 || c1 < 0 || c3 < 0 || g_pwr.ext < 0)
    {
      g_pwr.chg = "fault";
      g_pwr.why = "PMIC read failed";
    }
  else if (!g_pwr.ext)
    {
      g_pwr.chg = "off";
      g_pwr.why = "-";
    }
  else if (!(c1 & 1))
    {
      g_pwr.chg = "pause";
      g_pwr.why = "charger disabled";
    }
  else if (c0 & 0x06)
    {
      g_pwr.chg = "fault";
      g_pwr.why = "safety timer expired";
    }
  else if (c0 & 0x20)
    {
      g_pwr.chg = "pause";
      g_pwr.why = "battery temperature";
    }
  else if (c3 & (g_pwr.variant3 ? 0x01 : 0x02))
    {
      g_pwr.chg = "charge";
      g_pwr.why = "-";
    }
  else
    {
      g_pwr.chg = "full";                        /* enabled, not active */
      g_pwr.why = "-";
    }
}

/* Battery voltage (under load, as /dev/power reads it) -> charge.  A
 * generic Li-ion discharge shape scaled to this unit: about 4.05 V with a
 * full pack, empty at the 3.3 V low-battery cut-off.  Approximate; refine
 * from a full-discharge power test log (tools/nuvi1390/powerlog1390.py).
 */

static int mv_to_pct(int mv)
{
  static const short t[][2] =
  {
    {3300, 0}, {3450, 5}, {3550, 10}, {3640, 20}, {3700, 35},
    {3750, 50}, {3810, 65}, {3880, 80}, {3960, 92}, {4050, 100}
  };

  if (mv <= t[0][0])
    {
      return 0;
    }

  for (int i = 1; i < (int)(sizeof(t) / sizeof(t[0])); i++)
    {
      if (mv <= t[i][0])
        {
          return t[i - 1][1] + (mv - t[i - 1][0]) * (t[i][1] - t[i - 1][1]) /
                 (t[i][0] - t[i - 1][0]);
        }
    }

  return 100;
}

static void bat_sample(void)
{
  int sum = 0;
  int n = 0;

  /* 16 samples; the mean is kept below one LSB (5.86 mV) in bat_mv10 for
   * power measurements (tools/nuvi1390/powerlog1390.py).  bat_mv stays the
   * truncated value the percentage and the low-battery logic always used.
   */

  for (int i = 0; i < 16; i++)
    {
      int r = sta206x_pmic_adc(0xc0 | 9);
      if (r >= 0)
        {
          sum += r;
          n++;
        }
    }

  int r1 = sta206x_pmic_read(0x01);
  if (n)
    {
      g_pwr.bat_mv10 = (int)((int64_t)sum * 60000 / (1024 * n));
      g_pwr.bat_mv = (sum / n) * 6000 / 1024;
      g_pwr.bat_pct = mv_to_pct(g_pwr.bat_mv);
    }

  g_pwr.ext = r1 >= 0 ? (r1 >> 7) & 1 : -1;     /* Garmin: bit 7 */

  int c = sta206x_pmic_adc(0xc0 | 5);
  g_pwr.chg_ma = c >= 0 ? (c * 500) >> 10 : -1;
  chg_sample();
}

/* Once per second: the low-battery countdown (see the header). */

static void low_update(void)
{
  static int lowsecs;

  if (g_pwr.ext == 0 && g_pwr.bat_mv >= LOW_MIN_MV && g_pwr.bat_mv < LOW_MV)
    {
      lowsecs++;
    }
  else
    {
      if (g_pwr.low > 0)
        {
          syslog(LOG_WARNING, "power: low-battery shutdown cancelled\n");
        }

      lowsecs = 0;
      g_pwr.low = 0;
      return;
    }

  if (lowsecs == LOW_SECS)
    {
      g_pwr.low = OFF_SECS;
      syslog(LOG_WARNING, "power: battery low (%d mV), off in %d s\n",
             g_pwr.bat_mv, OFF_SECS);
    }
  else if (g_pwr.low > 0 && --g_pwr.low == 0)
    {
      syslog(LOG_WARNING, "power: battery low, switching off\n");
#ifdef CONFIG_BOARDCTL_POWEROFF
      board_power_off(0);
#endif
    }
}

static int pw_thread(int argc, FAR char *argv[])
{
  int held_ms = 0;
  bool long_done = false;
  int tick = 0;

  for (; ; )
    {
      if (tick-- <= 0)
        {
          bat_sample();
          tick = BAT_EVERY;
        }

      if (tick % (1000 / KEY_POLL_MS) == 0)
        {
          low_update();
        }

      if (strcmp(g_pwr.chg, "charge") == 0 && tick % (1000 / KEY_POLL_MS) == 0)
        {
          g_pwr.chg_s++;
        }
      else if (strcmp(g_pwr.chg, "off") == 0)
        {
          g_pwr.chg_s = 0;
        }

      int key = (getreg32(0x101e4000) >> 14) & 1;
      g_pwr.key = key;
      if (key)
        {
          held_ms += KEY_POLL_MS;
          if (held_ms >= LONG_MS && !long_done)
            {
              g_pwr.longs++;
              long_done = true;
            }
        }
      else
        {
          if (held_ms > 0 && held_ms < SHORT_MS)
            {
              g_pwr.presses++;
            }

          held_ms = 0;
          long_done = false;
        }

      nxsig_usleep(KEY_POLL_MS * 1000);
    }

  return 0;
}

static ssize_t pw_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char tmp[240];
  int k = snprintf(tmp, sizeof(tmp),
                   "bat_mv=%d bat_pct=%d ext=%d chg_ma=%d key=%d presses=%lu "
                   "longs=%lu raw_mv=%d low=%d chg=%s why=%s chg_s=%lu "
                   "mv10=%d wfi=%d\n",
                   g_pwr.bat_mv, g_pwr.bat_pct, g_pwr.ext, g_pwr.chg_ma,
                   g_pwr.key, (unsigned long)g_pwr.presses,
                   (unsigned long)g_pwr.longs, g_pwr.bat_mv, g_pwr.low,
                   g_pwr.chg, g_pwr.why,
                   (unsigned long)g_pwr.chg_s, g_pwr.bat_mv10,
#ifdef CONFIG_STA206X_IDLE_WFI
                   g_sta206x_idle_wfi ? 1 : 0
#else
                   0
#endif
                   );

  if (filep->f_pos >= k)
    {
      return 0;
    }

  k -= filep->f_pos;
  k = (size_t)k > len ? (int)len : k;
  memcpy(buf, tmp + filep->f_pos, k);
  filep->f_pos += k;
  return k;
}

static ssize_t pw_write(FAR struct file *filep, FAR const char *buf,
                        size_t len)
{
  if (len >= 3 && strncmp(buf, "off", 3) == 0)
    {
#ifdef CONFIG_BOARDCTL_POWEROFF
      syslog(LOG_INFO, "power: off requested\n");
      board_power_off(0);                      /* does not return */
#endif
      return -ENOSYS;
    }

#ifdef CONFIG_STA206X_IDLE_WFI
  if (len >= 5 && strncmp(buf, "wfi ", 4) == 0)
    {
      g_sta206x_idle_wfi = buf[4] != '0';      /* "wfi 0" / "wfi 1" */
      syslog(LOG_INFO, "power: idle WFI %s\n",
             g_sta206x_idle_wfi ? "on" : "off");
      return len;
    }
#endif

  return len;                                  /* "cap N" etc.: no gauge */
}

static const struct file_operations g_pw_fops =
{
  .read  = pw_read,
  .write = pw_write,
};

int sta206x_power_initialize(void)
{
  int v = sta206x_pmic_read(0x00);

  g_pwr.variant3 = v != 0;                         /* this unit: 4 */
  bat_sample();
  kthread_create("power", 100, 2048, pw_thread, NULL);
  return register_driver("/dev/power", &g_pw_fops, 0666, NULL);
}
