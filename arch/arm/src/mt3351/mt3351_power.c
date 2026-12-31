/****************************************************************************
 * arch/arm/src/mt3351/mt3351_power.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Battery, charger and power key of the nuvi52 (behaviour of the stock
 * firmware, LIVE-confirmed 2026-11-22 with baremetal/nuvi52/ramprog/powertest.c):
 *   0x80061420  bit0 power key (0 = pressed), bit3 external power
 *   AUXADC 0x80034000: GPIO 53 low, wait ~56 us, +0/+4/+8 = 0,
 *     set bit ch in +4, wait +0xc bit0 clear, raw = +0x10 + 4*ch (10 bit),
 *     GPIO 53 high.  mV = (2800 raw + 512) / 1023; ch6 battery x2,
 *     ch7 other side of the 0.2 ohm sense resistor x2.
 * Without CONFIG_MT3351_CHARGER nothing here writes the charger or PMU
 * registers; with it, chg_update() drives CHGCON / CHGWDT (see below).
 *
 * /dev/power, read -> one text line:
 *   bat_mv=4100 bat_pct=92 ext=1 chg_ma=30 key=0 presses=3 longs=1 raw_mv=4105
 * bat_mv/bat_pct are smoothed (see bat_update), raw_mv is the last reading.
 * presses counts short presses (released < 1 s), longs counts holds that
 * reached 1.5 s (counted while still held).  low=N: low-battery shutdown in
 * N s (0 = none).
 *
 * Low-battery shutdown: on battery, a smoothed voltage below LOW_MV for
 * LOW_SECS starts an OFF_SECS countdown, then file systems are synced and
 * the unit is reset through the watchdog, which on battery switches it off
 * (on USB it would restart).  Plugging in, or the voltage recovering,
 * cancels it.  Stopping at LOW_MV keeps the cell above the pack's
 * protection cut-off, so the unit can sit unused for weeks and still charge.
 *
 * With CONFIG_MT3351_CHARGER the line ends in "chg=STATE why=REASON
 * chg_s= chg_now_ma= bat_now= ntc= vbus= chg_set_ma=" (STATE
 * off/pause/pre/charge/full/fault, see chg_update()); write "chgma N"
 * sets the normal charge current (50..450 mA, Garmin's steps), "nokick S"
 * (test) stops the charger watchdog kicks for S seconds, "hang S" (test)
 * stalls the power thread for S seconds (the 5 s guard must cut in).
 *
 * With CONFIG_MT3351_BATGAUGE bat_pct comes from the charge-counting gauge
 * (see gg_update()) and the line also has "soc_mah= cap_mah= load_ma="
 * (load_ma = ESTIMATED system current on battery); write "cap N" sets
 * the capacity in mAh (300..900, e.g. restored from a settings file).
 *
 * /dev/power, write "off": switch off now (see pwr_off(); on USB power
 * this restarts the unit, so the launcher only uses it on battery).
 * /dev/power, write "sim MV" (test): pretend to run on battery at MV mV;
 * "sim 0" ends it.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <unistd.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/wdog.h>
#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"

#define PSTAT      0x80061420u
#define PSTAT2     0x80061428u
#define CHGCON     0x80061378u           /* charger control (behind PKEY) */
#define CHGWDT     0x80061414u           /* charger watchdog kick */
#define PKEY       0x80061418u           /* write key 0xaf26 */
#define ADC(o)     (0x80034000u + (o))
#define DOUT1      0x80002310u
#define G53        (1u << 21)
#define TIMER2     0x8002a068u

#define POLL_MS    20
#define BAT_MS     1000                  /* battery sample period */
#define BAT_TC     32                    /* filter time constant, samples */
#define BAT_SETTLE 30                    /* samples ignored after plug/unplug */
#define BAT_RISE   30                    /* samples per +1 % while on USB */
#define LONG_MS    1500
#define LOW_MV     3450                  /* shut down below this ... */
#define LOW_MIN_MV 2000                  /* ... (lower = no valid reading) */
#define LOW_SECS   30                    /* ... for this long */
#define OFF_SECS   15                    /* warning before power-off */
#define SHORT_MS   1000

struct pwr_s
{
  int      bat_mv;                       /* filtered */
  int      bat_raw;                      /* last 4-sample reading */
  int      bat_pct;                      /* shown charge, -1 = not yet */
  int      chg_ma;
  bool     ext;
  bool     key;
  uint32_t presses;
  uint32_t longs;
  int      low;                          /* s until power-off, 0 = none */
  int      sim_mv;                       /* test: fake battery, 0 = off */
  int      chg;                          /* enum chg_e */
  int      chg_why;                      /* index into g_chg_why */
  int      chg_s;                        /* seconds in this charge */
  int      chg_ma_now;                   /* charger: sense - battery */
  int      bat_now;                      /* charger: last battery mV */
  int      ntc_mv;                       /* battery temperature sensor */
  int      vbus_mv;                      /* USB voltage */
  int      chg_code;                     /* normal charge current code */
  int      nokick;                       /* test: passes without kicks */
  int      hang_s;                       /* test: stall the thread once */
  int      guard_trips;                  /* charger cut by the 5 s guard */
  int      load_ma;                      /* gauge: estimated system load */
};

static struct pwr_s g_pwr;

extern mutex_t g_mt3351_adclock;         /* mt3351_touch.c */

static uint32_t adc_raw(int ch)
{
  uint32_t t;
  uint32_t v;

  modifyreg32(DOUT1, G53, 0);
  t = getreg32(TIMER2);
  while (getreg32(TIMER2) - t < 0x33)
    {
    }

  putreg32(0, ADC(0x00));
  putreg32(0, ADC(0x04));
  putreg32(0, ADC(0x08));
  putreg32(1u << ch, ADC(0x04));
  t = getreg32(TIMER2);
  while ((getreg32(ADC(0x0c)) & 1) && getreg32(TIMER2) - t < 9141)
    {
    }

  v = getreg32(ADC(0x10 + 4 * ch)) & 0x3ff;
  modifyreg32(DOUT1, 0, G53);
  return v;
}

static int adc_mv(int ch, int mul)
{
  uint32_t sum = 0;
  uint32_t lo = UINT32_MAX;
  uint32_t hi = 0;

  /* The highest and lowest of the four are dropped: single readings can be
   * far off (seen live: 4510 mV on a 4154 mV battery).
   */

  for (int i = 0; i < 4; i++)
    {
      uint32_t v;

      nxmutex_lock(&g_mt3351_adclock);               /* touch uses the ADC */
      v = adc_raw(ch);
      nxmutex_unlock(&g_mt3351_adclock);

      sum += v;
      lo = v < lo ? v : lo;
      hi = v > hi ? v : hi;
    }

  return (int)((2800u * ((sum - lo - hi) / 2) + 512) / 1023) * mul;
}

/* Li-ion open-circuit voltage -> charge (approximate, aged cell). */

static int bat_percent(int mv)
{
  static const short tab[][2] =
  {
    { 3400, 0 }, { 3500, 5 }, { 3600, 10 }, { 3650, 20 }, { 3700, 30 },
    { 3750, 40 }, { 3800, 50 }, { 3900, 65 }, { 4000, 80 }, { 4100, 90 },
    { 4200, 100 }
  };

  if (mv <= tab[0][0])
    {
      return 0;
    }

  for (int i = 1; i < 11; i++)
    {
      if (mv <= tab[i][0])
        {
          return tab[i - 1][1] + (mv - tab[i - 1][0]) *
                 (tab[i][1] - tab[i - 1][1]) / (tab[i][0] - tab[i - 1][0]);
        }
    }

  return 100;
}

/* The cell voltage is only a rough charge gauge: it rises while the
 * charger pushes current in, sags under load (backlight, GPS) and the
 * 13-year-old cell has a high internal resistance.  So the shown
 * percentage is smoothed and only moves the way it physically can:
 *   - a ~30 s exponential filter on the voltage;
 *   - on battery it never goes up (no load-recovery bounces);
 *   - on USB it only goes up, at most 1 % per 30 s (charging inflates
 *     the voltage), and tops out at 100 when the reading says so;
 *   - for 30 s after plugging in or out it holds, then resyncs the
 *     filter (an unplug drops an inflated value to the real one).
 */

static void bat_update(void)
{
  static int filt = -1;                  /* mV << 8 */
  static int settle;
  static int rise;
  static bool last_ext;
  int b = g_pwr.sim_mv ? g_pwr.sim_mv : adc_mv(6, 2);
  int s = g_pwr.sim_mv ? g_pwr.sim_mv : adc_mv(7, 2);
  int p;

  g_pwr.bat_raw = b;
  g_pwr.chg_ma  = (s - b) * 5 > 0 ? (s - b) * 5 : 0;

  if (g_pwr.ext != last_ext)
    {
      last_ext = g_pwr.ext;
      settle = BAT_SETTLE;
      rise = 0;
    }

  if (settle > 0)
    {
      if (--settle == 0)
        {
          filt = -1;                     /* resync on the next sample */
        }

      if (g_pwr.bat_pct >= 0)
        {
          return;                        /* hold the shown value */
        }
    }

  if (filt < 0)
    {
      filt = b << 8;
    }
  else
    {
      filt += ((b << 8) - filt) / BAT_TC;
    }

  g_pwr.bat_mv = filt >> 8;
#ifndef CONFIG_MT3351_BATGAUGE
  p = bat_percent(g_pwr.bat_mv);

  if (g_pwr.bat_pct < 0)
    {
      g_pwr.bat_pct = p;
    }
  else if (!g_pwr.ext)
    {
      if (p < g_pwr.bat_pct)
        {
          g_pwr.bat_pct = p;
        }
    }
  else if (p > g_pwr.bat_pct && ++rise >= BAT_RISE)
    {
      rise = 0;
      g_pwr.bat_pct++;
    }
#else
  UNUSED(p);
  UNUSED(rise);
#endif
}

#ifdef CONFIG_MT3351_CHARGER
/****************************************************************************
 * Battery charger (on-chip, PMU block 0x80061340..):
 *
 *   CHGCON 0x80061378: bit 1 enable, bits 8:5 current code
 *     (0..9 = 50, 88, 150, 225, 300, 450, 650, 800, 900, 1000 mA),
 *     written as PKEY = 0, 0xaf26, value, 0 with interrupts off.
 *   CHGWDT 0x80061414: kicked every pass (0xa250, ~110 us, 0xa251);
 *     0xa256 when stopping.  NOT a usable watchdog with Garmin's setting:
 *     live 2026-12-17 the charger kept charging 150 s without kicks.
 *     A system reset does switch the charger off (CHGCON back to 0x3800),
 *     and the 10 s hardware watchdog (MT3351_WDT_KEEPALIVE) resets a
 *     hung system; g_chg_guard switches the charger off from the timer
 *     interrupt if this charging logic stops running for 5 s.
 *   PSTAT 0x80061420: bit 3 USB power; bit 13 = battery deeply discharged,
 *     bit 12 = pre-charge range; bits 15, 2, 1 = faults.
 *   PSTAT2 0x80061428 bits 1:0 = 3: charger off for this pass (Garmin).
 *   ADC ch0 = battery temperature sensor, charge only at 484..1481 mV;
 *   ch8 x5 = USB voltage, charge only at 4.0..6.0 V.
 *
 * Garmin wakes a deeply discharged pack with 50 mA (max 30 min), then
 * charges at up to 450 mA (max 8 h).  Live 2026-12-17: a pack at 1.05 V
 * (protection open) woke in 1 s and left pre-charge after 3.6 min.
 * The charge current reading (sense - battery) is only meaningful in
 * normal charging; pre-charge bypasses the sense resistor.
 ****************************************************************************/

#define CHG_PASS_MS   500
#define CHG_PRE_MAX   (30 * 60 * 1000)
#define CHG_TOTAL_MAX (8 * 60 * 60 * 1000)
#define CHG_CODE_PRE  0                  /* 50 mA */
#define CHG_CODE_CC   5                  /* 450 mA (Garmin's limit) */
#define CHG_FULL_MV   4150
#define CHG_FULL_MA   45
#define CHG_FULL_MS   30000
#define CHG_RESTART_MV 4000
#define CHG_MAX_MV    4250
#define CHG_MAX_MA    700
#define CHG_OV_COUNT  3                  /* this many readings above MAX_MV, */
#define CHG_OV_GAP_MS 60000              /* none this far apart = fault */
#define CHG_LOW_COUNT 10                 /* readings below RESTART_MV */
#define CHG_AVG       8                  /* passes, for the "full" check */

enum chg_e
{
  CHG_OFF = 0,                           /* no USB power */
  CHG_PAUSE,                             /* a condition failed this pass */
  CHG_PRE,
  CHG_CC,
  CHG_FULL,
  CHG_FAULT                              /* latched until USB is unplugged */
};

static const char * const g_chg_name[] =
{
  "off", "pause", "pre", "charge", "full", "fault"
};

static const char * const g_chg_why[] =
{
  "-", "usb_voltage", "temperature", "status", "flag", "pre_timeout",
  "total_timeout", "over_voltage", "over_current"
};

static const short g_chg_ma_tab[] =
{
  50, 88, 150, 225, 300, 450, 650, 800, 900, 1000
};

static struct wdog_s g_chg_guard;

static bool g_chg_on;
static int  g_chg_code = -1;

static void chg_write(uint32_t v)
{
  irqstate_t flags = enter_critical_section();

  putreg32(0, PKEY);
  putreg32(0xaf26, PKEY);
  putreg32(v, CHGCON);
  putreg32(0, PKEY);
  leave_critical_section(flags);
}

static void chg_kick(void)
{
  uint32_t t;

  if (g_pwr.nokick > 0)                  /* test: let the watchdog expire */
    {
      g_pwr.nokick--;
      return;
    }

  putreg32(0xa250, CHGWDT);
  putreg32(0xa250, CHGWDT);
  t = getreg32(TIMER2);
  while (getreg32(TIMER2) - t < 105)    /* ~115 us */
    {
    }

  putreg32(0xa251, CHGWDT);
}

static void chg_guard_expired(wdparm_t arg)
{
  /* The power thread stopped: charger off (interrupt context). */

  putreg32(0xa256, CHGWDT);
  putreg32(0, PKEY);
  putreg32(0xaf26, PKEY);
  putreg32(getreg32(CHGCON) & ~2u, CHGCON);
  putreg32(0, PKEY);
  g_chg_on = false;
  g_pwr.guard_trips++;
}

static void chg_off(void)
{
  wd_cancel(&g_chg_guard);
  if (g_chg_on || (getreg32(CHGCON) & 2))
    {
      putreg32(0xa256, CHGWDT);
      chg_write(getreg32(CHGCON) & ~2u);
    }

  g_chg_on = false;
}

/* Current code + enable, like Garmin: the code only changes while the
 * charger is off.
 */

static void chg_on(int code)
{
  uint32_t v = getreg32(CHGCON);

  if (code != g_chg_code || ((v >> 5) & 0xf) != (uint32_t)code)
    {
      v &= ~2u;                          /* off while the code changes */
      v = (v & ~0x1e0u) | ((uint32_t)code << 5);
      chg_write(v);
      g_chg_code = code;
    }

  chg_kick();
  wd_start(&g_chg_guard, SEC2TICK(5), chg_guard_expired, 0);
  if (!(v & 2) || !g_chg_on)
    {
      chg_write(v | 2u);
    }

  g_chg_on = true;
}

static void chg_set(int state, int why)
{
  if (state != g_pwr.chg || why != g_pwr.chg_why)
    {
      if (state == CHG_FAULT || state == CHG_FULL || state == CHG_PRE ||
          (state == CHG_CC && g_pwr.chg != CHG_PAUSE) ||
          (state == CHG_PAUSE && g_pwr.chg != CHG_PAUSE))
        {
          syslog(state == CHG_FAULT ? LOG_WARNING : LOG_INFO,
                 "charger: %s%s%s\n", g_chg_name[state],
                 why ? " " : "", why ? g_chg_why[why] : "");
        }
    }

  g_pwr.chg = state;
  g_pwr.chg_why = why;
}

static void chg_update(void)
{
  static uint32_t pre_ms;
  static uint32_t total_ms;
  static uint32_t full_ms;
  static uint32_t ov_gap;
  static int ov;
  static int low;
  static int over;
  static int avg_mv = -1;                /* averages, x 16 */
  static int avg_ma;
  uint32_t ps = getreg32(PSTAT);
  int bat;
  int sense;
  int vbus;
  int ntc;
  int why = 0;

  if (!g_pwr.ext)                        /* unplugged: start over */
    {
      chg_off();
      g_pwr.chg_s = 0;
      pre_ms = total_ms = full_ms = 0;
      over = ov = low = 0;
      avg_mv = -1;
      chg_set(CHG_OFF, 0);
      return;
    }

  if (g_pwr.chg == CHG_FAULT)
    {
      chg_off();
      return;
    }

  vbus = adc_mv(8, 5);
  ntc = adc_mv(0, 1);
  bat = adc_mv(6, 2);
  sense = adc_mv(7, 2);
  g_pwr.vbus_mv = vbus;
  g_pwr.ntc_mv = ntc;
  g_pwr.bat_now = bat;
  g_pwr.chg_ma_now = (sense - bat) * 5;

  if (vbus < 4000 || vbus > 6000)
    {
      why = 1;
    }
  else if (ntc <= 483 || ntc > 1481)
    {
      why = 2;
    }
  else if (ps & 0x8006)
    {
      why = 3;
    }
  else if ((getreg32(PSTAT2) & 3) == 3 || (getreg32(PSTAT2) & 3) == 2)
    {
      why = 4;
    }

  /* Too high: stop at once, but call it a fault only when it comes back.
   * The readings need not follow each other: a real one drops as soon as
   * the charger is off.
   */

  if (bat > CHG_MAX_MV)
    {
      chg_off();
      ov_gap = 0;
      if (++ov >= CHG_OV_COUNT)
        {
          chg_set(CHG_FAULT, 7);
          return;
        }

      why = 7;
    }
  else if (ov > 0 && (ov_gap += CHG_PASS_MS) >= CHG_OV_GAP_MS)
    {
      ov = 0;
    }

  if (why != 0)
    {
      chg_off();
      if (g_pwr.chg != CHG_FULL)          /* full stays full */
        {
          chg_set(CHG_PAUSE, why);
        }

      return;
    }

  if (ps & 0x3000)                       /* deeply discharged: wake it */
    {
      pre_ms += CHG_PASS_MS;
      g_pwr.chg_s = pre_ms / 1000;
      if (pre_ms > CHG_PRE_MAX)
        {
          chg_off();
          chg_set(CHG_FAULT, 5);
          return;
        }

      chg_on(CHG_CODE_PRE);
      chg_set(CHG_PRE, 0);
      return;
    }

  if (g_pwr.chg == CHG_FULL)
    {
      low = bat < CHG_RESTART_MV ? low + 1 : 0;
      if (low < CHG_LOW_COUNT)
        {
          chg_off();
          return;                        /* stays full */
        }

      total_ms = full_ms = 0;            /* recharge */
      low = 0;
      avg_mv = -1;
    }

  total_ms += CHG_PASS_MS;
  g_pwr.chg_s = total_ms / 1000;
  if (total_ms > CHG_TOTAL_MAX)
    {
      chg_off();
      chg_set(CHG_FAULT, 6);
      return;
    }

  int ma = (sense - bat) * 5;

  over = g_chg_on && ma > CHG_MAX_MA ? over + 1 : 0;
  if (over >= 6)                          /* 3 s */
    {
      chg_off();
      chg_set(CHG_FAULT, 8);
      return;
    }

  /* Full: judged on averages.  One ADC step is ~5 mV and ~27 mA here, so
   * single readings hop across both limits.
   */

  if (g_chg_on)
    {
      if (avg_mv < 0)
        {
          avg_mv = bat * 16;
          avg_ma = ma * 16;
        }

      avg_mv += (bat * 16 - avg_mv) / CHG_AVG;
      avg_ma += (ma * 16 - avg_ma) / CHG_AVG;
      full_ms = avg_mv >= CHG_FULL_MV * 16 && avg_ma < CHG_FULL_MA * 16 ?
                full_ms + CHG_PASS_MS : 0;
    }

  if (full_ms >= CHG_FULL_MS)
    {
      chg_off();
      chg_set(CHG_FULL, 0);
      return;
    }

  chg_on(g_pwr.chg_code);
  chg_set(CHG_CC, 0);
}
#endif


#ifdef CONFIG_MT3351_BATGAUGE
/****************************************************************************
 * Charge-counting battery gauge.
 *
 * The cell voltage alone is a poor gauge for this old pack (internal
 * resistance ~0.37 ohm, measured: it reads ~0.15 V high while charging at
 * 0.4 A and sags as much under load).  So the charge is counted:
 *   - on USB the system runs from USB; the battery gets the measured
 *     charge current (normal charging, x 0.97 efficiency) or ~50 mA in
 *     pre-charge;
 *   - on battery the discharge current cannot be measured (the sense
 *     resistor is in the charge path only), so it is ESTIMATED from what
 *     is switched on: base load + backlight (from the PWM duty) + GPS
 *     power pin + audio.  The GG_*_MA values are estimates.
 * Anchors: the charger reporting "full" sets the count to the capacity;
 * a deeply discharged pack (pre-charge) or the low-battery shutdown sets
 * it to 0.  Charge counted from empty to full (or used from full to empty)
 * teaches the capacity (50 % blend, 300..900 mAh).  On battery the count
 * is nudged toward the voltage-implied charge (voltage + estimated load x
 * resistance) by at most 0.5 % per minute (5 %/min if > 25 % apart).
 * State is kept in RAM at GG_ADDR (survives a watchdog reset, not a power
 * cut: then it restarts from the voltage).  Units: mA*s.
 ****************************************************************************/

#define GG_ADDR      0x11ef0400u          /* non-cacheable, survives WDT */
#define GG_MAGIC     0x47415547u          /* "GAUG" */
#define GG_R_MOHM    370                  /* measured 2026-12-17 */
#define GG_CAP_MAH   600                  /* 830 mAh nominal, aged */
#define GG_CAP_MIN   300
#define GG_CAP_MAX   900
#define GG_EFF_PCT   97                   /* charge efficiency */
#define GG_PRE_MA    50
#define GG_BASE_MA   110                  /* estimate: CPU, LCD, USB off */
#define GG_BL_MA     60                   /* estimate: backlight, level 50 */
#define GG_GPS_MA    35                   /* estimate: GPS core powered */
#define GG_AUDIO_MA  40                   /* estimate: audio playing */
#define GG_SHOW_S    10                   /* shown % moves 1 per 10 s */
#define GG_SETTLE_S  30                   /* no voltage nudge after unplug */
#define PWM_CH0_DATA 0x8002b030u          /* backlight duty pattern */
#define PWM_CH1_DATA 0x8002b070u          /* backlight current limit */
#define GPS_EN       (1u << 28)           /* GPIO 60 in DOUT1 */
#define MAS(mah)     ((int32_t)(mah) * 3600)

struct gauge_s
{
  uint32_t magic;
  int32_t  soc;                           /* charge in the cell */
  int32_t  cap;                           /* learned capacity */
  int32_t  since_low;                     /* charged since empty, -1 none */
  int32_t  since_full;                    /* used since full, -1 none */
  uint32_t check;
};

static struct gauge_s g_gg;
static bool g_gg_valid;

static uint32_t gg_check(const struct gauge_s *g)
{
  return (g->magic ^ (uint32_t)g->soc * 3u ^ (uint32_t)g->cap * 5u ^
          (uint32_t)g->since_low * 7u ^ (uint32_t)g->since_full * 11u) +
         0x5a17c3e1u;
}

static void gg_save(void)
{
  volatile struct gauge_s *ram = (volatile struct gauge_s *)GG_ADDR;

  g_gg.magic = GG_MAGIC;
  g_gg.check = gg_check(&g_gg);
  ram->magic = g_gg.magic;
  ram->soc = g_gg.soc;
  ram->cap = g_gg.cap;
  ram->since_low = g_gg.since_low;
  ram->since_full = g_gg.since_full;
  ram->check = g_gg.check;
}

static bool gg_load(void)
{
  volatile struct gauge_s *ram = (volatile struct gauge_s *)GG_ADDR;
  struct gauge_s g;

  g.magic = ram->magic;
  g.soc = ram->soc;
  g.cap = ram->cap;
  g.since_low = ram->since_low;
  g.since_full = ram->since_full;
  g.check = ram->check;
  if (g.magic != GG_MAGIC || g.check != gg_check(&g) ||
      g.cap < MAS(GG_CAP_MIN) || g.cap > MAS(GG_CAP_MAX) ||
      g.soc < 0 || g.soc > g.cap)
    {
      return false;
    }

  g_gg = g;
  return true;
}

static int bits64(uint32_t lo, uint32_t hi)
{
  int n = 0;

  for (; lo; lo &= lo - 1)
    {
      n++;
    }

  for (; hi; hi &= hi - 1)
    {
      n++;
    }

  return n;
}

/* Estimated system current on battery, mA. */

static int gg_load_ma(void)
{
  int b0 = bits64(getreg32(PWM_CH0_DATA), getreg32(PWM_CH0_DATA + 4));
  int b1 = bits64(getreg32(PWM_CH1_DATA), getreg32(PWM_CH1_DATA + 4));
  int ma = GG_BASE_MA;

  /* LED current ~ ch0 duty x (64 - ch1 bits); level <= 50 has 38 ch1
   * bits (60 %), level 100 has 7 (11 %) = ~2.2x brighter.
   */

  ma += GG_BL_MA * b0 * (64 - b1) / (64 * 26);
  if (getreg32(DOUT1) & GPS_EN)
    {
      ma += GG_GPS_MA;
    }

  if (mt3351_pcm_busy())
    {
      ma += GG_AUDIO_MA;
    }

  return ma;
}

/* Cell voltage corrected for the current through the internal resistance
 * = approximate open-circuit voltage.
 */

static int gg_ocv(int mv, int load_ma)
{
  if (!g_pwr.ext)
    {
      return mv + load_ma * GG_R_MOHM / 1000;
    }

  if (g_pwr.chg == CHG_CC && g_pwr.chg_ma_now > 0)
    {
      return mv - g_pwr.chg_ma_now * GG_R_MOHM / 1000;
    }

  if (g_pwr.chg == CHG_PRE)
    {
      return mv - GG_PRE_MA * GG_R_MOHM / 1000;
    }

  return mv;
}

static void gg_learn(int32_t measured)
{
  if (measured < MAS(GG_CAP_MIN) / 2)
    {
      return;                             /* too little to say anything */
    }

  if (measured < MAS(GG_CAP_MIN))
    {
      measured = MAS(GG_CAP_MIN);
    }
  else if (measured > MAS(GG_CAP_MAX))
    {
      measured = MAS(GG_CAP_MAX);
    }

  g_gg.cap = (g_gg.cap + measured) / 2;
  syslog(LOG_INFO, "gauge: capacity %ld mAh (measured %ld)\n",
         (long)(g_gg.cap / 3600), (long)(measured / 3600));
}

/* Called when the low-battery shutdown starts: this is "empty". */

static void gg_empty(void)
{
  if (!g_gg_valid)
    {
      return;
    }

  if (g_gg.since_full >= 0)
    {
      gg_learn(g_gg.since_full);
    }

  g_gg.soc = 0;
  g_gg.since_low = 0;
  g_gg.since_full = -1;
  gg_save();
}

static void gg_init(int ocv)
{
  if (g_gg.cap < MAS(GG_CAP_MIN) || g_gg.cap > MAS(GG_CAP_MAX))
    {
      g_gg.cap = MAS(GG_CAP_MAH);
    }

  g_gg.soc = (int32_t)((int64_t)g_gg.cap * bat_percent(ocv) / 100);
  g_gg.since_low = bat_percent(ocv) <= 10 ? g_gg.soc : -1;
  g_gg.since_full = bat_percent(ocv) >= 98 ? 0 : -1;
  g_gg_valid = true;
  syslog(LOG_INFO, "gauge: start at %d mV (ocv %d) = %ld mAh of %ld\n",
         g_pwr.bat_raw, ocv, (long)(g_gg.soc / 3600),
         (long)(g_gg.cap / 3600));
}

/* Every second (BAT_MS), after bat_update(). */

static void gg_update(void)
{
  static int last_chg = -1;
  static int show_s;
  static int bat_s;                       /* seconds on battery */
  int load = gg_load_ma();
  int32_t cur = 0;                        /* mA into the cell */
  int ocv;
  int pct;

  g_pwr.load_ma = load;
  if (g_pwr.sim_mv)                       /* test mode: voltage only */
    {
      g_pwr.bat_pct = bat_percent(g_pwr.sim_mv);
      return;
    }

  if (g_pwr.ext)
    {
      bat_s = 0;
      if (g_pwr.chg == CHG_CC && g_pwr.chg_ma_now > 0)
        {
          cur = g_pwr.chg_ma_now * GG_EFF_PCT / 100;
        }
      else if (g_pwr.chg == CHG_PRE)
        {
          cur = GG_PRE_MA;
        }
    }
  else
    {
      bat_s++;
      cur = -load;
    }

  ocv = gg_ocv(g_pwr.bat_raw, load);
  if (!g_gg_valid)
    {
      if (gg_load())
        {
          g_gg_valid = true;
          syslog(LOG_INFO, "gauge: kept %ld of %ld mAh over the reset\n",
                 (long)(g_gg.soc / 3600), (long)(g_gg.cap / 3600));
        }
      else
        {
          gg_init(ocv);
        }
    }

  if (g_pwr.chg == CHG_PRE)               /* deeply discharged = empty */
    {
      g_gg.soc = 0;
      g_gg.since_low = 0;
      g_gg.since_full = -1;
    }
  else if (g_pwr.chg == CHG_FULL && last_chg != CHG_FULL && last_chg >= 0)
    {
      if (g_gg.since_low >= 0)
        {
          gg_learn(g_gg.since_low);
        }

      g_gg.soc = g_gg.cap;
      g_gg.since_full = 0;
      g_gg.since_low = -1;
    }
  else
    {
      g_gg.soc += cur;
      if (cur > 0 && g_gg.since_low >= 0)
        {
          g_gg.since_low += cur;
        }
      else if (cur < 0 && g_gg.since_full >= 0)
        {
          g_gg.since_full -= cur;
        }

      if (!g_pwr.ext && bat_s > GG_SETTLE_S)
        {
          int32_t target = (int32_t)((int64_t)g_gg.cap *
                                     bat_percent(ocv) / 100);
          int32_t d = target - g_gg.soc;
          int32_t step = g_gg.cap / 200 / 60;   /* 0.5 % per minute */

          if (d > g_gg.cap / 4 || d < -g_gg.cap / 4)
            {
              step *= 10;
            }

          g_gg.soc += d > step ? step : d < -step ? -step : d;
        }

      if (g_gg.soc < 0)
        {
          g_gg.soc = 0;
        }
      else if (g_gg.soc > g_gg.cap)
        {
          g_gg.soc = g_gg.cap;
        }
    }

  last_chg = g_pwr.chg;
  gg_save();

  pct = (int)(((int64_t)g_gg.soc * 100 + g_gg.cap / 2) / g_gg.cap);
  if (g_pwr.bat_pct < 0)
    {
      g_pwr.bat_pct = pct;
    }
  else if (++show_s >= GG_SHOW_S && pct != g_pwr.bat_pct)
    {
      show_s = 0;
      g_pwr.bat_pct += pct > g_pwr.bat_pct ? 1 : -1;
    }
}
#endif

/* Switch off: on battery a watchdog reset leaves the power unlatched, so
 * the unit stays off until the power button is pressed; on USB power it
 * restarts (callers check ext first).
 */

static void pwr_off(void)
{
  sync();
  mt3351_backlight_set(0);
  up_systemreset();
}

/* Once per battery sample: the low-battery countdown (see the header). */

static void low_update(void)
{
  static int lowcnt;

  if (!g_pwr.ext && g_pwr.bat_mv >= LOW_MIN_MV && g_pwr.bat_mv < LOW_MV)
    {
      lowcnt++;
    }
  else
    {
      if (g_pwr.low > 0)
        {
          syslog(LOG_WARNING, "power: low-battery shutdown cancelled\n");
        }

      lowcnt = 0;
      g_pwr.low = 0;
      return;
    }

  if (lowcnt == LOW_SECS)
    {
#ifdef CONFIG_MT3351_BATGAUGE
      gg_empty();
#endif
      g_pwr.low = OFF_SECS;
      syslog(LOG_WARNING, "power: battery low (%d mV), off in %d s\n",
             g_pwr.bat_mv, OFF_SECS);
    }
  else if (g_pwr.low > 0 && --g_pwr.low == 0)
    {
      syslog(LOG_WARNING, "power: battery low, switching off\n");
      pwr_off();
    }
}

static int pwr_thread(int argc, FAR char *argv[])
{
  int held_ms = 0;
  int bat_ms = BAT_MS;
  bool long_done = false;
#ifdef CONFIG_MT3351_CHARGER
  int chg_ms = 0;
#endif

  for (; ; )
    {
      bool key = (getreg32(PSTAT) & 1) == 0;

      g_pwr.ext = g_pwr.sim_mv == 0 && (getreg32(PSTAT) & 8) != 0;
      if (key)
        {
          held_ms += POLL_MS;
          if (held_ms >= LONG_MS && !long_done)
            {
              g_pwr.longs++;
              long_done = true;
            }
        }
      else if (g_pwr.key)
        {
          if (held_ms >= 40 && held_ms < SHORT_MS)   /* 40 ms debounce */
            {
              g_pwr.presses++;
            }

          held_ms = 0;
          long_done = false;
        }

      g_pwr.key = key;

      bat_ms += POLL_MS;
      if (bat_ms >= BAT_MS)
        {
          bat_ms = 0;
          bat_update();
#ifdef CONFIG_MT3351_BATGAUGE
          gg_update();
#endif
          low_update();
        }

#ifdef CONFIG_MT3351_CHARGER
      if (g_pwr.hang_s > 0)
        {
          int s = g_pwr.hang_s;

          g_pwr.hang_s = 0;
          nxsig_sleep(s);
        }

      chg_ms += POLL_MS;
      if (chg_ms >= CHG_PASS_MS)
        {
          chg_ms = 0;
          chg_update();
        }
#endif

      nxsig_usleep(POLL_MS * 1000);
    }

  return 0;
}

static ssize_t pwr_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char tmp[440];
  int n;

  if (filep->f_pos > 0)
    {
      return 0;
    }

  n = snprintf(tmp, sizeof(tmp),
               "bat_mv=%d bat_pct=%d ext=%d chg_ma=%d key=%d presses=%lu "
               "longs=%lu raw_mv=%d low=%d\n", g_pwr.bat_mv, g_pwr.bat_pct,
               g_pwr.ext, g_pwr.chg_ma, g_pwr.key,
               (unsigned long)g_pwr.presses, (unsigned long)g_pwr.longs,
               g_pwr.bat_raw, g_pwr.low);
#ifdef CONFIG_MT3351_CHARGER
  n += snprintf(tmp + n - 1, sizeof(tmp) - n + 1,
                " chg=%s why=%s chg_s=%d chg_now_ma=%d bat_now=%d ntc=%d "
                "vbus=%d chg_set_ma=%d chgcon=%04lx guard=%d\n",
                g_chg_name[g_pwr.chg], g_chg_why[g_pwr.chg_why], g_pwr.chg_s,
                g_pwr.chg_ma_now, g_pwr.bat_now, g_pwr.ntc_mv, g_pwr.vbus_mv,
                g_chg_ma_tab[g_pwr.chg_code],
                (unsigned long)getreg32(CHGCON), g_pwr.guard_trips) - 1;
#endif
#ifdef CONFIG_MT3351_BATGAUGE
  n += snprintf(tmp + n - 1, sizeof(tmp) - n + 1,
                " soc_mah=%ld cap_mah=%ld load_ma=%d\n",
                (long)(g_gg.soc / 3600), (long)(g_gg.cap / 3600),
                g_pwr.load_ma) - 1;
#endif
  if ((size_t)n > len)
    {
      n = len;
    }

  memcpy(buf, tmp, n);
  filep->f_pos = n;
  return n;
}

/* Collects a line (NSH's echo writes word by word), then acts on it. */

static ssize_t pwr_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  static char line[24];
  static size_t used;

  for (size_t i = 0; i < len; i++)
    {
      if (buf[i] != '\n' && buf[i] != '\r')
        {
          if (used < sizeof(line) - 1)
            {
              line[used++] = buf[i];
            }

          continue;
        }

      line[used] = '\0';
      used = 0;
#ifdef CONFIG_MT3351_CHARGER
      if (strncmp(line, "chgma ", 6) == 0)          /* normal charge mA */
        {
          int ma = atoi(line + 6);
          int c = 0;

          while (c < CHG_CODE_CC && g_chg_ma_tab[c + 1] <= ma)
            {
              c++;
            }

          g_pwr.chg_code = c;
          syslog(LOG_INFO, "charger: normal charge %d mA\n",
                 g_chg_ma_tab[c]);
        }
#ifdef CONFIG_MT3351_BATGAUGE
      else if (strncmp(line, "cap ", 4) == 0)       /* learned capacity */
        {
          int mah = atoi(line + 4);

          if (mah >= GG_CAP_MIN && mah <= GG_CAP_MAX)
            {
              irqstate_t flags = enter_critical_section();

              g_gg.soc = (int32_t)((int64_t)g_gg.soc * mah /
                                   (g_gg.cap ? g_gg.cap / 3600 : mah));
              g_gg.cap = MAS(mah);
              if (g_gg.soc > g_gg.cap)
                {
                  g_gg.soc = g_gg.cap;
                }

              leave_critical_section(flags);
              syslog(LOG_INFO, "gauge: capacity set to %d mAh\n", mah);
            }
        }
#endif
      else if (strncmp(line, "hang ", 5) == 0)      /* test: the guard */
        {
          g_pwr.hang_s = atoi(line + 5);
          syslog(LOG_WARNING, "power: thread stalls for %d s\n",
                 g_pwr.hang_s);
        }
      else if (strncmp(line, "nokick ", 7) == 0)    /* test */
        {
          g_pwr.nokick = atoi(line + 7) * 1000 / CHG_PASS_MS;
          syslog(LOG_WARNING, "charger: no watchdog kicks for %d s\n",
                 atoi(line + 7));
        }
      else
#endif
      if (strcmp(line, "off") == 0)
        {
          syslog(LOG_WARNING, "power: switching off (%s)\n",
                 g_pwr.ext ? "on USB: restarts" : "on battery");
          pwr_off();
        }
      else if (strncmp(line, "sim", 3) == 0)
        {
          g_pwr.sim_mv = atoi(line + 3);
          syslog(LOG_INFO, "power: simulated battery %d mV\n",
                 g_pwr.sim_mv);
        }
    }

  return len;
}

static const struct file_operations g_pwr_fops =
{
  .read  = pwr_read,
  .write = pwr_write,
};

int mt3351_power_initialize(void)
{
  int ret;

  g_pwr.bat_pct = -1;
#ifdef CONFIG_MT3351_CHARGER
  while (g_pwr.chg_code < CHG_CODE_CC &&
         g_chg_ma_tab[g_pwr.chg_code + 1] <= CONFIG_MT3351_CHARGER_MA)
    {
      g_pwr.chg_code++;                  /* 0 = 50 mA .. 5 = 450 mA */
    }
#endif
  g_pwr.ext = (getreg32(PSTAT) & 8) != 0;
  bat_update();
#ifdef CONFIG_MT3351_BATGAUGE
  gg_update();
#endif
  ret = register_driver("/dev/power", &g_pwr_fops, 0666, NULL);
  if (ret < 0)
    {
      return ret;
    }

  ret = kthread_create("power", 100, 1536, pwr_thread, NULL);
  return ret < 0 ? ret : OK;
}
