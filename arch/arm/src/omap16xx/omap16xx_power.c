/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Battery, charge enable, power button and power off of the nuvi 350.
 *
 *   GPIO1.3   power button (0 = pressed)
 *   GPIO1.2   charge enable (1 = the charger may run; it works by itself)
 *   GPIO2.11  USB power present
 *   GPIO3.7   1-Wire line of the battery gauge, a DS2740 (current and
 *             accumulated charge only)
 *   GPIO4.8   power hold: 0 switches the unit off when on battery
 *   ADC ch 2  second supply input, 0 when not connected
 *   Touch controller: battery voltage / 4 and a temperature diode
 *
 * Charging is allowed between TEMP_MIN and TEMP_MAX like in the stock
 * firmware, and additionally stops above VMAX_MV and after CHG_MAX_S.
 *
 * /dev/power, read: one line "bat_mv= bat_pct= ext= chg_ma= key= presses=
 * longs= raw_mv= low= temp= chgen= gauge= acr_mah= chg= why= chg_s=
 * chg_now_ma=" (chg_ma < 0: discharging).
 * write "off": switch off (returns with -EBUSY on external power).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>
#include <unistd.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"

#define G1           0xfffbe400
#define G2           0xfffbec00
#define G3           0xfffbb400
#define G4           0xfffbbc00
#define PIN_KEY      (1u << 3)                   /* G1 */
#define PIN_CHGEN    (1u << 2)                   /* G1 */
#define PIN_EXT      (1u << 11)                  /* G2 */
#define PIN_OW       (1u << 7)                   /* G3 */
#define PIN_HOLD     (1u << 8)                   /* G4 */

#define ADC_RESET    0xfffe6010
#define ADC_RSTDONE  0xfffe6014
#define ADC_STAT     0xfffe6018
#define ADC_MODE     0xfffe601c
#define ADC_CMD      0xfffe6020
#define ADC_CLKDIV   0xfffe6024
#define ADC_SETUP    0xfffe6030
#define ADC_DATA     0xfffe6034

#define POLL_MS      20
#define SHORT_MS     1000
#define LONG_MS      1500
#define TEMP_MIN     2                           /* C, as the stock firmware */
#define TEMP_MAX     43
#define TEMP_NONE    -99
#define VMAX_MV      4260                        /* charger must stop at 4.2 V */
#define VAGAIN_MV    4100
#define CHG_MAX_S    (10 * 3600)
#define AUX_BAT      0xa4                        /* touch controller inputs */
#define AUX_TEMP0    0x84
#define AUX_TEMP1    0xf4
#define LOW_MV       3450
#define LOW_MIN_MV   2500
#define LOW_SECS     30
#define OFF_SECS     15

struct pwr_s
{
  int      mv;                                   /* filtered */
  int      raw_mv;
  int      pct;                                  /* -1 = not known yet */
  int      ma;
  int      temp;                                 /* C */
  bool     gauge;                                /* gauge answers */
  bool     ext;
  bool     key;
  bool     chgen;
  uint32_t presses;
  uint32_t longs;
  int      low;
  int      acr;                                  /* gauge counter, mAh */
  int      chg_s;
  bool     stop;                                 /* voltage or time limit */
};

static struct pwr_s g_pwr =
{
  .pct = -1,
  .temp = TEMP_NONE
};

/* 1-Wire, bit times as in the stock firmware */

static void ow_low(void)
{
  putreg32(PIN_OW, G3 + OMAP_GPIO_CLR);
  putreg32(getreg32(G3 + OMAP_GPIO_DIR) & ~PIN_OW, G3 + OMAP_GPIO_DIR);
}

/* Drive high for a moment before letting go: the pull-up alone is slow */

static void ow_release(void)
{
  putreg32(PIN_OW, G3 + OMAP_GPIO_SET);
  putreg32(getreg32(G3 + OMAP_GPIO_DIR) | PIN_OW, G3 + OMAP_GPIO_DIR);
}

static bool ow_in(void)
{
  return (getreg32(G3 + OMAP_GPIO_IN) & PIN_OW) != 0;
}

static void us(uint32_t n)
{
  uint32_t t = getreg32(OMAP_TIMER1_READ);
  uint32_t load = getreg32(OMAP_TIMER1_LOAD) + 1;
  uint32_t left = n * (OMAP_TIMER_HZ / 1000000);

  while (left > 0)
    {
      uint32_t u = getreg32(OMAP_TIMER1_READ);
      uint32_t d = t >= u ? t - u : t + load - u;  /* counts down */

      t = u;
      left = d >= left ? 0 : left - d;
    }
}

static bool ow_reset(void)
{
  irqstate_t flags;
  bool present;

  ow_low();
  us(480);
  flags = enter_critical_section();
  ow_release();
  us(70);
  present = !ow_in();
  leave_critical_section(flags);
  us(410);
  return present;
}

static int ow_bit(int b)
{
  irqstate_t flags = enter_critical_section();
  int v;

  ow_low();
  us(b ? 5 : 61);
  ow_release();
  us(b ? 8 : 0);
  v = ow_in();
  leave_critical_section(flags);
  us(b ? 56 : 11);
  return v;
}

static uint8_t ow_byte(uint8_t out)
{
  uint8_t in = 0;

  for (int i = 0; i < 8; i++)
    {
      in |= ow_bit((out >> i) & 1) << i;
    }

  return in;
}

static bool gauge_read(FAR uint8_t *buf, int reg, int n)
{
  bool some = false;

  if (!ow_reset())
    {
      return false;
    }

  ow_byte(0xcc);                                 /* skip ROM */
  ow_byte(0x69);                                 /* read data */
  ow_byte(reg);
  for (int i = 0; i < n; i++)
    {
      buf[i] = ow_byte(0xff);
      some |= buf[i] != 0xff;
    }

  return some;
}

static int adc_read(int ch)
{
  putreg16(ch << 12 | 0x8000, ADC_CMD);
  for (int i = 0; i < 100000; i++)
    {
      if ((getreg16(ADC_STAT) & 1) != 0)
        {
          return getreg16(ADC_DATA) & 0x3ff;
        }
    }

  return -1;
}

static void adc_init(void)
{
  putreg16(2, ADC_RESET);
  for (int i = 0; i < 100000 && (getreg16(ADC_RSTDONE) & 1) == 0; i++)
    {
    }

  putreg16(getreg16(ADC_MODE) & 0xfffc, ADC_MODE);
  putreg16(getreg16(ADC_SETUP) | 8, ADC_SETUP);
  putreg16(0x40, ADC_CLKDIV);
}

/* Charge from the open circuit voltage of a lithium-ion cell */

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

static void battery_update(void)
{
  uint8_t r[4];
  int v;
  int t;

  /* 1.5625 uV and 6.25 uVh steps over 20 mOhm */

  g_pwr.gauge = gauge_read(r, 0x0e, sizeof(r));
  g_pwr.ma = g_pwr.gauge ? (int16_t)(r[0] << 8 | r[1]) * 100 / 1280 : 0;
  g_pwr.acr = g_pwr.gauge ? (int16_t)(r[2] << 8 | r[3]) * 10 / 32 : 0;

  v = omap16xx_touch_aux(AUX_BAT);               /* -1 while touched */
  if (v >= 0)
    {
      g_pwr.raw_mv = v * 4;
      g_pwr.mv = g_pwr.mv == 0 ? g_pwr.raw_mv :
                 (g_pwr.mv * 7 + g_pwr.raw_mv + 4) / 8;
      g_pwr.pct = g_pwr.mv < LOW_MIN_MV ? -1 :
                  pct_from_mv(g_pwr.mv - g_pwr.ma * 15 / 100);

      t = omap16xx_touch_aux(AUX_TEMP0);
      v = omap16xx_touch_aux(AUX_TEMP1);
      if (t >= 0 && v >= 0)
        {
          t = (v - t) * 2573 / 1000 - 273;
          g_pwr.temp = g_pwr.temp == TEMP_NONE ? t :
                       (g_pwr.temp * 3 + t + 2) / 4;
        }
    }

  if (!g_pwr.ext || g_pwr.mv < VAGAIN_MV)
    {
      g_pwr.stop = false;
    }

  g_pwr.chg_s = g_pwr.ma > 20 ? g_pwr.chg_s + 1 : 0;
  if (g_pwr.raw_mv > VMAX_MV || g_pwr.chg_s > CHG_MAX_S)
    {
      g_pwr.stop = true;
    }

  g_pwr.chgen = !g_pwr.stop && g_pwr.temp >= TEMP_MIN &&
                g_pwr.temp <= TEMP_MAX;
  putreg32(PIN_CHGEN, G1 + (g_pwr.chgen ? OMAP_GPIO_SET : OMAP_GPIO_CLR));
}

/* USB, or the second input (reads 0 when open) */

static bool ext_power(void)
{
  return (getreg32(G2 + OMAP_GPIO_IN) & PIN_EXT) != 0 || adc_read(2) > 300;
}

static void pwr_off(void)
{
  sync();
  while ((getreg32(G1 + OMAP_GPIO_IN) & PIN_KEY) == 0)
    {
      nxsig_usleep(20000);                       /* wait for the button */
    }

  nxsig_usleep(100000);
  up_irq_save();
  putreg32(2, OMAP_LASTTICK + 20);
  putreg32(PIN_HOLD, G4 + OMAP_GPIO_CLR);
  for (; ; )
    {
    }
}

static int pwr_thread(int argc, FAR char *argv[])
{
  int held = 0;
  int secs = 0;
  int lowsecs = 0;

  for (int n = 0; ; n++)
    {
      bool key = (getreg32(G1 + OMAP_GPIO_IN) & PIN_KEY) == 0;

      g_pwr.ext = ext_power();
      if (key)
        {
          held += POLL_MS;
          if (held == LONG_MS)
            {
              g_pwr.longs++;
            }
        }
      else
        {
          if (held > POLL_MS && held < SHORT_MS)
            {
              g_pwr.presses++;
            }

          held = 0;
        }

      g_pwr.key = key;

      if (n % (1000 / POLL_MS) == 0)
        {
          battery_update();
          secs++;

          /* Empty battery: warn, then switch off before the pack does */

          if (g_pwr.ext || g_pwr.mv >= LOW_MV || g_pwr.mv < LOW_MIN_MV ||
              secs < 10)
            {
              lowsecs = 0;
              g_pwr.low = 0;
            }
          else if (++lowsecs >= LOW_SECS)
            {
              g_pwr.low = LOW_SECS + OFF_SECS - lowsecs;
              if (g_pwr.low <= 0)
                {
                  pwr_off();
                }
            }
        }

      nxsig_usleep(POLL_MS * 1000);
    }

  return 0;
}

static ssize_t pwr_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char tmp[320];
  int n = snprintf(tmp, sizeof(tmp),
                   "bat_mv=%d bat_pct=%d ext=%d chg_ma=%d key=%d "
                   "presses=%lu longs=%lu raw_mv=%d low=%d temp=%d "
                   "chgen=%d gauge=%d acr_mah=%d chg=%s why=%s chg_s=%d "
                   "chg_now_ma=%d\n",
                   g_pwr.mv, g_pwr.pct, g_pwr.ext, g_pwr.ma, g_pwr.key,
                   (unsigned long)g_pwr.presses, (unsigned long)g_pwr.longs,
                   g_pwr.raw_mv, g_pwr.low, g_pwr.temp, g_pwr.chgen,
                   g_pwr.gauge, g_pwr.acr,
                   !g_pwr.ext ? "off" : !g_pwr.chgen ? "pause" :
                   g_pwr.ma > 20 ? "charge" : "full",
                   !g_pwr.ext || g_pwr.chgen ? "-" :
                   g_pwr.stop ? "limit" : "temperature",
                   g_pwr.chg_s, g_pwr.ma);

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
  if (len < 3 || strncmp(buf, "off", 3) != 0)
    {
      return -EINVAL;
    }

  if (g_pwr.ext)
    {
      return -EBUSY;
    }

  pwr_off();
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

  adc_init();
  ret = kthread_create("power", 110, 2048, pwr_thread, NULL);
  if (ret < 0)
    {
      return ret;
    }

  return register_driver("/dev/power", &g_pwr_fops, 0666, NULL);
}
