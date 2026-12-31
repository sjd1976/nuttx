/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power350.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 350: battery gauge, temperature and charge enable (/dev/power itself:
 * omap16xx_power.c).
 *
 *   GPIO1.2   charge enable (1 = the charger may run; it works by itself)
 *   GPIO2.11  USB power present
 *   GPIO3.7   1-Wire line of the battery gauge, a DS2740 (current and
 *             accumulated charge only)
 *   ADC ch 2  second supply input, 0 when not connected
 *   Touch controller: battery voltage / 4 and a temperature diode
 *
 * Charging is allowed between TEMP_MIN and TEMP_MAX like in the stock
 * firmware, and additionally stops above VMAX_MV and after CHG_MAX_S.
 *
 * More fields: chgen= gauge= acr_mah= chg_now_ma=
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>

#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "omap16xx_power.h"

#define PIN_CHGEN    (1u << 2)                   /* G1 */
#define PIN_EXT      (1u << 11)                  /* G2 */
#define PIN_OW       (1u << 7)                   /* G3 */

#define ADC_RESET    0xfffe6010
#define ADC_RSTDONE  0xfffe6014
#define ADC_STAT     0xfffe6018
#define ADC_MODE     0xfffe601c
#define ADC_CMD      0xfffe6020
#define ADC_CLKDIV   0xfffe6024
#define ADC_SETUP    0xfffe6030
#define ADC_DATA     0xfffe6034

#define TEMP_MIN     2                           /* C, as the stock firmware */
#define TEMP_MAX     43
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

/* Open circuit voltage of a lithium-ion cell */

static const struct pwr_curve_s g_curve[] =
{
  {3300, 0}, {3500, 3}, {3600, 8}, {3690, 15}, {3740, 25}, {3780, 36},
  {3830, 48}, {3900, 60}, {3980, 72}, {4070, 84}, {4150, 95}, {4190, 100}
};

static bool g_gauge;                             /* gauge answers */
static bool g_chgen;
static bool g_stop;                              /* voltage or time limit */
static int g_acr;                                /* gauge counter, mAh */

/* 1-Wire, bit times as in the stock firmware */

static void ow_low(void)
{
  putreg32(PIN_OW, PWR_G3 + OMAP_GPIO_CLR);
  putreg32(getreg32(PWR_G3 + OMAP_GPIO_DIR) & ~PIN_OW, PWR_G3 + OMAP_GPIO_DIR);
}

/* Drive high for a moment before letting go: the pull-up alone is slow */

static void ow_release(void)
{
  putreg32(PIN_OW, PWR_G3 + OMAP_GPIO_SET);
  putreg32(getreg32(PWR_G3 + OMAP_GPIO_DIR) | PIN_OW, PWR_G3 + OMAP_GPIO_DIR);
}

static bool ow_in(void)
{
  return (getreg32(PWR_G3 + OMAP_GPIO_IN) & PIN_OW) != 0;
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

/* USB, or the second input (reads 0 when open) */

bool pwr_board_ext(void)
{
  return (getreg32(PWR_G2 + OMAP_GPIO_IN) & PIN_EXT) != 0 ||
         adc_read(2) > 300;
}

static void battery_update(void)
{
  uint8_t r[4];
  int v;
  int t;

  /* 1.5625 uV and 6.25 uVh steps over 20 mOhm */

  g_gauge = gauge_read(r, 0x0e, sizeof(r));
  g_pwr.ma = g_gauge ? (int16_t)(r[0] << 8 | r[1]) * 100 / 1280 : 0;
  g_acr = g_gauge ? (int16_t)(r[2] << 8 | r[3]) * 10 / 32 : 0;

  v = omap16xx_touch_aux(AUX_BAT);               /* -1 while touched */
  if (v >= 0)
    {
      g_pwr.raw_mv = v * 4;
      g_pwr.mv = g_pwr.mv == 0 ? g_pwr.raw_mv :
                 (g_pwr.mv * 7 + g_pwr.raw_mv + 4) / 8;
      g_pwr.pct = g_pwr.mv < LOW_MIN_MV ? -1 :
                  pwr_curve(g_curve, g_pwr.mv - g_pwr.ma * 15 / 100);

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
      g_stop = false;
    }

  g_pwr.chg_s = g_pwr.ma > 20 ? g_pwr.chg_s + 1 : 0;
  if (g_pwr.raw_mv > VMAX_MV || g_pwr.chg_s > CHG_MAX_S)
    {
      g_stop = true;
    }

  g_chgen = !g_stop && g_pwr.temp >= TEMP_MIN && g_pwr.temp <= TEMP_MAX;
  putreg32(PIN_CHGEN, PWR_G1 + (g_chgen ? OMAP_GPIO_SET : OMAP_GPIO_CLR));

  g_pwr.chg = !g_pwr.ext ? "off" : !g_chgen ? "pause" :
              g_pwr.ma > 20 ? "charge" : "full";
  g_pwr.why = !g_pwr.ext || g_chgen ? "-" :
              g_stop ? "limit" : "temperature";
}

/* Empty battery: warn, then switch off before the pack does */

void pwr_board_update(void)
{
  static int secs;
  static int lowsecs;

  battery_update();
  secs++;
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
          g_pwr.low = -1;                        /* switch off now */
        }
    }
}

int pwr_board_write(FAR const char *cmd)
{
  return -EINVAL;
}

int pwr_board_extra(FAR char *buf, size_t size)
{
  return snprintf(buf, size, " chgen=%d gauge=%d acr_mah=%d chg_now_ma=%d",
                  g_chgen, g_gauge, g_acr, g_pwr.ma);
}

int pwr_board_init(void)
{
  adc_init();
  return OK;
}
