/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_touch_adc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 200 resistive touch: GPIO1.4, 1.15, 3.1, 3.2 and 3.3 drive the panel,
 * the SoC's 10-bit converter (0xfffe6000) reads it.  Pin states, wait time
 * and limits are those the stock software uses.
 ****************************************************************************/

#include <nuttx/config.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_touch.h"

#define G1           0xfffbe400
#define G3           0xfffbb400
#define G1_PINS      ((1u << 4) | (1u << 15))
#define G3_PINS      ((1u << 1) | (1u << 2) | (1u << 3))

#define ADC_SYSST    0xfffe6014                  /* bit 0: ready */
#define ADC_STAT     0xfffe6018                  /* bit 0: result there */
#define ADC_CMD      0xfffe6020                  /* bit 15 start, 12-13 input */
#define ADC_DATA     0xfffe6034                  /* reading clears the status */

#define SETTLE_US    130
#define TS_MIN       50                          /* below: not touched */
#define TS_RPLATE    400
#define TS_RMAX      1000                        /* contact resistance */
#define TS_TOL       16                          /* two readings, of 1024 */
#define TS_JUMP      40                          /* px, needs confirmation */

enum mode_e
{
  MODE_A,                                        /* position 1, on input 0 */
  MODE_B,                                        /* position 2, on input 1 */
  MODE_Z                                         /* contact, inputs 1 and z */
};

/* 16.16, raw position to pixels.  Measured with tscal on one unit (worst
 * error 0.8 pixel); the panel's axes are swapped.
 */

static int32_t g_cal[6] =
{
  141, 28824, -4256974, -24245, 36, 20179210
};

/* Last sample for /dev/tsraw: count, pen, x, y, z1, z2 */

static volatile int16_t g_raw[6];

/* Input that reads the far plate in MODE_Z: 2 or 3, two board versions */

static int g_zin = CONFIG_OMAP16XX_TOUCH_ADC_ZIN;

static void ts_mode(enum mode_e mode)
{
  uint32_t g1 = 0;
  uint32_t g3 = 0;

  switch (mode)
    {
      case MODE_A:
        g3 = (1u << 1) | (1u << 2);
        break;

      case MODE_B:
        g1 = (1u << 4) | (1u << 15);
        break;

      case MODE_Z:
        g1 = 1u << 15;
        g3 = 1u << 1;
        break;
    }

  putreg32(G3_PINS & ~g3, G3 + OMAP_GPIO_CLR);
  putreg32(G1_PINS & ~g1, G1 + OMAP_GPIO_CLR);
  putreg32(g1, G1 + OMAP_GPIO_SET);
  putreg32(g3, G3 + OMAP_GPIO_SET);
  up_udelay(SETTLE_US);
}

static int adc_read(int input)
{
  getreg16(ADC_DATA);
  putreg16(0x8000 | input << 12, ADC_CMD);
  for (int i = 0; i < 20000; i++)
    {
      if ((getreg16(ADC_STAT) & 1) != 0)
        {
          return getreg16(ADC_DATA) & 0x3ff;
        }
    }

  return -1;
}

/* The panel always rests in MODE_A */

static bool ts_pendown(void)
{
  int v;

  sched_lock();
  v = adc_read(0);
  sched_unlock();
  return v > TS_MIN;
}

static bool ts_read(FAR int *sx, FAR int *sy)
{
  int x1;
  int x2;
  int x3;
  int y1;
  int y2;
  int zf;
  int zn;
  int r = -1;

  if (!ts_pendown())
    {
      g_raw[1] = 0;
      return false;
    }

  sched_lock();
  x1 = adc_read(0);
  x2 = adc_read(0);
  ts_mode(MODE_B);
  y1 = adc_read(1);
  y2 = adc_read(1);
  ts_mode(MODE_Z);
  zf = adc_read(g_zin);
  zn = adc_read(1);
  ts_mode(MODE_A);
  x3 = adc_read(0);
  sched_unlock();

  if (zf > 0 && y2 > TS_MIN)
    {
      r = (zn - zf) * TS_RPLATE / zf * y2 / 1024;
    }

  g_raw[2] = (x1 + x2) / 2;
  g_raw[3] = (y1 + y2) / 2;
  g_raw[4] = zf;
  g_raw[5] = zn;
  g_raw[1] = x3 > TS_MIN;
  g_raw[0]++;

  if (x1 <= TS_MIN || x3 <= TS_MIN || y1 <= TS_MIN || r < 0 || r >= TS_RMAX ||
      abs(x1 - x2) > TS_TOL || abs(x1 - x3) > TS_TOL || abs(y1 - y2) > TS_TOL)
    {
      return false;
    }

  nuvi_touch_map(g_cal, x1 + x2, y1 + y2, sx, sy);
  return true;
}

/* A point far from the previous one must be confirmed by the next */

static bool ts_outlier(int x, int y, int px, int py, bool have_prev)
{
  static bool pending;
  static int qx;
  static int qy;

  if (!have_prev || (abs(x - px) <= TS_JUMP && abs(y - py) <= TS_JUMP) ||
      (pending && abs(x - qx) <= TS_JUMP / 2 && abs(y - qy) <= TS_JUMP / 2))
    {
      pending = false;
      return false;
    }

  pending = true;
  qx = x;
  qy = y;
  return true;
}

static ssize_t raw_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  irqstate_t flags;

  if (len < sizeof(g_raw))
    {
      return -EINVAL;
    }

  flags = up_irq_save();
  memcpy(buf, (FAR const void *)g_raw, sizeof(g_raw));
  up_irq_restore(flags);
  return sizeof(g_raw);
}

static const struct file_operations g_raw_fops =
{
  .read = raw_read,
};

static const struct nuvi_touch_ops_s g_touch_ops =
{
  .cal      = g_cal,
  .up_polls = 2,
  .idle_us  = 20000,
  .read     = ts_read,
  .pendown  = ts_pendown,
  .outlier  = ts_outlier,
};

int omap16xx_touch_initialize(void)
{
  /* Only with the converter and the pins as the stock software leaves them */

  if ((getreg16(ADC_SYSST) & 1) == 0 ||
      (getreg32(G1 + OMAP_GPIO_DIR) & G1_PINS) != 0 ||
      (getreg32(G3 + OMAP_GPIO_DIR) & G3_PINS) != 0)
    {
      return -ENODEV;
    }

  ts_mode(MODE_A);
  register_driver("/dev/tsraw", &g_raw_fops, 0444, NULL);
  return nuvi_touch_register(&g_touch_ops);
}
