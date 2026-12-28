/****************************************************************************
 * arch/arm/src/sta206x/sta206x_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 1390 resistive touch via the PMIC's touch ADC (I2C 0x48): pen-down
 * = GPIO 21 low in PMIC standby mode (reg 0x08 = 5); X/Y/Z = reg 0x08
 * 0/1/2 + conversion; pen down if Z >= 8, position trusted if Z >= 24
 * (the stock firmware needs 31, i.e. a hard tap).  Polled by a kernel
 * thread every 10 ms; /dev/input0 + /dev/tsinject (as on the nuvi 52).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>
#include <nuttx/input/touchscreen.h>
#include <nuttx/fs/fs.h>
#ifdef CONFIG_CRYPTO_RANDOM_POOL
#  include <nuttx/random.h>
#endif

#include "arm_internal.h"
#include "chip.h"

#include "sta206x_pmic.h"
#include "nuvi_touch.h"

#define Z_MIN     8                               /* untouched Z 0..1; the stock firmware used 31 (hard tap) */
#define TS_TOL    15
#define Z_POS_MIN 24                              /* positions only trusted at firmer pressure */
#define TS_JUMP   40                              /* px: bigger jumps need a confirming sample */

/* Default: the 10-bit ADC's full scale mapped onto the screen (x = X *
 * 480 / 1024, y = 272 - Y * 272 / 1024, 16.16).  A centre tap (raw X 485,
 * Y 515) lands within a few pixels of the centre, the edges less so: run
 * the launcher's touch calibration once (saved in the settings file, loaded
 * with TSIOC_SETCALIB at start).
 */

static int32_t g_cal[6] =
{
  30720, 0, 0, 0, -17408, 17825792
};

volatile int g_ts_dbg[10];   /* X1 Y1 Z X2 Y2, n_pendown, n_ok, n_zlow, n_tol, n_err (debug) */

/* GPIO 21 is the PMIC's INT line (latched), not a live pen signal, and a
 * Z conversion straight out of pen-detect standby reads garbage.  What
 * works (tools/pmic1390.py touchlog, live 2026-12-17): convert X, Y, Z in
 * that order; untouched X 0 / Z 0..1, touched Z 170..250.  So one sample
 * = two X,Y,Z triples; pen = both Z >= Z_MIN; positions must agree.
 */

static bool g_pen;

static bool ts_triple(int *x, int *y, int *z)
{
  *x = sta206x_pmic_touch(0);
  *y = sta206x_pmic_touch(1);
  *z = sta206x_pmic_touch(2);
#ifdef CONFIG_CRYPTO_RANDOM_POOL
  /* ADC noise in the low bits plus sampling-time jitter. */

  up_rngaddint(RND_SRC_TIME, (int)(getreg32(STA_FREERUN) ^
                                   ((uint32_t)*x << 20) ^
                                   ((uint32_t)*y << 10) ^ (uint32_t)*z));
#endif
  return *x >= 0 && *y >= 0 && *z >= 0;
}

static bool ts_pendown(void)
{
  return g_pen;
}

/* Up to TS_TRIES triples: the first two that agree make the position.  One
 * stray reading used to cost the whole sample (a third of them), which
 * swallowed taps and tore gaps into strokes.
 */

#define TS_TRIES  4

static bool ts_read(int *sx, int *sy)
{
  int x[TS_TRIES];
  int y[TS_TRIES];
  int n = 0;                                     /* firm readings */
  int touched = 0;
  bool good = false;

  g_ts_dbg[5]++;
  for (int i = 0; i < TS_TRIES && !good; i++)
    {
      int z;

      if (!ts_triple(&x[n], &y[n], &z))
        {
          g_ts_dbg[9]++;
          break;
        }

      if (z < Z_MIN)
        {
          if (i == 0 || i - touched > 0)         /* no pen, or lifting */
            {
              break;
            }

          continue;
        }

      touched++;
      if (z < Z_POS_MIN)
        {
          continue;
        }

      for (int k = 0; k < n; k++)
        {
          if (abs(x[k] - x[n]) <= TS_TOL && abs(y[k] - y[n]) <= TS_TOL)
            {
              nuvi_touch_map(g_cal, x[k] + x[n], y[k] + y[n], sx, sy);
              good = true;
              break;
            }
        }

      g_ts_dbg[0] = x[n];
      g_ts_dbg[1] = y[n];
      g_ts_dbg[2] = z;
      n++;
    }

  sta206x_pmic_touch_end();
  g_pen = touched >= 2;
  g_ts_dbg[good ? 6 : g_pen ? 8 : 7]++;
  return good;
}

#define TS_UP_POLLS     3                      /* light drags dip below Z_MIN for one poll */
#define TS_IDLE_POLL_US 30000                  /* pen up: one X,Y,Z check */

/* A point far from the previous one is held back once; it is accepted
 * only if the next sample lands near it (a real fast stroke), otherwise
 * it was a glitch and is dropped.
 */

static bool ts_outlier(int x, int y, int px, int py, bool have_prev)
{
  static bool pending;
  static int qx;
  static int qy;

  if (!have_prev || (abs(x - px) <= TS_JUMP && abs(y - py) <= TS_JUMP))
    {
      pending = false;
      return false;
    }

  if (pending && abs(x - qx) <= TS_JUMP / 2 && abs(y - qy) <= TS_JUMP / 2)
    {
      pending = false;
      return false;                              /* confirmed */
    }

  pending = true;
  qx = x;
  qy = y;
  g_ts_dbg[8]++;
  return true;
}

static void ts_active(bool on)
{
  extern volatile bool g_pmic_fast;

  g_pmic_fast = on;
}

static const struct nuvi_touch_ops_s g_touch_ops =
{
  .cal      = g_cal,
  .up_polls = TS_UP_POLLS,
  .idle_us  = TS_IDLE_POLL_US,
  .read     = ts_read,
  .pendown  = ts_pendown,
  .outlier  = ts_outlier,
  .active   = ts_active,
};

int sta206x_touch_initialize(void)
{
  sta206x_pmic_write(0x08, 5);                   /* pen-detect standby */
  return nuvi_touch_register(&g_touch_ops);
}
