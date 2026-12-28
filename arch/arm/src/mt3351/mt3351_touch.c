/****************************************************************************
 * arch/arm/src/mt3351/mt3351_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * 4-wire resistive touch on the MT3351 touch/AUXADC block (0x80034000),
 * LIVE-confirmed with the usbdebug monitor:
 *   pen-down = bit1 of 0x80034040
 *   sample: 0x8003403c = ch << 4 (X=5, Y=1), set bit0 of 0x80034040, wait
 *   for GPIO 0x36 (X) / 0x39 (Y), wait bit0 clear, read 0x80034044.
 * Factory calibration (panel id 10) maps raw X/Y to 480x272 pixels.
 * Polled by a kernel thread every 10 ms; reports via the NuttX touchscreen
 * upper half (/dev/input0).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/input/touchscreen.h>
#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_touch.h"

#define TS_CMD    0x8003403c
#define TS_CTL    0x80034040
#define TS_DATA   0x80034044
#define GPIO_IN   0x80002400
#define TIMER2    0x8002a068              /* 914,062 Hz free-running */

#define CH_X      5
#define CH_Y      1

/* Max raw difference within the middle half of the readings of one sample.
 * Was 8, which needed hard presses; light touches read noisier.
 * The lift-off filter now catches the stray samples a looser value lets in.
 */

#define TS_TOL    20

/* Calibration from the launcher's 5-point Calibrate screen on this unit
 * (redone 2026-12-17: the 2026-11-22 values had drifted).  The factory
 * calibration the boot loader leaves was off by several pixels.
 */

/* Live calibration; TSIOC_SETCALIB/TSIOC_GETCALIB (arg: int32_t[6], same
 * format) replace/read it, e.g. from the launcher's calibration screen.
 */

static int32_t g_cal[6] =
{
  40173, -78, -5332323, -139, 35509, -9665888
};


/* The touch panel and the battery readings share one ADC block.  A lock, not
 * a critical section: a conversion can take up to 10 ms, and blocking
 * interrupts that long loses GPS bytes.  Both users are kernel threads.
 */

mutex_t g_mt3351_adclock = NXMUTEX_INITIALIZER;

static int gpio_in(int pin)
{
  return (getreg32(GPIO_IN + (pin >> 5) * 0x10) >> (pin & 31)) & 1;
}

static int ts_channel(int ch, uint16_t *out)
{
  int pin = (ch == CH_X) ? 0x36 : 0x39;
  uint32_t t;

  putreg32((uint32_t)(ch & 7) << 4, TS_CMD);
  modifyreg32(TS_CTL, 0, 1);                     /* start */

  t = getreg32(TIMER2);
  while (!gpio_in(pin) && getreg32(TIMER2) - t <= 0x32);

  t = getreg32(TIMER2);
  while (getreg32(TIMER2) - t < 3);              /* settle */

  t = getreg32(TIMER2);
  while (getreg32(TS_CTL) & 1)
    {
      if (getreg32(TIMER2) - t > 9141)           /* ~10 ms */
        {
          return 0;
        }
    }

  *out = (uint16_t)getreg32(TS_DATA);
  return 1;
}

static bool ts_pendown(void)
{
  return (getreg32(TS_CTL) & 2) != 0;
}

/* One position = TS_N readings of each axis (about 1 ms): the middle half is
 * averaged, which takes out single stray readings and most of the noise (one
 * raw unit is 0.6 pixel).  Rejected if even the middle half does not agree
 * (pen landing or lifting).
 */

#define TS_N      8

static bool ts_middle(uint16_t *v, int *sum)
{
  for (int i = 1; i < TS_N; i++)
    {
      uint16_t t = v[i];
      int j = i;

      for (; j > 0 && v[j - 1] > t; j--)
        {
          v[j] = v[j - 1];
        }

      v[j] = t;
    }

  *sum = (v[2] + v[3] + v[4] + v[5] + 1) / 2;    /* = sum of two readings */
  return v[5] - v[2] <= TS_TOL;
}

static bool ts_read(int *sx, int *sy)
{
  uint16_t x[TS_N];
  uint16_t y[TS_N];
  bool ok = true;
  int xs;
  int ys;

  if (!ts_pendown())
    {
      return false;
    }

  nxmutex_lock(&g_mt3351_adclock);
  for (int i = 0; ok && i < TS_N; i++)
    {
      ok = ts_channel(CH_X, &x[i]) && ts_channel(CH_Y, &y[i]);
    }

  nxmutex_unlock(&g_mt3351_adclock);

  if (!ok || !ts_middle(x, &xs) || !ts_middle(y, &ys) || !ts_pendown())
    {
      return false;
    }

  nuvi_touch_map(g_cal, xs, ys, sx, sy);
  return true;
}

static const struct nuvi_touch_ops_s g_touch_ops =
{
  .cal      = g_cal,
  .up_polls = 1,
  .idle_us  = 10000,
  .read     = ts_read,
  .pendown  = ts_pendown,
};

int mt3351_touch_initialize(void)
{
  return nuvi_touch_register(&g_touch_ops);
}
