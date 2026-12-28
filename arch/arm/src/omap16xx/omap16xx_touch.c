/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Touch panel of the nuvi 350: TSC2046 on the SPI master at 0xfffb0c00
 * (TI SPRU760), chip select on GPIO 1, pen interrupt line on GPIO 14 (low =
 * touched).  SPI mode, clock and pin directions stay as the loader left them;
 * nothing is registered if they are not the expected ones.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/sched.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_touch.h"

#define SPI_SET1     0xfffb0c24
#define SPI_SET2     0xfffb0c28
#define SPI_CTRL     0xfffb0c2c
#define SPI_DSR      0xfffb0c30
#define SPI_TX       0xfffb0c34
#define SPI_RX       0xfffb0c38
#define CTRL_RD      0x01
#define CTRL_WR      0x02
#define CTRL_BITS(n) (((n) - 1) << 2)
#define DSR_RXFULL   0x01
#define DSR_TXEMPTY  0x02

#define GPIO_IN      0xfffbe42c
#define GPIO_OUT     0xfffbe430
#define GPIO_DIR     0xfffbe434                  /* 1 = input */
#define GPIO_CLR     0xfffbe4b0
#define GPIO_SET     0xfffbe4f0
#define PIN_CS       (1u << 1)
#define PIN_PEN      (1u << 14)

/* TSC2046 commands: 12 bit, differential, reference off.  _ON keeps the
 * converter powered between conversions; the last one must power down, which
 * also turns the pen interrupt line back on.
 */

#define CMD_X_ON     0xd1
#define CMD_Y_ON     0x91
#define CMD_Z1_ON    0xb1
#define CMD_Z2_OFF   0xc0

#define TS_TOL       60                          /* two readings, of 4096 */
#define TS_JUMP      40                          /* px, needs confirmation */

/* 16.16, raw 12-bit position to pixels.  Measured with tscal on one unit
 * (worst error 1.7 px); the panel is rotated, x follows the raw Y.
 */

static int32_t g_cal[6] =
{
  -34, -5611, 22051236, -4250, -92, 16406457
};

/* Last sample for /dev/tsraw: count, pen, x, y, z1, z2 */

static volatile int16_t g_raw[6];

static bool spi_run(uint32_t tx, uint32_t ctrl, uint32_t done)
{
  putreg32(tx, SPI_TX);
  putreg32(ctrl, SPI_CTRL);
  for (int i = 0; i < 4000; i++)
    {
      if ((getreg32(SPI_DSR) & done) != 0)
        {
          return true;
        }
    }

  return false;
}

/* 8 zero clocks + the command, then two bytes: busy bit, 12 data bits */

static int tsc_convert(uint8_t cmd)
{
  uint32_t v = 0;

  if (!spi_run(cmd, CTRL_BITS(16) | CTRL_WR, DSR_TXEMPTY))
    {
      return -1;
    }

  for (int i = 0; i < 2; i++)
    {
      getreg32(SPI_RX);                          /* drop what the write clocked in */
      if (!spi_run(0, CTRL_BITS(8) | CTRL_RD, DSR_RXFULL))
        {
          return -1;
        }

      v = v << 8 | (getreg32(SPI_RX) & 0xff);
    }

  return (v >> 3) & 0xfff;
}

static bool ts_pendown(void)
{
  return (getreg32(GPIO_IN) & PIN_PEN) == 0;
}

static bool ts_read(FAR int *sx, FAR int *sy)
{
  int x1;
  int x2;
  int y1;
  int y2;
  int z1;
  int z2;
  bool pen;

  if (!ts_pendown())
    {
      g_raw[1] = 0;
      return false;
    }

  sched_lock();                                  /* omap16xx_touch_aux() */
  putreg32(PIN_CS, GPIO_CLR);
  tsc_convert(CMD_X_ON);                         /* settle */
  x1 = tsc_convert(CMD_X_ON);
  x2 = tsc_convert(CMD_X_ON);
  tsc_convert(CMD_Y_ON);
  y1 = tsc_convert(CMD_Y_ON);
  y2 = tsc_convert(CMD_Y_ON);
  z1 = tsc_convert(CMD_Z1_ON);
  z2 = tsc_convert(CMD_Z2_OFF);
  putreg32(PIN_CS, GPIO_SET);
  sched_unlock();
  up_udelay(20);                                 /* pen line recovers */
  pen = ts_pendown();

  g_raw[2] = (x1 + x2) / 2;
  g_raw[3] = (y1 + y2) / 2;
  g_raw[4] = z1;
  g_raw[5] = z2;
  g_raw[1] = pen;
  g_raw[0]++;

  if (!pen || x1 < 0 || x2 < 0 || y1 < 0 || y2 < 0 ||
      abs(x1 - x2) > TS_TOL || abs(y1 - y2) > TS_TOL)
    {
      return false;
    }

  nuvi_touch_map(g_cal, x1 + x2, y1 + y2, sx, sy);
  return true;
}

/* The converter's other inputs (battery, temperature diode), in mV with the
 * 3.3 V supply as reference.  Not while the panel is touched: -1.
 */

int omap16xx_touch_aux(uint8_t cmd)
{
  int v = -1;

  sched_lock();
  if (ts_pendown())
    {
      sched_unlock();
      return -1;
    }

  putreg32(PIN_CS, GPIO_CLR);
  for (int i = 0; i < 3; i++)                    /* the input settles slowly */
    {
      v = tsc_convert(cmd);
      up_udelay(100);
    }

  putreg32(PIN_CS, GPIO_SET);
  sched_unlock();
  return v < 0 ? v : v * 3300 / 4096;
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
  uint32_t dir = getreg32(GPIO_DIR);

  if (getreg32(SPI_SET1) != 0x0b || getreg32(SPI_SET2) != 0x8000 ||
      (getreg32(SPI_CTRL) & 3) != 0 || (dir & PIN_PEN) == 0 ||
      (dir & PIN_CS) != 0 || (getreg32(GPIO_OUT) & PIN_CS) == 0)
    {
      return -ENODEV;
    }

  register_driver("/dev/tsraw", &g_raw_fops, 0444, NULL);
  return nuvi_touch_register(&g_touch_ops);
}
