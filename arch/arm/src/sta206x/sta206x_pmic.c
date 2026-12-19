/****************************************************************************
 * arch/arm/src/sta206x/sta206x_pmic.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * PMIC (TPS6507x-like, I2C bus 0 @0x101f8000, slave 0x48): register access
 * and ADC conversions.  Polled Nomadik I2C master, serialised by a mutex.
 * Live-checked 2026-12-17 (docs/nuvi1390.md): reg 0x08 = 5 (touch
 * standby), ADC ch 9 = battery 4060 mV, conversion done = reg 0x07 bit 5,
 * result = reg 0x09 | (reg 0x0a & 3) << 8.
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/signal.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <nuttx/arch.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "chip.h"
#include "sta206x_pmic.h"

#define I2C       0x101f8000
#define I2C_CR    (I2C + 0x00)
#define I2C_MCR   (I2C + 0x0c)
#define I2C_TFR   (I2C + 0x10)
#define I2C_RFR   (I2C + 0x18)
#define I2C_RISR  (I2C + 0x30)
#define I2C_ICR   (I2C + 0x38)
#define RIS_MTD   (1u << 19)
#define SLAVE     0x48

static mutex_t g_lock = NXMUTEX_INITIALIZER;
static int g_init;
volatile bool g_pmic_fast;                       /* set by the touch thread while the pen is down */

static int wait_mtd(void)
{
  uint32_t t0 = getreg32(STA_FREERUN);

  while (!(getreg32(I2C_RISR) & RIS_MTD))
    {
      if (t0 - getreg32(STA_FREERUN) > STA_MTU_HZ / 100)  /* 10 ms */
        {
          return -ETIMEDOUT;
        }
    }

  putreg32(RIS_MTD, I2C_ICR);
  return OK;
}

static int xfer_write(const uint8_t *b, int n)
{
  putreg32(0xffffffff, I2C_ICR);
  putreg32(((uint32_t)n << 15) | 0x5000 | (SLAVE << 1), I2C_MCR);
  for (int i = 0; i < n; i++)
    {
      putreg32(b[i], I2C_TFR);
    }

  return wait_mtd();
}

/* Flush both I2C FIFOs (CR bits 7 FTX, 8 FRX).  Without this a stale byte
 * in the RX FIFO shifts every later read by one (live 2026-12-17: touch
 * X/Y/Z came out rotated).
 */

static void fifo_flush(void)
{
  uint32_t t0 = getreg32(STA_FREERUN);

  putreg32(0x13 | (1u << 7) | (1u << 8), I2C_CR);
  while ((getreg32(I2C_CR) & ((1u << 7) | (1u << 8))) &&
         t0 - getreg32(STA_FREERUN) < STA_MTU_HZ / 1000) ;
}

static int locked_read(uint8_t reg)
{
  fifo_flush();
  int ret = xfer_write(&reg, 1);

  if (ret < 0)
    {
      return ret;
    }

  putreg32(0xffffffff, I2C_ICR);
  putreg32((1u << 15) | 0x5001 | (SLAVE << 1), I2C_MCR);
  ret = wait_mtd();
  return ret < 0 ? ret : (int)(getreg32(I2C_RFR) & 0xff);
}

static void ensure_init(void)
{
  if (!g_init)
    {
      putreg32(0x13, I2C_CR);                    /* master, fast, enabled */
      g_init = 1;
    }
}

int sta206x_pmic_read(uint8_t reg)
{
  nxmutex_lock(&g_lock);
  ensure_init();
  int ret = locked_read(reg);
  nxmutex_unlock(&g_lock);
  return ret;
}

/* Registers that must never be written (see docs/nuvi1390.md, hard rules): they
 * control supply rails / charger / power sequencing and a bad value can
 * leave the unit unbootable.  Refused here so no caller can slip past it.
 */

static bool pmic_reg_forbidden(uint8_t reg)
{
  return reg == 0x0b || (reg >= 0x0d && reg <= 0x15) ||
         reg == 0x18 || reg == 0x19 || reg == 0x1b;
}

int sta206x_pmic_write(uint8_t reg, uint8_t val)
{
  uint8_t b[2] = { reg, val };

  if (pmic_reg_forbidden(reg))
    {
      return -EPERM;
    }

  nxmutex_lock(&g_lock);
  ensure_init();
  int ret = xfer_write(b, 2);
  nxmutex_unlock(&g_lock);
  return ret;
}

/* One conversion: cfg = 0xc0 | input (0x0e = touch panel, 9 = battery).
 * For touch, the caller selects X/Y/Z in reg 0x08 first.
 */

/* Same sequence as the live-proven tools/pmic1390.py touchlog: select the
 * touch channel (reg 0x08), start (reg 0x07 = cfg), wait, read 0x09/0x0a.
 * No status polling (reading 0x07 mid-conversion gave shifted results) and
 * the ADC is only switched off (0x07 = 0) when 'stop' is set.
 */

static int pmic_convert(int tsc, uint8_t cfg, int stop)
{
  int ret = OK;
  int lo;
  int hi;
  uint8_t b[2];

  nxmutex_lock(&g_lock);
  ensure_init();
  if (tsc >= 0)
    {
      b[0] = 0x08;
      b[1] = (uint8_t)tsc;
      ret = xfer_write(b, 2);
    }

  b[0] = 0x07;
  b[1] = cfg;
  if (ret >= 0)
    {
      ret = xfer_write(b, 2);
    }

  if (ret >= 0)
    {
      /* Conversion takes ~300-400 us: sleep one tick instead of spinning
       * (task context only), then confirm start bit 6 has cleared.
       */

      for (int i = 0; i < 5; i++)
        {
          if (g_pmic_fast && i < 4)
            {
              uint32_t t0 = getreg32(STA_FREERUN);  /* pen down: spin ~350 us */
              while (t0 - getreg32(STA_FREERUN) < STA_MTU_HZ / 2800) ;
            }
          else
            {
              nxsig_usleep(1000);
            }

          int st = locked_read(0x07);
          if (st >= 0 && !(st & 0x40))
            {
              break;
            }
        }

      lo = locked_read(0x09);
      hi = locked_read(0x0a);
      ret = (lo < 0) ? lo : (hi < 0) ? hi : (lo | ((hi & 3) << 8));
    }

  if (stop)
    {
      b[0] = 0x07;
      b[1] = 0;
      xfer_write(b, 2);
    }

  nxmutex_unlock(&g_lock);
  return ret;
}

int sta206x_pmic_adc(uint8_t cfg)
{
  return pmic_convert(-1, cfg, 1);
}

/* Touch: select X/Y/Z (reg 0x08 = 0/1/2), convert the panel input; 5 =
 * back to standby/pen detect.
 */

int sta206x_pmic_touch(int ch)
{
  return pmic_convert(ch, 0xce, 0);
}

void sta206x_pmic_touch_end(void)
{
  sta206x_pmic_write(0x07, 0);
  sta206x_pmic_write(0x08, 5);
}
