/****************************************************************************
 * arch/arm/src/sta206x/sta206x_gps.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * /dev/gps: the STA2062's on-chip GPS coprocessor (nuvi 1390).
 *
 *   GPSIOC_BOOT  load image A (self-test) and image B (OS20 runtime) into
 *                GPS RAM and start them, the sequence the stock navigator
 *                uses (live 2026-12-18): GPIO51 RF enable, MSP1 RF
 *                front-end init, GPSCKCR 6 -> 5, A alive (PEND bit0), hold,
 *                B with GPSCKCR = 5 (RF chip clock), falling back to 0x15
 *                (GPSCLK16SEL) if B does not come alive, B alive (PEND bit1).
 *   GPSIOC_RPC   one RCIF call (docs/nuvi1390_gps.md): params p0..p9,
 *                optional struct in/out through the pool at 0x1019fd00
 *                (p0 = coprocessor address 0xfd00), [fcb0] = id, doorbell
 *                0x101a0000 |= 0x8000, done when [fcb0] == 0, result [fcb4].
 *                Polled (IRQ 48 stays off), one call at a time.
 *   GPSIOC_STOP  hold the coprocessor (run bit off), GPSCKCR back to 5.
 *
 * The coprocessor images are Garmin's code: cut from the user's own
 * firmware file by tools/extract_blobs.py --device 1390 into
 * blobs/nuvi1390/ (gpsA.bin, gpsB.bin, never committed) and pulled in with
 * .incbin (STA206X_GPS_IMGDIR, Make.defs).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"

#ifndef STA206X_GPS_IMGDIR
#  error "STA206X_GPS_IMGDIR not set (arch/arm/src/sta206x/Make.defs)"
#endif

__asm__(".section .rodata\n.balign 4\n"
        ".global g_gpsa\ng_gpsa: .incbin \"" STA206X_GPS_IMGDIR "/gpsA.bin\"\n"
        ".global g_gpsa_end\ng_gpsa_end:\n.balign 4\n"
        ".global g_gpsb\ng_gpsb: .incbin \"" STA206X_GPS_IMGDIR "/gpsB.bin\"\n"
        ".global g_gpsb_end\ng_gpsb_end:\n.balign 4\n.text\n");

extern const uint8_t g_gpsa[];
extern const uint8_t g_gpsa_end[];
extern const uint8_t g_gpsb[];
extern const uint8_t g_gpsb_end[];

#define GRAM      0x10190000u
#define DOOR      0x101a0000u
#define PEND      0x101a0004u
#define MASK      0x101a0008u
#define RUN       0x101a2000u
#define GPSCKCR   0x101e0058u
#define GPIO5_DATS 0x101e5004u
#define GPIO5_DIRS 0x101e5014u
#define GPIO51_BIT (1u << 19)
#define MSP1      0x101f1000u

#define RPC_ID    (GRAM + 0xfcb0)
#define RPC_RES   (GRAM + 0xfcb4)
#define RPC_PAR   (GRAM + 0xfcb8)
#define RPC_POOL  (GRAM + 0xfd00)
#define POOL_CP   0x0000fd00u          /* the pool as the coprocessor sees it */
#define POOL_SIZE 0x300

#define R32(a)    (*(volatile uint32_t *)(uintptr_t)(a))
#define TICKS_MS  (STA_MTU_HZ / 1000)

static mutex_t g_lock = NXMUTEX_INITIALIZER;
static uint32_t g_ckb;                /* GPSCKCR used for image B */
static int g_state;                    /* 0 off, 1 running (B alive) */
static uint32_t g_calls;
static uint32_t g_timeouts;
static uint32_t g_late;                 /* timed-out calls that finished later */

static uint32_t elapsed(uint32_t t0)
{
  return t0 - getreg32(STA_FREERUN);   /* down counter */
}

static void msp1_rf_init(void)
{
  static const uint8_t rv[][2] =
  {
    {0x40, 0x03}, {0x41, 0xc7}, {0x42, 0x10}, {0x52, 0x04}, {0x60, 0x80}
  };

  R32(MSP1 + 4) = 0;
  R32(MSP1 + 8) = 0;
  R32(MSP1 + 0xc) = 0;
  R32(MSP1 + 0x10) = 0;
  R32(MSP1 + 0x18) = 0;
  R32(MSP1 + 8) = 0xca00c;
  R32(MSP1 + 0xc) = 0xca00c;
  R32(MSP1 + 0x10) = 0x7012c;
  R32(MSP1 + 0x18) = 0;
  R32(MSP1 + 4) = 0x517101;
  for (unsigned i = 0; i < 5; i++)
    {
      uint32_t t0;

      R32(MSP1) = (uint32_t)rv[i][0] << 8 | rv[i][1];
      t0 = getreg32(STA_FREERUN);
      while (!(R32(MSP1 + 0x14) & 0x10) && elapsed(t0) < 10 * TICKS_MS)
        {
        }
    }
}

static void gpsck(uint32_t v)
{
  uint32_t t0 = getreg32(STA_FREERUN);

  R32(GPSCKCR) = v;
  while (R32(GPSCKCR) != v && elapsed(t0) < 10 * TICKS_MS)
    {
    }
}

static int load(const uint8_t *img, const uint8_t *end)
{
  uint32_t n = (uint32_t)(end - img);
  uint32_t o;

  R32(RUN) &= ~1u;
  R32(PEND) = 0;
  for (o = 0; o < 0x10000; o += 4)
    {
      R32(GRAM + o) = 0;
    }

  for (o = 0; o < n; o += 4)
    {
      uint32_t w = img[o] | img[o + 1] << 8 |
                   (o + 2 < n ? img[o + 2] << 16 : 0) |
                   (o + 3 < n ? (uint32_t)img[o + 3] << 24 : 0);
      R32(GRAM + o) = w;
      if (R32(GRAM + o) != w)
        {
          syslog(LOG_ERR, "gps: GPS RAM verify failed at %05" PRIx32 "\n",
                 o);
          return -EIO;
        }
    }

  return OK;
}

static int run_wait(uint32_t bit, uint32_t ms)
{
  uint32_t t0;

  R32(PEND) = 0;
  R32(RUN) |= 1u;
  t0 = getreg32(STA_FREERUN);
  while (elapsed(t0) < ms * TICKS_MS)
    {
      uint32_t p = R32(PEND);
      if (p & bit)
        {
          R32(PEND) = p & ~bit;
          return (int)(elapsed(t0) / TICKS_MS);
        }

      nxsig_usleep(1000);
    }

  return -ETIMEDOUT;
}

static void gps_hold(void)
{
  R32(RUN) &= ~1u;
  R32(PEND) = 0;
  R32(MASK) = 0;
  R32(GPSCKCR) = 5;
  g_state = 0;
}

static int gps_boot(void)
{
  int a;
  int b;

  gps_hold();

  /* GPIO51 high = GPS RF front-end enable: the stock navigator sets it
   * during hardware init, right before the MSP1 RF config, and clears it
   * again when it powers the GPS down.  The loader leaves it an output
   * driven low (2026-12-18) -> no RF samples.
   */

  R32(GPIO5_DIRS) = GPIO51_BIT;
  R32(GPIO5_DATS) = GPIO51_BIT;
  nxsig_usleep(20000);                 /* RF / TCXO power-up */

  msp1_rf_init();
  gpsck(6);
  gpsck(5);
  if (load(g_gpsa, g_gpsa_end) < 0)
    {
      return -EIO;
    }

  a = run_wait(1u << 0, 100);

  /* Image B with the stock GPSCKCR = 5 (RF chip clock); 0x15 (internal
   * 16 MHz select) only as a fallback - it lets B's DSP start without the
   * RF clock but then samples nothing (window test 2026-12-18).
   */

  for (int i = 0; i < 2; i++)
    {
      g_ckb = i == 0 ? 5 : 0x15;
      R32(RUN) &= ~1u;
      R32(GPSCKCR) = g_ckb;
      if (load(g_gpsb, g_gpsb_end) < 0)
        {
          gps_hold();
          return -EIO;
        }

      b = run_wait(1u << 1, 3000);
      syslog(LOG_INFO, "gps: image A alive %d ms, image B alive %d ms "
             "(GPSCKCR 0x%02" PRIx32 ")\n", a, b, g_ckb);
      if (b >= 0)
        {
          break;
        }
    }

  if (b < 0)
    {
      gps_hold();
      return -ETIMEDOUT;
    }

  g_state = 1;
  return OK;
}

static int gps_rpc(FAR struct gps_rpc_s *r)
{
  uint32_t len;
  uint32_t t0;
  int i;

  if (!g_state)
    {
      return -ENODEV;
    }

  if (r->inlen > POOL_SIZE || r->outlen > POOL_SIZE)
    {
      return -EINVAL;
    }

  /* A previous call that timed out may still finish (the coprocessor can
   * be slow while it tracks): give it up to 2 s before calling it hung.
   */

  if (R32(RPC_ID) != 0)
    {
      t0 = getreg32(STA_FREERUN);
      while (R32(RPC_ID) != 0)
        {
          if (elapsed(t0) > 2000 * TICKS_MS)
            {
              return -EBUSY;           /* previous call never finished */
            }

          nxsig_usleep(1000);
        }

      g_late++;
    }

  R32(RPC_RES) = 0;
  for (i = 0; i < 10; i++)
    {
      R32(RPC_PAR + 4 * i) = r->p[i];
    }

  len = r->inlen > r->outlen ? r->inlen : r->outlen;
  if (len > 0)
    {
      for (i = 0; i < (int)((len + 3) / 4); i++)
        {
          uint32_t w = 0;

          if (4u * i < r->inlen)
            {
              memcpy(&w, r->buf + 4 * i, 4);
            }

          R32(RPC_POOL + 4 * i) = w;
        }

      R32(RPC_PAR) = POOL_CP;
    }

  R32(PEND) = R32(PEND) & ~(1u << 15);
  R32(RPC_ID) = r->id;
  R32(DOOR) |= 1u << 15;
  g_calls++;

  t0 = getreg32(STA_FREERUN);
  while (R32(RPC_ID) != 0)
    {
      if (elapsed(t0) > 1000 * TICKS_MS)
        {
          g_timeouts++;
          return -ETIMEDOUT;
        }

      if (elapsed(t0) > 2 * TICKS_MS)
        {
          nxsig_usleep(1000);
        }
    }

  R32(PEND) = R32(PEND) & ~(1u << 15);
  r->result = R32(RPC_RES);
  for (i = 0; i < (int)((r->outlen + 3) / 4); i++)
    {
      uint32_t w = R32(RPC_POOL + 4 * i);
      memcpy(r->buf + 4 * i, &w, 4);
    }

  return OK;
}

static int gps_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  int ret = nxmutex_lock(&g_lock);

  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case GPSIOC_BOOT:
        ret = gps_boot();
        break;

      case GPSIOC_RPC:
        ret = arg ? gps_rpc((FAR struct gps_rpc_s *)arg) : -EINVAL;
        break;

      case GPSIOC_STOP:
        gps_hold();
        ret = OK;
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&g_lock);
  return ret;
}

static ssize_t gps_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  char line[96];
  int n;

  if (filep->f_pos > 0)
    {
      return 0;
    }

  n = snprintf(line, sizeof(line), "state=%d calls=%" PRIu32
               " timeouts=%" PRIu32 " late=%" PRIu32 " run=%08" PRIx32
               " pend=%08" PRIx32 "\n", g_state, g_calls, g_timeouts, g_late,
               R32(RUN), R32(PEND));
  if ((size_t)n > len)
    {
      n = len;
    }

  memcpy(buf, line, n);
  filep->f_pos = n;
  return n;
}

static const struct file_operations g_gps_fops =
{
  .read  = gps_read,
  .ioctl = gps_ioctl,
};

int sta206x_gps_initialize(void)
{
  R32(RUN) &= ~1u;                     /* held until GPSIOC_BOOT */
  return register_driver("/dev/gps", &g_gps_fops, 0666, NULL);
}
