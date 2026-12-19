/****************************************************************************
 * arch/arm/src/mt3351/mt3351_sdcard.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Read/write block driver for the nuvi52 microSD slot = MSDC HOST 2
 * (0x80030000).  NOT host 0 (0x8002e000 = the internal eMMC, which this
 * file never touches) and not host 1 (never answers on this board).
 *
 * Standard SD init sequence on the MSDC host; LIVE-confirmed 2026-11-22 with
 * baremetal/nuvi52/ramprog/sdtest2.c (SDHC card, CMD8/ACMD41/CMD2/3/9/7, read).
 * Polled PIO, single-block transfers (CMD17 / CMD24); bus mode picked at init
 * (4-bit 14.6 MHz, 4-bit 3.7 MHz or 1-bit 3.7 MHz, verified by a read).
 *
 * Registers: /dev/mmcsd0 (whole card).  The board mounts it (FAT, the
 * FAT driver finds the first MBR partition).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <syslog.h>
#include <string.h>
#include <sys/types.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"

#define H           0x80030000u
#define H_GATE_BIT  16

#define CFG         (H + 0x00)
#define STA         (H + 0x04)   /* bit0 FIFO full, bit1 FIFO empty, bit14 clr */
#define INTR        (H + 0x08)   /* read-to-clear, bit6 R1b busy end */
#define DAT         (H + 0x0c)
#define PS          (H + 0x10)
#define IOCON       (H + 0x14)
#define SDC_CFG     (H + 0x20)
#define SDC_CMD     (H + 0x24)
#define SDC_ARG     (H + 0x28)
#define SDC_STA     (H + 0x2c)
#define RESP(n)     (H + 0x30 + 4 * (n))
#define CMDSTA      (H + 0x40)
#define DATSTA      (H + 0x44)
#define R70         (H + 0x70)

#define CLK_STAT    0x80001300u
#define CLK_ON      0x80001340u

#define TIMER2      0x8002a068u          /* 914,062 Hz free-running */
#define TMO_1S      914062u

/* SDC_CMD words (resp type 9:7, data 12:11, write 13, stop 14, idtiming 10) */

#define W_CMD0      0x000
#define W_CMD2      0x502
#define W_CMD3      0x303
#define W_CMD7      0x387
#define W_CMD8      0x088
#define W_CMD9      0x109
#define W_CMD13     0x08d
#define W_CMD16     0x090
#define W_CMD17     0x891
#define W_CMD24     0x2898
#define W_CMD55     0x0b7
#define W_ACMD6     0x086
#define W_ACMD41    0x5a9

#define R1_ERRMASK  0x62d80000u          /* R1 error mask, as the stock firmware uses */

struct sd_s
{
  bool     ready;
  bool     hc;                           /* block addressing */
  const char *mode;                      /* bus width + clock */
  uint32_t errors;                       /* data errors (retried) */
  uint32_t unstable;                     /* sectors needing a vote */
  uint32_t last_datsta;
  uint32_t rca;
  uint32_t nsect;
  char     model[32];
};

static struct sd_s g_sd;
static mutex_t g_sdlock = NXMUTEX_INITIALIZER;

static uint32_t tnow(void)
{
  return getreg32(TIMER2);
}

static void udelay_(uint32_t us)
{
  uint32_t t = tnow();
  uint32_t n = us * 914u / 1000u + 2;

  while (tnow() - t < n)
    {
    }
}

static int sd_cmd(uint32_t word, uint32_t arg)
{
  uint32_t busy = ((word & 0x7f) == 13 || (word & 0x7f) == 12) ? 2 : 1;
  uint32_t t = tnow();

  while (getreg32(SDC_STA) & busy)
    {
      if (tnow() - t > TMO_1S)
        {
          return -EBUSY;
        }
    }

  getreg32(CMDSTA);
  getreg32(DATSTA);
  getreg32(INTR);
  modifyreg32(STA, 0, 0x4000);
  putreg32(arg, SDC_ARG);
  putreg32(word, SDC_CMD);

  t = tnow();
  for (; ; )
    {
      uint32_t s = getreg32(CMDSTA);

      if (s & 1)
        {
          break;
        }

      if (s & 6)
        {
          return (s & 2) ? -ETIMEDOUT : -EILSEQ;
        }

      if (tnow() - t > TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }

  if (((word >> 7) & 7) == 7)                       /* R1b */
    {
      t = tnow();
      while (!(getreg32(INTR) & 0x40) && tnow() - t < TMO_1S)
        {
        }
    }

  return OK;
}

static void sd_set_clock(uint32_t sclkf)
{
  modifyreg32(SDC_CFG, 1u << 16, 0);
  modifyreg32(CFG, 0xff00, sclkf << 8);
  modifyreg32(IOCON, 0xff000000u, (sclkf ? 2 * sclkf : 1) << 24);
  modifyreg32(CFG, 0, 1u << 6);
  modifyreg32(R70, 0x7e, 0);
  modifyreg32(SDC_CFG, 0, 1u << 16);
  udelay_(20);
}

/* Wait until the card is back in 'tran' and ready for data. */

static int sd_wait_ready(void)
{
  uint32_t t = tnow();

  for (; ; )
    {
      int ret = sd_cmd(W_CMD13, g_sd.rca << 16);

      if (ret == OK)
        {
          uint32_t r = getreg32(RESP(0));

          if ((r & 0x100) && ((r >> 9) & 0xf) == 4)
            {
              return OK;
            }
        }

      if (tnow() - t > 2 * TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }
}

static void sd_data_setup(void)
{
  uint32_t t = tnow();

  modifyreg32(SDC_CFG, 0xfff, 512);
  while ((getreg32(SDC_STA) & 6) && tnow() - t < TMO_1S)
    {
    }

  putreg32((getreg32(CFG) & 0x0fffffffu) | 0x10000000u, CFG);  /* PIO */
  modifyreg32(STA, 0, 0x4000);
}

static int sd_data_done(void)
{
  uint32_t t = tnow();

  for (; ; )
    {
      uint32_t s = getreg32(DATSTA);

      /* Errors first: a block can finish (bit0) with a CRC error (bit2). */

      if (s & ~1u)
        {
          g_sd.errors++;
          g_sd.last_datsta = s;
          if ((g_sd.errors & 63) == 1)
            {
              syslog(LOG_WARNING, "sdcard: data error %lu (DATSTA %08lx)\n",
                     (unsigned long)g_sd.errors, (unsigned long)s);
            }
          return -EIO;
        }

      if (s & 1)
        {
          return OK;
        }

      if (tnow() - t > TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }
}

static int sd_read_block(uint32_t sector, FAR uint32_t *buf)
{
  uint32_t t;
  int ret;

  sd_data_setup();
  ret = sd_cmd(W_CMD17, g_sd.hc ? sector : sector * 512);
  if (ret < 0)
    {
      return ret;
    }

  if (getreg32(RESP(0)) & R1_ERRMASK)
    {
      return -EIO;
    }

  t = tnow();
  for (int i = 0; i < 128; )
    {
      if (!(getreg32(STA) & 2))
        {
          buf[i++] = getreg32(DAT);
        }
      else if (tnow() - t > TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }

  return sd_data_done();
}

/* Some cards return different data for weak sectors without any CRC or
 * status error (seen live 2026-11-22: two sectors of a 32 GB card gave a
 * different version roughly 1 read in 50, even at 300 kHz).  So every
 * sector is read twice; if the copies differ, up to 5 more reads are made
 * and the most frequent version wins.
 */

static uint32_t g_vbuf[3][128];                       /* under g_sdlock */

static int sd_read_verified(uint32_t sector, FAR uint32_t *buf)
{
  uint32_t votes[3] = { 0, 0, 0 };
  int nver = 0;
  int ret;

  for (int r = 0; r < 7; r++)
    {
      int k;

      ret = sd_read_block(sector, g_vbuf[2]);
      if (ret < 0)
        {
          static int nlog;

          if (nlog++ < 20)
            {
              syslog(LOG_WARNING, "sdcard: read %lu failed %d (try %d)\n",
                     (unsigned long)sector, ret, r);
            }

          sd_wait_ready();
          continue;
        }

      for (k = 0; k < nver; k++)
        {
          if (memcmp(g_vbuf[k], g_vbuf[2], 512) == 0)
            {
              break;
            }
        }

      if (k == nver && nver < 2)
        {
          memcpy(g_vbuf[nver++], g_vbuf[2], 512);
        }

      if (k < 2)
        {
          votes[k]++;
        }

      if (r == 1 && nver == 1)
        {
          break;                                    /* two equal reads */
        }

      if (votes[0] >= 3 || votes[1] >= 3)
        {
          break;
        }
    }

  if (nver == 0)
    {
      return ret < 0 ? ret : -EIO;
    }

  if (nver > 1 || votes[0] < 2)
    {
      g_sd.unstable++;
      if ((g_sd.unstable & 15) == 1)
        {
          syslog(LOG_WARNING, "sdcard: unstable sector %lu (%lu so far)\n",
                 (unsigned long)sector, (unsigned long)g_sd.unstable);
        }
    }

  memcpy(buf, g_vbuf[votes[1] > votes[0] ? 1 : 0], 512);
  return OK;
}

static int sd_write_block(uint32_t sector, FAR const uint32_t *buf)
{
  uint32_t t;
  int ret;

  sd_data_setup();
  ret = sd_cmd(W_CMD24, g_sd.hc ? sector : sector * 512);
  if (ret < 0)
    {
      return ret;
    }

  if (getreg32(RESP(0)) & R1_ERRMASK)
    {
      return -EIO;
    }

  t = tnow();
  for (int i = 0; i < 128; )
    {
      if (!(getreg32(STA) & 1))                     /* FIFO not full */
        {
          putreg32(buf[i++], DAT);
        }
      else if (tnow() - t > TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }

  ret = sd_data_done();
  if (ret < 0)
    {
      return ret;
    }

  return sd_wait_ready();                            /* programming done */
}

static int sd_card_init(void)
{
  uint32_t t;
  uint32_t ocr;
  bool v2;
  int ret;

  if (getreg32(CLK_STAT) & (1u << H_GATE_BIT))
    {
      putreg32(1u << H_GATE_BIT, CLK_ON);
      udelay_(10);
    }

  /* host init (host 2 only) */

  modifyreg32(CFG, 0, 8);
  udelay_(5);
  modifyreg32(CFG, 8, 0);
  putreg32(0x15400061, CFG);
  putreg32(((getreg32(IOCON) & 0xfff87cffu) + 0x100) & ~0xc0u, IOCON);
  putreg32((getreg32(PS) & ~0xf000u) | 7, PS);
  modifyreg32(SDC_CFG, 1u << 17, 0);   /* 1-bit: may be left 4-bit by a previous run */
  getreg32(INTR);

  sd_set_clock(49);                                  /* ~300 kHz */
  putreg32((getreg32(SDC_CFG) & 0x00ffffffu) | 0x02f00000u, SDC_CFG);
  nxsig_usleep(50000);

  sd_cmd(W_CMD0, 0);
  v2 = sd_cmd(W_CMD8, 0x1aa) == OK && (getreg32(RESP(0)) & 0xfff) == 0x1aa;
  if (!v2)
    {
      udelay_(20);
      sd_cmd(W_CMD0, 0);
    }

  t = tnow();
  do
    {
      ret = sd_cmd(W_CMD55, 0);
      if (ret == OK)
        {
          ret = sd_cmd(W_ACMD41, v2 ? 0x40100000u : 0x00100000u);
        }

      if (ret < 0)
        {
          return ret;
        }

      ocr = getreg32(RESP(0));
      if (tnow() - t > TMO_1S)
        {
          return -ETIMEDOUT;
        }
    }
  while (!(ocr & 0x80000000u));

  g_sd.hc = (ocr >> 30) & 1;

  ret = sd_cmd(W_CMD2, 0);
  if (ret < 0)
    {
      return ret;
    }

  /* CID: RESP3 = bits 127:96 (MID, OID, PNM[0]), RESP2 = PNM[1..4] */

  {
    uint32_t c3 = getreg32(RESP(3));
    uint32_t c2 = getreg32(RESP(2));
    char pnm[6];

    pnm[0] = c3 & 0xff;
    pnm[1] = c2 >> 24;
    pnm[2] = c2 >> 16;
    pnm[3] = c2 >> 8;
    pnm[4] = c2;
    pnm[5] = 0;
    for (int i = 0; i < 5; i++)
      {
        if (pnm[i] < 0x20 || pnm[i] > 0x7e)
          {
            pnm[i] = '?';
          }
      }

    snprintf(g_sd.model, sizeof(g_sd.model), "microSD %s", pnm);
  }

  ret = sd_cmd(W_CMD3, 0);
  if (ret < 0)
    {
      return ret;
    }

  g_sd.rca = getreg32(RESP(0)) >> 16;

  ret = sd_cmd(W_CMD9, g_sd.rca << 16);
  if (ret < 0)
    {
      return ret;
    }

  {
    uint32_t c3 = getreg32(RESP(3));
    uint32_t c2 = getreg32(RESP(2));
    uint32_t c1 = getreg32(RESP(1));

    if ((c3 >> 30) == 1)                             /* CSD v2 */
      {
        uint32_t csize = ((c2 & 0x3f) << 16) | (c1 >> 16);

        g_sd.nsect = (csize + 1) * 1024;
      }
    else                                             /* CSD v1 */
      {
        uint32_t rbl = (c2 >> 16) & 0xf;
        uint32_t csize = ((c2 & 0x3ff) << 2) | (c1 >> 30);
        uint32_t mult = (c1 >> 15) & 7;

        g_sd.nsect = ((csize + 1) << (mult + 2)) << rbl >> 9;
      }
  }

  ret = sd_cmd(W_CMD7, g_sd.rca << 16);
  if (ret < 0)
    {
      return ret;
    }

  if (!g_sd.hc)
    {
      sd_cmd(W_CMD16, 512);
    }

  /* Try the fastest mode first and verify it with a read of sector 0:
   *   4-bit 14.6 MHz (as the stock firmware: SCLKF 1, IOCON 7), 4-bit 3.7 MHz,
   *   1-bit 3.7 MHz (known good).
   */

  modifyreg32(SDC_CFG, 0, 0xff000000u);              /* max data timeout */

  {
    static const struct
    {
      bool wide;
      uint8_t sclkf;
      uint8_t iocon;
      const char *name;
    }
    modes[] =
    {
      { true,  1, 2, "4-bit 14.6 MHz" },
      { true,  4, 8, "4-bit 3.7 MHz" },
      { false, 4, 8, "1-bit 3.7 MHz" },
    };

    static uint32_t probe[128];
    static uint32_t ref[128];
    bool bus4 = false;
    bool haveref;

    /* Reference copy of sector 0 at the identification clock (~300 kHz,
     * 1-bit): a mode is only accepted if it returns the same bytes (two
     * equal all-0xff reads are not proof of a working bus).
     */

    modifyreg32(IOCON, 0xff000000u, 98u << 24);      /* 2 * SCLKF 49 */
    haveref = sd_read_block(0, ref) == OK && sd_read_block(0, probe) == OK &&
              memcmp(ref, probe, 512) == 0;
    if (!haveref)
      {
        syslog(LOG_WARNING, "sdcard: no stable reference read of sector 0\n");
      }

    for (int m = 0; m < 3; m++)
      {
        if (modes[m].wide != bus4)
          {
            if (sd_cmd(W_CMD55, g_sd.rca << 16) != OK ||
                sd_cmd(W_ACMD6, modes[m].wide ? 2 : 0) != OK)
              {
                continue;
              }

            bus4 = modes[m].wide;
          }

        modifyreg32(SDC_CFG, 1u << 17, bus4 ? (1u << 17) : 0);
        sd_set_clock(modes[m].sclkf);
        modifyreg32(IOCON, 0xff000000u, (uint32_t)modes[m].iocon << 24);
        g_sd.mode = modes[m].name;

        if (sd_read_block(0, probe) == OK &&
            (!haveref || memcmp(probe, ref, 512) == 0) &&
            sd_read_block(0, probe) == OK &&
            (!haveref || memcmp(probe, ref, 512) == 0))
          {
            break;
          }

        syslog(LOG_WARNING, "sdcard: %s failed, slowing down\n",
               modes[m].name);
        sd_wait_ready();
      }
  }


  ret = sd_wait_ready();
  if (ret < 0)
    {
      return ret;
    }

  g_sd.ready = true;
  return OK;
}

/* Block driver */

static int sd_open(FAR struct inode *inode)
{
  return OK;
}

static int sd_close(FAR struct inode *inode)
{
  return OK;
}

static ssize_t sd_xfer(FAR unsigned char *buffer, blkcnt_t start,
                       unsigned int nsectors, bool write)
{
  static uint32_t bounce[128];                       /* under g_sdlock */
  int ret;

  if (!g_sd.ready)
    {
      return -ENODEV;
    }

  /* blkcnt_t may be unsigned 32-bit: compare without overflow */

  if ((uint64_t)start >= g_sd.nsect ||
      (uint64_t)nsectors > g_sd.nsect - (uint64_t)start)
    {
      static int nlog;

      if (nlog++ < 5)
        {
          syslog(LOG_WARNING, "sdcard: bad request start %llu n %u\n",
                 (unsigned long long)start, nsectors);
        }

      return -EINVAL;
    }

  ret = nxmutex_lock(&g_sdlock);
  if (ret < 0)
    {
      return ret;
    }

  for (unsigned int i = 0; i < nsectors; i++)
    {
      FAR unsigned char *p = buffer + i * 512;
      bool aligned = ((uintptr_t)p & 3) == 0;
      FAR uint32_t *w = aligned ? (FAR uint32_t *)p : bounce;

      if (write && !aligned)
        {
          memcpy(bounce, p, 512);
        }

      ret = -EIO;
      for (int tries = 0; tries < 3 && ret < 0; tries++)
        {
          ret = write ? sd_write_block(start + i, w)
                      : sd_read_verified(start + i, w);
          if (ret < 0)
            {
              sd_wait_ready();
            }
        }

      if (ret < 0)
        {
          nxmutex_unlock(&g_sdlock);
          return i > 0 ? (ssize_t)i : ret;
        }

      if (!write && !aligned)
        {
          memcpy(p, bounce, 512);
        }
    }

  nxmutex_unlock(&g_sdlock);
  return nsectors;
}

static ssize_t sd_read(FAR struct inode *inode, FAR unsigned char *buffer,
                       blkcnt_t start, unsigned int nsectors)
{
  return sd_xfer(buffer, start, nsectors, false);
}

static ssize_t sd_write(FAR struct inode *inode,
                        FAR const unsigned char *buffer, blkcnt_t start,
                        unsigned int nsectors)
{
  return sd_xfer((FAR unsigned char *)buffer, start, nsectors, true);
}

static int sd_geometry(FAR struct inode *inode, FAR struct geometry *geo)
{
  if (geo == NULL)
    {
      return -EINVAL;
    }

  memset(geo, 0, sizeof(*geo));
  geo->geo_available    = g_sd.ready;
  geo->geo_mediachanged = false;
  geo->geo_writeenabled = true;
  geo->geo_nsectors     = g_sd.nsect;
  geo->geo_sectorsize   = 512;
  strlcpy(geo->geo_model, g_sd.model, sizeof(geo->geo_model));
  return OK;
}

static int sd_ioctl(FAR struct inode *inode, int cmd, unsigned long arg)
{
  if (cmd == BIOC_FLUSH)
    {
      return OK;                                     /* no write cache */
    }

  return -ENOTTY;
}

static const struct block_operations g_sd_bops =
{
  .open     = sd_open,
  .close    = sd_close,
  .read     = sd_read,
  .write    = sd_write,
  .geometry = sd_geometry,
  .ioctl    = sd_ioctl,
};

int mt3351_sdcard_initialize(void)
{
  int ret = sd_card_init();

  if (ret < 0)
    {
      syslog(LOG_ERR, "sdcard: init failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "sdcard: %s, %lu sectors (%lu MB), %s, %s\n",
         g_sd.model, (unsigned long)g_sd.nsect,
         (unsigned long)(g_sd.nsect >> 11), g_sd.hc ? "SDHC" : "SDSC",
         g_sd.mode);
  return register_blockdriver("/dev/mmcsd0", &g_sd_bops, 0666, NULL);
}
