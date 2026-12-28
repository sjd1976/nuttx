/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_sdcard.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SD card on the OMAP MMC/SD host at 0xfffb7800 (TI SPRU765), polled.
 * Registers /dev/mmcsd0 starting at the first partition, if there is one.
 * There is no card detect line in use: the card is set up once at boot.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"

#define MMC(o)       (0xfffb7800 + (o))
#define MMC_CMD      MMC(0x00)
#define MMC_ARGL     MMC(0x04)
#define MMC_ARGH     MMC(0x08)
#define MMC_CON      MMC(0x0c)
#define MMC_STAT     MMC(0x10)
#define MMC_IE       MMC(0x14)
#define MMC_CTO      MMC(0x18)
#define MMC_DTO      MMC(0x1c)
#define MMC_DATA     MMC(0x20)
#define MMC_BLEN     MMC(0x24)
#define MMC_NBLK     MMC(0x28)
#define MMC_BUF      MMC(0x2c)
#define MMC_SDIO     MMC(0x34)
#define MMC_RSP(n)   MMC(0x40 + 4 * (n))         /* 16 bits each */
#define MMC_CLKEN    0xfffe1080                  /* bit 23 */

#define CON_WIDE     0x8000
#define CON_POWER    0x0800
#define ST_EOC       0x0001                      /* command done */
#define ST_CB        0x0004                      /* card busy */
#define ST_BRS       0x0008                      /* data done */
#define ST_EOFB      0x0010                      /* busy ended */
#define ST_DTO       0x0020
#define ST_DCRC      0x0040
#define ST_CTO       0x0080
#define ST_CCRC      0x0100
#define ST_AF        0x0400                      /* receive FIFO level */
#define ST_AE        0x0800                      /* send FIFO level */
#define ST_CERR      0x4000

/* Command word: index, response type, busy, class, direction */

#define R0           0x0000
#define R1           0x0100
#define R1B          0x0900
#define R2           0x0200
#define R3           0x0300                      /* also R7: no CRC check */
#define R6           0x0600
#define BC           0x0000
#define BCR          0x1000
#define AC           0x2000
#define ADTC         0x3000
#define RD           0x8000
#define INIT         0x0080                      /* 80 clocks first */

#define R1_ERRMASK   0x62d80000
#define FIFO_HW      32                          /* half words */
#define MAXBLK       128
#define MS(n)        (OMAP_SYNC32K_HZ * (n) / 1000)

struct sd_s
{
  bool     ready;
  bool     hc;
  bool     wide;
  int      div;
  uint32_t rca;
  uint32_t nsect;                                /* of the partition */
  uint32_t first;
  uint32_t errors;
  char     model[24];
};

static struct sd_s g_sd;
static mutex_t g_lock = NXMUTEX_INITIALIZER;

static uint32_t now(void)
{
  return getreg32(OMAP_SYNC32K);
}

static uint32_t rsp(int hi)
{
  return (uint32_t)getreg16(MMC_RSP(hi)) << 16 | getreg16(MMC_RSP(hi - 1));
}

static int sd_cmd(uint32_t word, uint32_t arg)
{
  uint32_t t = now();
  uint16_t st;

  putreg16(0xffff, MMC_STAT);
  putreg16(arg & 0xffff, MMC_ARGL);
  putreg16(arg >> 16, MMC_ARGH);
  putreg16(word, MMC_CMD);
  for (; ; )
    {
      st = getreg16(MMC_STAT);
      if ((st & (ST_CTO | ST_CCRC | ST_CERR)) != 0)
        {
          return (st & ST_CTO) != 0 ? -ETIMEDOUT : -EIO;
        }

      if ((st & ST_EOC) != 0)
        {
          return OK;
        }

      if (now() - t > MS(200))
        {
          return -ETIMEDOUT;
        }
    }
}

static void sd_con(void)
{
  putreg16((g_sd.wide ? CON_WIDE : 0) | CON_POWER | g_sd.div, MMC_CON);
  up_udelay(100);
}

/* Until the card is back in the transfer state and accepts data */

static int sd_wait_ready(void)
{
  uint32_t t = now();

  while (now() - t < MS(1000))
    {
      if (sd_cmd(13 | R1 | AC, g_sd.rca << 16) == OK &&
          (rsp(7) & 0x1f00) == 0x0900)
        {
          return OK;
        }

      if (now() - t > MS(5))
        {
          nxsig_usleep(1000);
        }
    }

  return -ETIMEDOUT;
}

static int sd_blocks(uint32_t sector, FAR uint8_t *buf, int nblk, bool wr)
{
  int left = nblk * 256;
  uint32_t t0 = now();
  uint32_t t1;
  uint32_t t2;
  uint32_t t;
  uint16_t st;
  int ret;

  putreg16(511, MMC_BLEN);
  putreg16(nblk - 1, MMC_NBLK);
  putreg16(wr ? FIFO_HW - 1 : (FIFO_HW - 1) << 8, MMC_BUF);

  ret = sd_cmd((wr ? 25 : 18 | RD) | R1 | ADTC,
               g_sd.hc ? sector : sector * 512);
  if (ret < 0)
    {
      return ret;
    }

  if ((rsp(7) & R1_ERRMASK) != 0)
    {
      ret = -EIO;
    }

  t1 = now();
  t = t1;
  while (ret == OK && left > 0)
    {
      st = getreg16(MMC_STAT);
      if ((st & (ST_DTO | ST_DCRC | ST_CERR)) != 0)
        {
          ret = -EIO;
        }
      else if ((st & (wr ? ST_AE : ST_AF | ST_BRS)) != 0)
        {
          int n = left < FIFO_HW ? left : FIFO_HW;

          putreg16(wr ? ST_AE : ST_AF, MMC_STAT);
          left -= n;
          for (; n > 0; n--, buf += 2)
            {
              if (wr)
                {
                  putreg16(buf[0] | buf[1] << 8, MMC_DATA);
                }
              else
                {
                  uint16_t v = getreg16(MMC_DATA);

                  buf[0] = v;
                  buf[1] = v >> 8;
                }
            }

          t = now();
        }
      else if (now() - t > MS(1000))
        {
          ret = -ETIMEDOUT;
        }
    }

  /* The last block's CRC (read) or the end of the transfer (write) */

  while (ret == OK)
    {
      st = getreg16(MMC_STAT);
      if ((st & (ST_DTO | ST_DCRC | ST_CERR)) != 0)
        {
          ret = -EIO;
        }
      else if ((st & ST_BRS) != 0)
        {
          break;
        }
      else if (now() - t > MS(1000))
        {
          ret = -ETIMEDOUT;
        }
    }

  t2 = now();
  sd_cmd(12 | (wr ? R1B : R1) | AC, 0);
  if (sd_wait_ready() < 0 && ret == OK)
    {
      ret = -EIO;
    }

  t = now();
  if (t - t0 > MS(80))
    {
      syslog(LOG_INFO, "sdcard: slow %s %lu+%d: %lu ms, data %lu, end %lu\n",
             wr ? "write" : "read", (unsigned long)sector, nblk,
             (unsigned long)((t - t0) * 1000 / OMAP_SYNC32K_HZ),
             (unsigned long)((t2 - t1) * 1000 / OMAP_SYNC32K_HZ),
             (unsigned long)((t - t2) * 1000 / OMAP_SYNC32K_HZ));
    }

  return ret;
}

static ssize_t sd_xfer(FAR uint8_t *buf, blkcnt_t start, unsigned int n,
                       bool wr)
{
  unsigned int done = 0;
  int ret;

  if (!g_sd.ready)
    {
      return -ENODEV;
    }

  if ((uint64_t)start >= g_sd.nsect ||
      (uint64_t)n > g_sd.nsect - (uint64_t)start)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_lock);
  if (ret < 0)
    {
      return ret;
    }

  while (done < n)
    {
      int k = n - done < MAXBLK ? n - done : MAXBLK;

      ret = -EIO;
      for (int i = 0; i < 4 && ret < 0; i++)
        {
          ret = sd_blocks(g_sd.first + start + done, buf + done * 512, k,
                          wr);
          if (ret < 0)
            {
              g_sd.errors++;
              syslog(LOG_WARNING, "sdcard: %s %lu failed: %d\n",
                     wr ? "write" : "read",
                     (unsigned long)(start + done), ret);
            }
        }

      if (ret < 0)
        {
          break;
        }

      done += k;
    }

  nxmutex_unlock(&g_lock);
  return done > 0 ? (ssize_t)done : ret;
}

static int sd_card_init(void)
{
  static uint8_t sect[512];
  uint32_t t;
  uint32_t c;
  bool v2;
  int ret;

  putreg32(getreg32(MMC_CLKEN) | 1 << 23, MMC_CLKEN);
  putreg16(0, MMC_CON);
  putreg16(0, MMC_IE);
  putreg16(0xfd, MMC_CTO);
  putreg16(0xffff, MMC_DTO);
  putreg16(0x20, MMC_SDIO);                      /* data timeout x 1024 */

  g_sd.wide = false;
  g_sd.div = 240;                                /* 48 MHz / 240 = 200 kHz */
  sd_con();
  putreg16(0xffff, MMC_STAT);
  putreg16(INIT, MMC_CMD);
  nxsig_usleep(5000);

  sd_cmd(0 | R0 | BC, 0);
  nxsig_usleep(2000);
  v2 = sd_cmd(8 | R3 | BCR, 0x1aa) == OK && (rsp(7) & 0xfff) == 0x1aa;
  if (!v2)
    {
      sd_cmd(0 | R0 | BC, 0);
      nxsig_usleep(2000);
    }

  t = now();
  do
    {
      ret = sd_cmd(55 | R1 | AC, 0);
      if (ret == OK)
        {
          ret = sd_cmd(41 | R3 | BCR, 0x00300000 | (v2 ? 1 << 30 : 0));
        }

      if (ret < 0)
        {
          return -ENODEV;
        }

      c = rsp(7);
      if (now() - t > MS(1500))
        {
          return -ETIMEDOUT;
        }

      nxsig_usleep(10000);
    }
  while ((c >> 31) == 0);

  g_sd.hc = (c >> 30) & 1;
  if ((ret = sd_cmd(2 | R2 | BCR, 0)) < 0)
    {
      return ret;
    }

  c = rsp(5);
  snprintf(g_sd.model, sizeof(g_sd.model), "SD %c%c%c%c%c",
           (int)(rsp(7) & 0x7f), (int)(c >> 24 & 0x7f),
           (int)(c >> 16 & 0x7f), (int)(c >> 8 & 0x7f), (int)(c & 0x7f));
  if ((ret = sd_cmd(3 | R6 | BCR, 0)) < 0)
    {
      return ret;
    }

  g_sd.rca = rsp(7) >> 16;
  if ((ret = sd_cmd(9 | R2 | AC, g_sd.rca << 16)) < 0)
    {
      return ret;
    }

  if ((rsp(7) >> 30) == 1)                       /* CSD version 2 */
    {
      g_sd.nsect = (((rsp(5) & 0x3f) << 16 | rsp(3) >> 16) + 1) * 1024;
    }
  else
    {
      uint32_t size = (rsp(5) & 0x3ff) << 2 | rsp(3) >> 30;

      g_sd.nsect = ((size + 1) << (((rsp(3) >> 15) & 7) + 2)) <<
                   ((rsp(5) >> 16) & 15) >> 9;
    }

  if ((ret = sd_cmd(7 | R1B | AC, g_sd.rca << 16)) < 0)
    {
      return ret;
    }

  sd_wait_ready();
  if (!g_sd.hc)
    {
      sd_cmd(16 | R1 | AC, 512);
    }

  if (sd_cmd(55 | R1 | AC, g_sd.rca << 16) == OK &&
      sd_cmd(6 | R1 | AC, 2) == OK)
    {
      g_sd.wide = true;
    }

  /* 24 MHz like the stock firmware, else 12 MHz */

  g_sd.div = 2;
  sd_con();
  ret = sd_blocks(0, sect, 1, false);
  if (ret < 0)
    {
      g_sd.div = 4;
      sd_con();
      ret = sd_blocks(0, sect, 1, false);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* Partition table?  A FAT boot sector starts with a jump instead. */

  if (sect[510] == 0x55 && sect[511] == 0xaa && sect[0] != 0xeb &&
      sect[0] != 0xe9)
    {
      FAR uint8_t *p = sect + 446;
      uint32_t first = p[8] | p[9] << 8 | p[10] << 16 |
                       (uint32_t)p[11] << 24;
      uint32_t n = p[12] | p[13] << 8 | p[14] << 16 |
                   (uint32_t)p[15] << 24;

      if (p[4] != 0 && first < g_sd.nsect && n <= g_sd.nsect - first)
        {
          g_sd.first = first;
          g_sd.nsect = n;
        }
    }

  g_sd.ready = true;
  return OK;
}

static int sd_open(FAR struct inode *inode)
{
  return OK;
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
  return sd_xfer((FAR uint8_t *)buffer, start, nsectors, true);
}

static int sd_geometry(FAR struct inode *inode, FAR struct geometry *geo)
{
  memset(geo, 0, sizeof(*geo));
  geo->geo_available    = g_sd.ready;
  geo->geo_writeenabled = true;
  geo->geo_nsectors     = g_sd.nsect;
  geo->geo_sectorsize   = 512;
  strlcpy(geo->geo_model, g_sd.model, sizeof(geo->geo_model));
  return OK;
}

static int sd_ioctl(FAR struct inode *inode, int cmd, unsigned long arg)
{
  return cmd == BIOC_FLUSH ? OK : -ENOTTY;       /* no write cache */
}

static const struct block_operations g_sd_bops =
{
  .open     = sd_open,
  .close    = sd_open,
  .read     = sd_read,
  .write    = sd_write,
  .geometry = sd_geometry,
  .ioctl    = sd_ioctl,
};

int omap16xx_sdcard_initialize(void)
{
  int ret = sd_card_init();

  if (ret < 0)
    {
      syslog(LOG_ERR, "sdcard: init failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "sdcard: %s, %lu MB at sector %lu, %s, %d-bit %d MHz\n",
         g_sd.model, (unsigned long)(g_sd.nsect >> 11),
         (unsigned long)g_sd.first, g_sd.hc ? "SDHC" : "SDSC",
         g_sd.wide ? 4 : 1, 48 / g_sd.div);
  return register_blockdriver("/dev/mmcsd0", &g_sd_bops, 0666, NULL);
}
