/****************************************************************************
 * arch/arm/src/mt3351/mt3351_emmc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * READ-ONLY block driver for the nuvi52 eMMC on MSDC host 0 (0x8002e000).
 *
 * The boot loader leaves the card initialised (RCA 1, 'tran' state, sector
 * addressing, 512-byte blocks), so this driver only replays the loader's
 * polled single-block read path (LIVE-confirmed with the bare-metal
 * emmc_read / emmc_dump programs and a full firmware-area backup).
 *
 * SAFETY: the firmware area of this eMMC holds the boot block and the
 * corner-hold recovery loader.  This driver can issue CMD13 (status), CMD17
 * (read one block) and, only with CONFIG_MT3351_EMMC_WRITE, CMD24 (write one
 * block) and CMD12 (stop, no data: cleanup after a failed write); every
 * other command is refused in emmc_cmd().  emmc_cmd() itself
 * refuses CMD24 for any sector outside [WRITE_FIRST, WRITE_END) = the GARMIN
 * volume, so no caller can reach the firmware area (sectors 0..118783: boot
 * block, recovery loader, region 0x0e, METADATASIG at 118776).
 *
 * Writes (CONFIG_MT3351_EMMC_WRITE, /dev/garmin only) use the standard
 * single-block write: card must be in 'tran', CMD24, 512
 * bytes PIO, then CMD13 until READY_FOR_DATA in 'tran' with no error bits
 * (2 s limit).  Every written block is read back and compared.
 *
 * Devices:
 *   /dev/mmcblk0   the whole eMMC (7,733,248 sectors)
 *   /dev/garmin    sectors 118784.. = the FAT32 "GARMIN" volume that USB mass
 *                  storage exposes (no partition table on it)
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <syslog.h>
#include <sys/types.h>

#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "chip.h"

#ifdef CONFIG_MT3351_FWUPDATE
#  include <stdio.h>
#  include <arch/board/board.h>
#endif

#define MSDC        0x8002e000
#define MSDC_CFG    (MSDC + 0x00)
#define MSDC_STA    (MSDC + 0x04)    /* bit1 FIFO empty, bit14 clear */
#define MSDC_DAT    (MSDC + 0x0c)
#define SDC_CFG     (MSDC + 0x20)    /* bits 11:0 block length */
#define SDC_CMD     (MSDC + 0x24)
#define SDC_ARG     (MSDC + 0x28)
#define SDC_STA     (MSDC + 0x2c)    /* bit0 cmd busy, bit1 dat busy */
#define SDC_RESP0   (MSDC + 0x30)
#define SDC_CMDSTA  (MSDC + 0x40)    /* bit0 done, bit1 timeout, bit2 crc */
#define SDC_DATSTA  (MSDC + 0x44)

#define TIMER2      0x8002a068       /* 914,062 Hz free-running */
#define TMO         914062u          /* 1 s */

#define RCA         1u
#define EMMC_NSECT  7733248u
#define GARMIN_FIRST 118784u

#ifdef CONFIG_MT3351_EMMC_WRITE
/* The only sectors CMD24 may ever address: the GARMIN FAT32 volume. */

#  define WRITE_FIRST GARMIN_FIRST
#  define WRITE_END   EMMC_NSECT
#endif

#define R1_CMDERR   0x62d80000u      /* Garmin's mask for the CMD24 reply */
#define R1_PRGERR   0x00f80000u      /* Garmin: bits 23..19 while polling */
#define R1_READY    (1u << 8)        /* READY_FOR_DATA */

/* Last write, for post-mortem reads from the monitor: kept in non-cached
 * RAM at 0x11ef0100 (next to the monitor's STAY marker), which survives a
 * watchdog reset.  step: 1 status, 2 CMD24, 3 data, 4 data done,
 * 5 programming, 6 read-back, 7 compare, 0x10 ok.
 */

struct emmc_dbg_s
{
  uint32_t magic;                    /* 'EMWD' */
  uint32_t count;
  uint32_t sector;
  uint32_t step;
  int32_t  ret;
  uint32_t r1;
  uint32_t sta;
  uint32_t sdcsta;
  uint32_t datsta;
  uint32_t stop_r1;
  uint32_t intr;                     /* MSDC +0x08 after the CMD24 reply */
  uint32_t t_data;                   /* timer ticks: data pushed */
  uint32_t t_done;                   /* timer ticks: done / timeout */
  uint32_t fifo_sta;                 /* MSDC_STA after the data */
  uint32_t sdccfg;                   /* SDC_CFG at the end */
  uint32_t ps;                       /* MSDC_PS (pin levels) at the end */
  uint32_t post_r1;                  /* CMD13 after the controller reset */
  uint32_t post_ret;
};

/* Writes use PIO.  Garmin writes the eMMC with GDMA channel 8 (0x80023900,
 * CON 0x8216), but
 * that stalled after 4 words here; PIO with the SD host's MSDC_CFG mode
 * after a controller reset works (2026-12-17).
 */

#define g_emmc_dbg (*(volatile struct emmc_dbg_s *)0x11ef0100)

struct emmc_part_s
{
  uint32_t first;
  uint32_t count;
  const char *model;
};

static struct emmc_part_s g_whole =
{
  0, EMMC_NSECT, "nuvi52 eMMC (read-only)"
};

static struct emmc_part_s g_garmin =
{
  GARMIN_FIRST, EMMC_NSECT - GARMIN_FIRST,
#ifdef CONFIG_MT3351_EMMC_WRITE
  "nuvi52 GARMIN volume"
#else
  "nuvi52 GARMIN volume (read-only)"
#endif
};

#ifdef CONFIG_MT3351_EMMC_WRITE
/* Test device: the unused eMMC tail after the GARMIN FAT volume (which
 * ends at 118784 + 7514848 = 7633632), reachable with 32-bit offsets.
 */

#  define TAIL_FIRST 7633632u

static struct emmc_part_s g_tail =
{
  TAIL_FIRST, EMMC_NSECT - TAIL_FIRST, "nuvi52 eMMC unused tail (test)"
};
#endif

static mutex_t g_lock = NXMUTEX_INITIALIZER;

#ifdef CONFIG_MT3351_FWUPDATE
/* Region 0x0e (System Software) on the eMMC: 13824..118775.  118776 is
 * METADATASIG and everything below 13824 is boot block / recovery loader:
 * never written.  The window is only open while fwu_install() holds
 * g_lock.
 */

#  define REGION_FIRST   13824u
#  define REGION_END     118776u
#  define FWU_TEST_FIRST 73824u          /* unused part of region 0x0e */

static bool g_fwu_window;
#endif

static bool wait_clear(uint32_t reg, uint32_t mask)
{
  uint32_t t = getreg32(TIMER2);

  while (getreg32(reg) & mask)
    {
      if (getreg32(TIMER2) - t > TMO)
        {
          return false;
        }
    }

  return true;
}

/* Only CMD13, CMD17 and (with CONFIG_MT3351_EMMC_WRITE) CMD24 inside the
 * write window and CMD12 can ever be sent.
 */

static int emmc_cmd(uint32_t cmd, uint32_t arg, FAR uint32_t *resp)
{
  uint32_t word;
  uint32_t t;

  if (cmd == 13)
    {
      word = 13 | (1u << 7);                         /* R1, no data */
    }
  else if (cmd == 17)
    {
      word = 17 | (1u << 7) | (1u << 11);            /* R1, single block read */
    }
#ifdef CONFIG_MT3351_EMMC_WRITE
  else if (cmd == 24)
    {
      if (arg < WRITE_FIRST || arg >= WRITE_END)
        {
#ifdef CONFIG_MT3351_FWUPDATE
          if (!(g_fwu_window && arg >= REGION_FIRST && arg < REGION_END))
#endif
            {
              return -EPERM;                         /* outside the window */
            }
        }

      word = 24 | (1u << 7) | (1u << 11) | (1u << 13); /* R1, 1 block, write */
    }
  else if (cmd == 12)
    {
      word = 12 | (7u << 7) | (1u << 14);            /* R1b, stop: no data */
    }
#endif
  else
    {
      return -EPERM;                                 /* never anything else */
    }

  if (!wait_clear(SDC_STA, (cmd == 13 || cmd == 12) ? 1 : 3))
    {
      return -EBUSY;
    }

  modifyreg32(MSDC_STA, 0, 0x4000);
  putreg32(arg, SDC_ARG);
  putreg32(word, SDC_CMD);

  t = getreg32(TIMER2);
  for (; ; )
    {
      uint32_t s = getreg32(SDC_CMDSTA);

      if (s & 6)
        {
          return -EIO;
        }

      if (s & 1)
        {
          break;
        }

      if (getreg32(TIMER2) - t > TMO)
        {
          return -ETIMEDOUT;
        }
    }

  *resp = getreg32(SDC_RESP0);
  return OK;
}

static int emmc_read_block(uint32_t sector, FAR uint32_t *buf)
{
  uint32_t cfg;
  uint32_t r;
  uint32_t t;
  int ret;

  ret = emmc_cmd(13, RCA << 16, &r);
  if (ret < 0)
    {
      return ret;
    }

  if (((r >> 9) & 0xf) != 4)                         /* must be 'tran' */
    {
      return -EIO;
    }

  modifyreg32(SDC_CFG, 0xfff, 512);
  if (!wait_clear(SDC_STA, 6))
    {
      return -EBUSY;
    }

  cfg = getreg32(MSDC_CFG);
  putreg32((cfg & 0x0fffffff) | 0x10000000, MSDC_CFG); /* PIO */
  modifyreg32(MSDC_STA, 0, 0x4000);

  ret = emmc_cmd(17, sector, &r);
  if (ret == OK && (r & 0x62d80000) != 0)
    {
      ret = -EIO;
    }

  if (ret == OK)
    {
      t = getreg32(TIMER2);
      for (int i = 0; i < 128 && ret == OK; )
        {
          if (!(getreg32(MSDC_STA) & 2))
            {
              buf[i++] = getreg32(MSDC_DAT);
            }
          else if (getreg32(TIMER2) - t > TMO)
            {
              ret = -ETIMEDOUT;
            }
        }

      t = getreg32(TIMER2);
      while (ret == OK)
        {
          uint32_t s = getreg32(SDC_DATSTA);

          if (s & 6)
            {
              ret = -EIO;
            }
          else if (s & 1)
            {
              break;
            }
          else if (getreg32(TIMER2) - t > TMO)
            {
              ret = -ETIMEDOUT;
            }
        }
    }

  putreg32(cfg, MSDC_CFG);                           /* restore mode */
  return ret;
}

#ifdef CONFIG_MT3351_EMMC_WRITE
/* After a failed write: CMD12 (stop) and wait until the card is ready
 * again, so the controller is never left
 * waiting for data.
 */

static void emmc_write_abort(void)
{
  uint32_t r = 0;
  uint32_t t;
  int ret;

  /* Stuck in the data phase: reset the controller state machine (MSDC_CFG
   * bit 3 pulse), then ask the card where it is.
   */

  if (getreg32(SDC_STA) & 3)
    {
      modifyreg32(MSDC_CFG, 0, 8);
      t = getreg32(TIMER2);
      while (getreg32(TIMER2) - t < 32)
        {
        }

      modifyreg32(MSDC_CFG, 8, 0);
      t = getreg32(TIMER2);
      while (getreg32(TIMER2) - t < 32)
        {
        }
    }

  ret = emmc_cmd(13, RCA << 16, &r);
  g_emmc_dbg.post_ret = ret;
  g_emmc_dbg.post_r1 = r;

  if (ret == OK && ((r >> 9) & 0xf) == 4)
    {
      return;                                        /* already in 'tran' */
    }

  r = 0;
  emmc_cmd(12, 0, &r);                               /* leave rcv/data */
  g_emmc_dbg.stop_r1 = r;
  t = getreg32(TIMER2);
  while (emmc_cmd(13, RCA << 16, &r) == OK && !(r & R1_READY) &&
         getreg32(TIMER2) - t < 2 * TMO)
    {
    }
}

static int emmc_write_block(uint32_t sector, FAR const uint32_t *buf)
{
  FAR volatile struct emmc_dbg_s *d = &g_emmc_dbg;
  uint32_t cfg;
  uint32_t r;
  uint32_t t;
  bool sent = false;
  int ret;

  d->magic  = 0x44574d45;                            /* "EMWD" */
  d->count++;
  d->sector = sector;
  d->step   = 1;
  d->r1     = 0;
  d->stop_r1 = 0;
  d->datsta  = 0;
  d->fifo_sta = 0;
  d->intr = 0;
  d->post_r1 = 0;
  d->post_ret = 0;

  ret = emmc_cmd(13, RCA << 16, &r);
  if (ret == OK && ((r >> 9) & 0xf) != 4)            /* must be 'tran' */
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      goto out;
    }

  /* A read (the loader's DMA reads, but also our own PIO reads, which keep
   * the loader's MSDC_CFG bit 17) leaves the controller's data path such
   * that CPU writes to the FIFO vanish: reset the controller before every
   * write (MSDC_CFG bit 3 pulse).  Found with a bare-metal eMMC write
   * test; first-write-only was not enough.
   */

    {
      modifyreg32(MSDC_CFG, 0, 8);
      t = getreg32(TIMER2);
      while (getreg32(TIMER2) - t < 32)
        {
        }

      modifyreg32(MSDC_CFG, 8, 0);
      t = getreg32(TIMER2);
      while (getreg32(TIMER2) - t < 32)
        {
        }

    }

  modifyreg32(SDC_CFG, 0xfff, 512);
  if (!wait_clear(SDC_STA, 6))
    {
      ret = -EBUSY;
      goto out;
    }

  cfg = getreg32(MSDC_CFG);
  /* PIO like the working SD host: mode 1, bits 17 (DMA enable?) and 21
   * clear; the loader leaves the eMMC host at 0x45620161.
   */

  putreg32((cfg & 0x0fddffff) | 0x10000000, MSDC_CFG);
  modifyreg32(MSDC_STA, 0, 0x4000);

  getreg32(SDC_CMDSTA);                              /* read-to-clear, as */
  getreg32(SDC_DATSTA);                              /* the SD driver does */
  getreg32(MSDC + 0x08);

  d->step = 2;
  ret = emmc_cmd(24, sector, &r);                    /* window-checked */
  d->r1 = r;
  if (ret == OK)
    {
      sent = true;
      if (r & R1_CMDERR)
        {
          ret = -EIO;
        }
    }

  if (ret == OK)
    {
      d->step = 3;
      d->intr = getreg32(MSDC + 0x08);               /* acknowledge, as */
                                                     /* Garmin's ISR does */
      t = getreg32(TIMER2);
      for (int i = 0; i < 128 && ret == OK; )
        {
          if (!(getreg32(MSDC_STA) & 1))             /* FIFO not full */
            {
              putreg32(buf[i++], MSDC_DAT);
            }
          else if (getreg32(TIMER2) - t > TMO)
            {
              ret = -ETIMEDOUT;
            }
        }

      d->t_data = getreg32(TIMER2) - t;
      d->fifo_sta = getreg32(MSDC_STA);
    }

  /* Data done (CRC status from the card), max 3 s. */

  if (ret == OK)
    {
      d->step = 4;
      t = getreg32(TIMER2);
      for (; ; )
        {
          uint32_t s = getreg32(SDC_DATSTA);

          d->datsta |= s;
          if (s & 6)
            {
              ret = -EIO;
              break;
            }

          if (s & 1)
            {
              break;
            }

          if (getreg32(TIMER2) - t > 3 * TMO)
            {
              ret = -ETIMEDOUT;
              break;
            }
        }

      d->t_done = getreg32(TIMER2) - t;
    }

  putreg32(cfg, MSDC_CFG);                           /* restore mode */

  /* Programming: CMD13 until READY_FOR_DATA in 'tran' (Garmin: 2 s). */

  if (ret == OK)
    {
      d->step = 5;
      t = getreg32(TIMER2);
      for (; ; )
        {
          ret = emmc_cmd(13, RCA << 16, &r);
          if (ret < 0)
            {
              break;
            }

          d->r1 = r;
          if (r & R1_PRGERR)
            {
              ret = -EIO;
              break;
            }

          if ((r & R1_READY) && ((r >> 9) & 0xf) == 4)
            {
              break;
            }

          if (getreg32(TIMER2) - t > 2 * TMO)
            {
              ret = -ETIMEDOUT;
              break;
            }
        }
    }

out:
  d->ret    = ret;
  d->sta    = getreg32(MSDC_STA);
  d->sdcsta = getreg32(SDC_STA);
  d->datsta |= getreg32(SDC_DATSTA) << 16;
  d->sdccfg = getreg32(SDC_CFG);
  d->ps     = getreg32(MSDC + 0x10);
  if (ret < 0 && sent)
    {
      emmc_write_abort();
    }

  return ret;
}
#endif

static int emmc_open(FAR struct inode *inode)
{
  return OK;
}

static int emmc_close(FAR struct inode *inode)
{
  return OK;
}

static ssize_t emmc_read(FAR struct inode *inode, FAR unsigned char *buffer,
                         blkcnt_t start, unsigned int nsectors)
{
  static uint32_t aligned[128];                      /* under g_lock */
  FAR struct emmc_part_s *p = inode->i_private;
  int ret;

  if ((uint64_t)start >= p->count ||
      (uint64_t)nsectors > p->count - (uint64_t)start)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_lock);
  if (ret < 0)
    {
      return ret;
    }

  for (unsigned int i = 0; i < nsectors; i++)
    {
      FAR uint32_t *dst = ((uintptr_t)buffer & 3) ? aligned :
                          (FAR uint32_t *)(buffer + i * 512);

      ret = -EIO;
      for (int tries = 0; tries < 3 && ret < 0; tries++)
        {
          ret = emmc_read_block(p->first + start + i, dst);
        }

      if (ret < 0)
        {
          nxmutex_unlock(&g_lock);
          return i > 0 ? (ssize_t)i : ret;
        }

      if (dst == aligned)
        {
          memcpy(buffer + i * 512, aligned, 512);
        }
    }

  nxmutex_unlock(&g_lock);
  return nsectors;
}

/* Without CONFIG_MT3351_EMMC_WRITE every write is refused without touching
 * the hardware (the FAT driver needs a write method to mount at all).  With
 * it, only /dev/garmin writes, one block at a time, each read back and
 * compared; /dev/mmcblk0 stays read-only.
 */

static ssize_t emmc_write(FAR struct inode *inode,
                          FAR const unsigned char *buffer, blkcnt_t start,
                          unsigned int nsectors)
{
#ifdef CONFIG_MT3351_EMMC_WRITE
  static uint32_t wbuf[128];                         /* under g_lock */
  static uint32_t vbuf[128];
  FAR struct emmc_part_s *p = inode->i_private;
  int ret;

  if (p != &g_garmin && p != &g_tail)
    {
      return -EROFS;
    }

  if ((uint64_t)start >= p->count ||
      (uint64_t)nsectors > p->count - (uint64_t)start)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_lock);
  if (ret < 0)
    {
      return ret;
    }

  for (unsigned int i = 0; i < nsectors; i++)
    {
      uint32_t sector = p->first + start + i;

      memcpy(wbuf, buffer + i * 512, 512);
      ret = emmc_write_block(sector, wbuf);
      if (ret == OK)
        {
          g_emmc_dbg.step = 6;
          ret = -EIO;
          for (int tries = 0; tries < 3 && ret < 0; tries++)
            {
              ret = emmc_read_block(sector, vbuf);
            }

          if (ret == OK && memcmp(wbuf, vbuf, 512) != 0)
            {
              g_emmc_dbg.step = 7;
              ret = -EIO;                            /* read-back mismatch */
            }

          g_emmc_dbg.ret = ret;
          if (ret == OK)
            {
              g_emmc_dbg.step = 0x10;
            }
        }

      /* Write log: 16 x (sector, ret) at 0x11ef0200, index at 0x11ef01fc */

      {
        volatile uint32_t *lg = (volatile uint32_t *)0x11ef0200;
        volatile uint32_t *ix = (volatile uint32_t *)0x11ef01fc;
        uint32_t k = *ix & 15;

        lg[2 * k] = sector;
        lg[2 * k + 1] = (uint32_t)ret;
        *ix = *ix + 1;
      }

      if (ret < 0)
        {
          syslog(LOG_ERR, "emmc: write of sector %lu failed: %d\n",
                 (unsigned long)sector, ret);
          nxmutex_unlock(&g_lock);
          return i > 0 ? (ssize_t)i : ret;
        }
    }

  nxmutex_unlock(&g_lock);
  return nsectors;
#else
  return -EROFS;
#endif
}

static int emmc_geometry(FAR struct inode *inode, FAR struct geometry *geo)
{
  FAR struct emmc_part_s *p = inode->i_private;

  if (geo == NULL)
    {
      return -EINVAL;
    }

  memset(geo, 0, sizeof(*geo));
  geo->geo_available    = true;
  geo->geo_mediachanged = false;
#ifdef CONFIG_MT3351_EMMC_WRITE
  geo->geo_writeenabled = (p == &g_garmin || p == &g_tail);
#else
  geo->geo_writeenabled = false;
#endif
  geo->geo_nsectors     = p->count;
  geo->geo_sectorsize   = 512;
  strlcpy(geo->geo_model, p->model, sizeof(geo->geo_model));
  return OK;
}

static int emmc_ioctl(FAR struct inode *inode, int cmd, unsigned long arg)
{
  if (cmd == BIOC_FLUSH)
    {
      return OK;                                     /* nothing to flush */
    }

  return -ENOTTY;
}

static const struct block_operations g_emmc_bops =
{
  .open     = emmc_open,
  .close    = emmc_close,
  .read     = emmc_read,
  .write    = emmc_write,                 /* -EROFS unless EMMC_WRITE */
  .geometry = emmc_geometry,
  .ioctl    = emmc_ioctl,
};

#ifdef CONFIG_MT3351_FWUPDATE
/****************************************************************************
 * /dev/fwupdate: self-update of region 0x0e (see board.h)
 ****************************************************************************/

#define FWU_BUF        ((FAR uint8_t *)0x11200000)   /* free RAM, not heap */
#define FWU_BUFSIZE    0x00900000u                   /* .. 0x11afffff */
#define FWU_IMAGE_BASE 0x10032000u                   /* load address */

struct fwu_s
{
  uint32_t len;                      /* bytes buffered */
  bool     checked;                  /* buffer validated */
  bool     busy;                     /* install running */
  bool     touched;                  /* sector 0 of the target invalidated */
  uint32_t plen;                     /* payload (image) bytes */
  uint32_t pcrc;
  char     version[32];
  FAR const char *state;
  uint32_t done;
  uint32_t total;
  uint32_t written;
  uint32_t skipped;
  uint32_t fail_sector;
  int      err;
};

static struct fwu_s g_fwu =
{
  .state = "empty"
};

static uint32_t g_fwu_sbuf[128];
static uint32_t g_fwu_vbuf[128];

static uint32_t fwu_crc32(uint32_t c, FAR const uint8_t *p, size_t n)
{
  c = ~c;
  while (n-- > 0)
    {
      c ^= *p++;
      for (int k = 0; k < 8; k++)
        {
          c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
        }
    }

  return ~c;
}

static uint32_t fwu_u32(FAR const uint8_t *p)
{
  return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t fwu_u16(FAR const uint8_t *p)
{
  return p[0] | p[1] << 8;
}

static int fwu_bad(FAR const char *why)
{
  g_fwu.state = why;
  g_fwu.checked = false;
  return -EINVAL;
}

/* Everything is checked before a single sector is written. */

static int fwu_check(void)
{
  FAR const uint8_t *b = FWU_BUF;
  FAR const uint8_t *p = FWU_BUF + sizeof(struct nvu_header_s);
  struct nvu_header_s h;
  uint32_t plen;
  uint32_t p4;
  uint32_t p8;
  uint32_t l;

  g_fwu.checked = false;
  if (g_fwu.len < sizeof(h))
    {
      return fwu_bad("bad: too short");
    }

  memcpy(&h, b, sizeof(h));
  if (memcmp(h.magic, NVU_MAGIC, 8) != 0)
    {
      return fwu_bad("bad: not an update file");
    }

  if (h.header_size != sizeof(h) ||
      fwu_crc32(0, b, offsetof(struct nvu_header_s, header_crc)) !=
      h.header_crc)
    {
      return fwu_bad("bad: header damaged");
    }

  if (h.hwid != NVU_HWID)
    {
      return fwu_bad("bad: for another device (HWID)");
    }

  plen = h.payload_size;
  if (plen != g_fwu.len - sizeof(h))
    {
      return fwu_bad("bad: incomplete file");
    }

  if (plen < 0x100 || (plen & 1) != 0 ||
      FWU_TEST_FIRST + (plen + 511) / 512 > REGION_END)
    {
      return fwu_bad("bad: image size");
    }

  if (fwu_crc32(0, p, plen) != h.payload_crc)
    {
      return fwu_bad("bad: image CRC");
    }

  /* The loader's boot check (same as tools/flash_region.py preflight). */

  p4 = fwu_u32(p + 4) - FWU_IMAGE_BASE;
  l  = fwu_u32(p + 0x10);
  p8 = fwu_u32(p + 8) - FWU_IMAGE_BASE;
  if (p4 >= plen - 1 || fwu_u16(p + p4) != 0xa55a ||
      l == 0 || l > plen - 4 || fwu_u32(p + l) != 0x444e454c ||
      p8 >= l || fwu_u16(p + p8) != 0x064d)
    {
      return fwu_bad("bad: not a bootable nuvi 52 image");
    }

  memcpy(g_fwu.version, h.version, sizeof(g_fwu.version));
  g_fwu.version[sizeof(g_fwu.version) - 1] = '\0';
  for (FAR char *c = g_fwu.version; *c != '\0'; c++)
    {
      if (*c < 0x20 || *c > 0x7e)
        {
          *c = '?';
        }
    }

  g_fwu.plen = plen;
  g_fwu.pcrc = h.payload_crc;
  g_fwu.checked = true;
  g_fwu.state = "ready";
  return OK;
}

/* Sector i of the new image, padded with 0xff (= erased). */

static void fwu_sector(uint32_t i, FAR uint32_t *dst)
{
  FAR const uint8_t *p = FWU_BUF + sizeof(struct nvu_header_s);
  uint32_t off = i * 512;
  uint32_t n = g_fwu.plen - off < 512 ? g_fwu.plen - off : 512;

  memset(dst, 0xff, 512);
  memcpy(dst, p + off, n);
}

static int fwu_read(uint32_t sector, FAR uint32_t *buf)
{
  int ret = -EIO;

  for (int tries = 0; tries < 3 && ret < 0; tries++)
    {
      ret = emmc_read_block(sector, buf);
    }

  return ret;
}

/* Write one sector and read it back; two attempts. */

static int fwu_write_verify(uint32_t sector, FAR const uint32_t *buf)
{
  int ret = -EIO;

  for (int tries = 0; tries < 2; tries++)
    {
      ret = emmc_write_block(sector, buf);
      if (ret == OK)
        {
          ret = fwu_read(sector, g_fwu_vbuf);
        }

      if (ret == OK && memcmp(buf, g_fwu_vbuf, 512) != 0)
        {
          ret = -EIO;
        }

      if (ret == OK)
        {
          break;
        }
    }

  return ret;
}

static int fwu_fail(uint32_t sector, int err, FAR const char *state)
{
  g_fwu.fail_sector = sector;
  g_fwu.err = err;
  g_fwu.state = state;
  return err;
}

/* FWU_REAL: invalidate sector 0 of region 0x0e (the loader then refuses to
 * boot it and stays in its USB recovery mode), write sectors 1..n-1, write
 * sector 0 last, read everything back.  Sectors that already hold the
 * right data are not rewritten.  FWU_TEST: the same at FWU_TEST_FIRST,
 * only if that area is erased or already holds this image.
 */

static int fwu_install(int mode)
{
  uint32_t first = mode == FWU_TEST ? FWU_TEST_FIRST : REGION_FIRST;
  uint32_t n;
  int ret;

  if (!g_fwu.checked)
    {
      return -EINVAL;
    }

  n = (g_fwu.plen + 511) / 512;
  if (first + n > REGION_END || first < REGION_FIRST)
    {
      return -EFBIG;
    }

  ret = nxmutex_lock(&g_lock);
  if (ret < 0)
    {
      return ret;
    }

  g_fwu.done = 0;
  g_fwu.total = 2 * n;
  g_fwu.written = 0;
  g_fwu.skipped = 0;
  g_fwu.fail_sector = 0;
  g_fwu.err = 0;
  g_fwu.touched = false;
  g_fwu_window = true;

  if (mode == FWU_TEST)
    {
      g_fwu.state = "checking test area";
      for (uint32_t i = 0; i < n; i++)
        {
          bool erased = true;

          ret = fwu_read(first + i, g_fwu_vbuf);
          if (ret < 0)
            {
              fwu_fail(first + i, ret, "FAILED: read");
              goto out;
            }

          for (int k = 0; k < 128; k++)
            {
              erased &= g_fwu_vbuf[k] == 0xffffffffu;
            }

          fwu_sector(i, g_fwu_sbuf);
          if (!erased && memcmp(g_fwu_sbuf, g_fwu_vbuf, 512) != 0)
            {
              ret = fwu_fail(first + i, -EEXIST,
                             "FAILED: test area not empty");
              goto out;
            }
        }
    }

  /* 1. Invalidate sector 0 (unless it already is). */

  g_fwu.state = "writing";
  ret = fwu_read(first, g_fwu_vbuf);
  if (ret < 0)
    {
      fwu_fail(first, ret, "FAILED: read");
      goto out;
    }

  fwu_sector(0, g_fwu_sbuf);
  if (memcmp(g_fwu_sbuf, g_fwu_vbuf, 512) != 0)
    {
      memset(g_fwu_sbuf, 0xff, 512);
      g_fwu.touched = true;
      ret = fwu_write_verify(first, g_fwu_sbuf);
      if (ret < 0)
        {
          fwu_fail(first, ret, "FAILED: write");
          goto out;
        }
    }

  /* 2. Sectors 1..n-1. */

  for (uint32_t i = 1; i < n; i++)
    {
      fwu_sector(i, g_fwu_sbuf);
      ret = fwu_read(first + i, g_fwu_vbuf);
      if (ret == OK && memcmp(g_fwu_sbuf, g_fwu_vbuf, 512) == 0)
        {
          g_fwu.skipped++;
        }
      else
        {
          g_fwu.touched = true;
          ret = fwu_write_verify(first + i, g_fwu_sbuf);
          if (ret < 0)
            {
              fwu_fail(first + i, ret, "FAILED: write");
              goto out;
            }

          g_fwu.written++;
        }

      g_fwu.done++;
    }

  /* 3. Sector 0 last. */

  fwu_sector(0, g_fwu_sbuf);
  ret = fwu_read(first, g_fwu_vbuf);
  if (ret == OK && memcmp(g_fwu_sbuf, g_fwu_vbuf, 512) == 0)
    {
      g_fwu.skipped++;
    }
  else
    {
      ret = fwu_write_verify(first, g_fwu_sbuf);
      if (ret < 0)
        {
          fwu_fail(first, ret, "FAILED: write of sector 0");
          goto out;
        }

      g_fwu.written++;
    }

  g_fwu.done++;

  /* 4. Read the whole image back. */

  g_fwu.state = "verifying";
  for (uint32_t i = 0; i < n; i++)
    {
      fwu_sector(i, g_fwu_sbuf);
      ret = fwu_read(first + i, g_fwu_vbuf);
      if (ret == OK && memcmp(g_fwu_sbuf, g_fwu_vbuf, 512) != 0)
        {
          ret = -EIO;
        }

      if (ret < 0)
        {
          fwu_fail(first + i, ret, "FAILED: verify");
          goto out;
        }

      g_fwu.done++;
    }

  g_fwu.touched = false;
  g_fwu.state = "done";

out:
  g_fwu_window = false;
  nxmutex_unlock(&g_lock);
  syslog(ret < 0 ? LOG_ERR : LOG_INFO,
         "fwupdate: %s %s: %s, %lu written, %lu unchanged (%d)\n",
         mode == FWU_TEST ? "test" : "install", g_fwu.version, g_fwu.state,
         (unsigned long)g_fwu.written, (unsigned long)g_fwu.skipped, ret);
  return ret;
}

static ssize_t fwu_dev_read(FAR struct file *filep, FAR char *buf,
                            size_t len)
{
  char line[200];
  int n;

  if (filep->f_pos != 0)
    {
      return 0;
    }

  n = snprintf(line, sizeof(line),
               "state=%s len=%lu version=%s done=%lu total=%lu written=%lu "
               "unchanged=%lu err=%d sector=%lu bootable=%d\n",
               g_fwu.state, (unsigned long)g_fwu.len,
               g_fwu.checked ? g_fwu.version : "-",
               (unsigned long)g_fwu.done, (unsigned long)g_fwu.total,
               (unsigned long)g_fwu.written, (unsigned long)g_fwu.skipped,
               g_fwu.err, (unsigned long)g_fwu.fail_sector,
               !g_fwu.touched);
  if ((size_t)n > len)
    {
      n = len;
    }

  memcpy(buf, line, n);
  filep->f_pos = n;
  return n;
}

static ssize_t fwu_dev_write(FAR struct file *filep, FAR const char *buf,
                             size_t len)
{
  if (g_fwu.busy)
    {
      return -EBUSY;
    }

  if (len > FWU_BUFSIZE - g_fwu.len)
    {
      g_fwu.state = "bad: file too big";
      return -EFBIG;
    }

  memcpy(FWU_BUF + g_fwu.len, buf, len);
  g_fwu.len += len;
  g_fwu.checked = false;
  g_fwu.state = "loading";
  return len;
}

static int fwu_dev_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  int ret;

  if (g_fwu.busy)
    {
      return -EBUSY;
    }

  switch (cmd)
    {
      case FWUIOC_RESET:
        g_fwu.len = 0;
        g_fwu.checked = false;
        g_fwu.state = "empty";
        return OK;

      case FWUIOC_CHECK:
        return fwu_check();

      case FWUIOC_INSTALL:
        if (arg != FWU_REAL && arg != FWU_TEST)
          {
            return -EINVAL;
          }

        g_fwu.busy = true;
        ret = fwu_install((int)arg);
        g_fwu.busy = false;
        return ret;

      default:
        return -ENOTTY;
    }
}

static const struct file_operations g_fwu_fops =
{
  .read  = fwu_dev_read,
  .write = fwu_dev_write,
  .ioctl = fwu_dev_ioctl,
};
#endif /* CONFIG_MT3351_FWUPDATE */

int mt3351_emmc_initialize(void)
{
  int ret;

  /* 0444: read-only nodes */

  ret = register_blockdriver("/dev/mmcblk0", &g_emmc_bops, 0444, &g_whole);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_MT3351_FWUPDATE
  ret = register_driver("/dev/fwupdate", &g_fwu_fops, 0666, NULL);
  if (ret < 0)
    {
      return ret;
    }
#endif

#ifdef CONFIG_MT3351_EMMC_WRITE
  ret = register_blockdriver("/dev/emmctail", &g_emmc_bops, 0666, &g_tail);
  if (ret < 0)
    {
      return ret;
    }

  return register_blockdriver("/dev/garmin", &g_emmc_bops, 0666, &g_garmin);
#else
  return register_blockdriver("/dev/garmin", &g_emmc_bops, 0444, &g_garmin);
#endif
}
