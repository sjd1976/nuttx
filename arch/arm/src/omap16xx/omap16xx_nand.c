/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_nand.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Strictly whitelisted raw-NAND driver for the dual-boot Garmin nuvi 200 and
 * nuvi 350 (physical blocks 200 / 350):
 *   - /dev/mtdcfg   : 1 MiB LittleFS config partition (0x27..0x2e /
 *                     0x2b..0x32)
 *   - /dev/fwupdate : In-OS Slot A updater, 1.875 MiB (0x18..0x26 /
 *                     0x1c..0x2a)
 *
 * Hard safety gates:
 *   - Refuses to register unless the LCD timing is that of the unit (319 /
 *     239), NAND ID is valid 2048+64 large-page SLC, the first block of
 *     region 0x0e (0x17 / 0x1b) starts with 0xea000002 (our start menu), and
 *     Slot B (0x2f / 0x33) starts with "NV20GARM" / "NV35GARM".
 *   - Low-level erase/program refuse any block outside [0x18, 0x2e] /
 *     [0x1c, 0x32].
 *   - Every erase checks factory bad-block markers (page 0/1 OOB byte 0).
 *   - Every page program checks WP#/fail status and verifies by read-back
 *     (exact compare, before any correction).
 *   - Boot block / X-Loader / NVRAM, start menu, Slot B and everything after
 *     region 0x0e (0x4e+ / 0x69+) are never writable.
 *
 * Every written page carries ECC in its spare bytes (omap16xx_nandecc.h).
 * /dev/mtdcfg corrects on read; older pages without ECC read as before.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/mutex.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "omap16xx_nandecc.h"

#ifdef CONFIG_OMAP16XX_FWUPDATE
#  if (CONFIG_RAM_START + CONFIG_RAM_SIZE) > OMAP_FWU_BUF
#    error "NuttX heap overlaps OMAP_FWU_BUF at 0x11c00000"
#  endif
#endif

/* EMIFS CS3 raw 8-bit NAND mapping (verified against bootblock) */

#define NAND_DIE0          0x0c000000u
#define NAND_DATA          (NAND_DIE0 + 0u)
#define NAND_CLE           (NAND_DIE0 + 2u)
#define NAND_ALE           (NAND_DIE0 + 4u)

#define NAND_PAGE_SZ       2048u
#define NAND_OOB_SZ        64u
#define NAND_PPB           64u
#define NAND_BLK_SZ        (NAND_PAGE_SZ * NAND_PPB)

/* Hard physical block whitelists inside region 0x0e.  Offsets in the region
 * are the same on both units: +0 start menu, +1 slot A, +0x10 /mnt/cfg,
 * +0x18 slot B.
 */

#ifdef CONFIG_ARCH_BOARD_NUVI200
#  define NAND_UNIT        "nuvi 200"
#  define NAND_MON_BLK     0x17u               /* region 0x17..0x4d */
#  define NAND_LCD_PPL     319u
#  define SLOT_MAGIC_NUTX  "NV20NUTX"
#  define SLOT_MAGIC_GARM  "NV20GARM"
#else
#  define NAND_UNIT        "nuvi 350"
#  define NAND_MON_BLK     0x1bu               /* region 0x1b..0x68 */
#  define NAND_LCD_PPL     239u
#  define SLOT_MAGIC_NUTX  "NV35NUTX"
#  define SLOT_MAGIC_GARM  "NV35GARM"
#endif

#define NAND_SLOTA_FIRST   (NAND_MON_BLK + 0x01u)
#define NAND_SLOTA_COUNT   15u                 /* 1.875 MiB */
#define NAND_CFG_FIRST     (NAND_MON_BLK + 0x10u)
#define NAND_CFG_COUNT     8u                  /* 1.000 MiB */
#define NAND_SLOTB_BLK     (NAND_MON_BLK + 0x18u)
#define NAND_WRITE_LO      NAND_SLOTA_FIRST
#define NAND_WRITE_HI      (NAND_CFG_FIRST + NAND_CFG_COUNT)

#define SLOT_HDR_SIZE      64u
#define NUTTX_LOAD_ADDR    0x10100000u
#define NUTTX_MAX_RAW      0x00800000u

struct nand_slot_hdr_s
{
  char     magic[8];
  uint32_t version;
  uint32_t flags;
  uint32_t load_addr;
  uint32_t raw_len;
  uint32_t raw_crc32;
  uint32_t comp_len;
  uint32_t comp_crc32;
  char     label[28];
};

static mutex_t g_nand_lock = NXMUTEX_INITIALIZER;
static uint8_t g_verify_buf[NAND_PAGE_SZ + NAND_OOB_SZ] aligned_data(4);
static uint8_t g_prog_buf[NAND_PAGE_SZ + NAND_OOB_SZ] aligned_data(4);
static uint32_t g_ecc_events;
static uint8_t g_nand_id[5];
static bool g_nand_ready;

/* =========================================================================
 * Low-level EMIFS NAND helpers (caller holds g_nand_lock)
 * ========================================================================= */

static inline uint8_t nand_r8(uint32_t addr)
{
  return *(volatile uint8_t *)(uintptr_t)addr;
}

static inline void nand_w8(uint32_t addr, uint8_t v)
{
  *(volatile uint8_t *)(uintptr_t)addr = v;
}

static void nand_delay(int n)
{
  volatile int i;

  for (i = 0; i < n; i++)
    {
    }
}

static int nand_wait_status(uint8_t *st_out)
{
  int i;

  nand_w8(NAND_CLE, 0x70);
  nand_delay(8);
  for (i = 0; i < 4000000; i++)
    {
      uint8_t st = nand_r8(NAND_DATA);

      if ((st & 0x40) != 0)
        {
          if (st_out != NULL)
            {
              *st_out = st;
            }

          return OK;
        }
    }

  return -ETIMEDOUT;
}

static int nand_reset(void)
{
  nand_w8(NAND_CLE, 0xff);
  nand_delay(16);
  return nand_wait_status(NULL);
}

static int nand_read_id(uint8_t id[5])
{
  int i;

  memset(id, 0, 5);
  if (nand_reset() != OK)
    {
      return -EIO;
    }

  nand_w8(NAND_CLE, 0x90);
  nand_w8(NAND_ALE, 0x00);
  nand_delay(16);
  for (i = 0; i < 5; i++)
    {
      id[i] = nand_r8(NAND_DATA);
    }

  return OK;
}

static int nand_read_col(uint32_t phys_blk, uint32_t page, uint32_t col,
                         FAR uint8_t *buf, uint32_t len)
{
  uint32_t row = phys_blk * NAND_PPB + page;
  uint32_t i;

  nand_w8(NAND_CLE, 0x00);
  nand_w8(NAND_ALE, (uint8_t)(col & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((col >> 8) & 0xff));
  nand_w8(NAND_ALE, (uint8_t)(row & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 8) & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 16) & 0xff));
  nand_w8(NAND_CLE, 0x30);
  nand_delay(16);

  if (nand_wait_status(NULL) != OK)
    {
      return -ETIMEDOUT;
    }

  nand_w8(NAND_CLE, 0x00);
  nand_delay(8);
  for (i = 0; i < len; i++)
    {
      buf[i] = nand_r8(NAND_DATA);
    }

  return OK;
}

static uint32_t nand_crc32_ieee(uint32_t crc, FAR const uint8_t *p,
                                uint32_t len)
{
  crc = ~crc;
  while (len-- > 0)
    {
      int k;

      crc ^= *p++;
      for (k = 0; k < 8; k++)
        {
          crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
    }

  return ~crc;
}

static bool nand_is_bad_block(uint32_t phys_blk)
{
  uint32_t row0 = phys_blk * NAND_PPB;
  uint32_t row1 = row0 + 1u;
  uint8_t o0[3];
  uint8_t o1[3];

  memset(o0, 0, sizeof(o0));
  memset(o1, 0, sizeof(o1));
  if (nand_read_col(phys_blk, 0, NAND_PAGE_SZ, o0, 3) != OK ||
      nand_read_col(phys_blk, 1, NAND_PAGE_SZ, o1, 3) != OK)
    {
      syslog(LOG_ERR, "nand: oob read fail blk 0x%02lx\n",
             (unsigned long)phys_blk);
      return true;
    }

  /* Clean erased / NuttX-written block */

  if (o0[0] == 0xff && o1[0] == 0xff)
    {
      return false;
    }

  /* Garmin Pre-Boot writes 24-bit LE physical row number in OOB[0..2] */

  if (o0[0] == (uint8_t)(row0 & 0xff) &&
      o0[1] == (uint8_t)((row0 >> 8) & 0xff) &&
      o0[2] == (uint8_t)((row0 >> 16) & 0xff) &&
      o1[0] == (uint8_t)(row1 & 0xff) &&
      o1[1] == (uint8_t)((row1 >> 8) & 0xff) &&
      o1[2] == (uint8_t)((row1 >> 16) & 0xff))
    {
      return false;
    }

  /* The same, but only the first page is in use (blank pages are not written) */

  if (o0[0] == (uint8_t)(row0 & 0xff) &&
      o0[1] == (uint8_t)((row0 >> 8) & 0xff) &&
      o0[2] == (uint8_t)((row0 >> 16) & 0xff) &&
      o1[0] == 0xff && o1[1] == 0xff && o1[2] == 0xff)
    {
      return false;
    }

  syslog(LOG_ERR,
         "nand: bad blk 0x%02lx oob=%02x%02x%02x/%02x%02x%02x\n",
         (unsigned long)phys_blk, o0[0], o0[1], o0[2], o1[0], o1[1], o1[2]);
  return true;
}

static int nand_erase_block(uint32_t phys_blk)
{
  uint32_t row = phys_blk * NAND_PPB;
  uint8_t st = 0;
  int ret;

  if (phys_blk < NAND_WRITE_LO || phys_blk >= NAND_WRITE_HI)
    {
      return -EACCES;
    }

  if (nand_is_bad_block(phys_blk))
    {
      return -EIO;
    }

  nand_w8(NAND_CLE, 0x60);
  nand_w8(NAND_ALE, (uint8_t)(row & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 8) & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 16) & 0xff));
  nand_w8(NAND_CLE, 0xd0);
  nand_delay(16);

  ret = nand_wait_status(&st);
  if (ret != OK)
    {
      syslog(LOG_ERR, "nand: erase timeout blk 0x%02lx\n",
             (unsigned long)phys_blk);
      return ret;
    }

  if ((st & 0x80) == 0)
    {
      syslog(LOG_ERR, "nand: erase WP blk 0x%02lx st=%02x\n",
             (unsigned long)phys_blk, st);
      return -EROFS;
    }

  if ((st & 0x01) != 0)
    {
      syslog(LOG_ERR, "nand: erase fail blk 0x%02lx st=%02x\n",
             (unsigned long)phys_blk, st);
      return -EIO;
    }

  return OK;
}

static int nand_prog_page(uint32_t phys_blk, uint32_t page,
                          FAR const uint8_t *buf)
{
  uint32_t row = phys_blk * NAND_PPB + page;
  uint8_t st = 0;
  uint32_t i;
  bool all_ff = true;
  int ret;

  if (phys_blk < NAND_WRITE_LO || phys_blk >= NAND_WRITE_HI ||
      page >= NAND_PPB)
    {
      return -EACCES;
    }

  for (i = 0; i < NAND_PAGE_SZ; i++)
    {
      if (buf[i] != 0xff)
        {
          all_ff = false;
          break;
        }
    }

  if (all_ff)
    {
      /* Confirm erased bytes rather than issuing an unnecessary program */

      ret = nand_read_col(phys_blk, page, 0, g_verify_buf, NAND_PAGE_SZ);
      if (ret != OK)
        {
          return ret;
        }

      return memcmp(g_verify_buf, buf, NAND_PAGE_SZ) == 0 ? OK : -EIO;
    }

  memcpy(g_prog_buf, buf, NAND_PAGE_SZ);
  nandecc_make(g_prog_buf, g_prog_buf + NAND_PAGE_SZ);

  nand_w8(NAND_CLE, 0x80);
  nand_w8(NAND_ALE, 0x00);
  nand_w8(NAND_ALE, 0x00);
  nand_w8(NAND_ALE, (uint8_t)(row & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 8) & 0xff));
  nand_w8(NAND_ALE, (uint8_t)((row >> 16) & 0xff));
  nand_delay(8);

  for (i = 0; i < sizeof(g_prog_buf); i++)
    {
      nand_w8(NAND_DATA, g_prog_buf[i]);
    }

  nand_w8(NAND_CLE, 0x10);
  nand_delay(16);

  ret = nand_wait_status(&st);
  if (ret != OK)
    {
      syslog(LOG_ERR, "nand: prog timeout 0x%02lx:%lu\n",
             (unsigned long)phys_blk, (unsigned long)page);
      return ret;
    }

  if ((st & 0x80) == 0)
    {
      syslog(LOG_ERR, "nand: prog WP 0x%02lx:%lu st=%02x\n",
             (unsigned long)phys_blk, (unsigned long)page, st);
      return -EROFS;
    }

  if ((st & 0x01) != 0)
    {
      syslog(LOG_ERR, "nand: prog fail 0x%02lx:%lu st=%02x\n",
             (unsigned long)phys_blk, (unsigned long)page, st);
      return -EIO;
    }

  ret = nand_read_col(phys_blk, page, 0, g_verify_buf,
                      sizeof(g_verify_buf));
  if (ret != OK)
    {
      syslog(LOG_ERR, "nand: verify read fail 0x%02lx:%lu\n",
             (unsigned long)phys_blk, (unsigned long)page);
      return ret;
    }

  for (i = 0; i < sizeof(g_verify_buf); i++)
    {
      if (g_verify_buf[i] != g_prog_buf[i])
        {
          syslog(LOG_ERR,
                 "nand: verify mismatch 0x%02lx:%lu +%lu got=%02x want=%02x\n",
                 (unsigned long)phys_blk, (unsigned long)page,
                 (unsigned long)i, g_verify_buf[i], g_prog_buf[i]);
          return -EIO;
        }
    }

  return OK;
}

/* Read one page and correct it.  -EILSEQ = more flipped bits than the ECC
 * can correct; buf then holds the data as read.
 */

static int nand_read_page_ecc(uint32_t phys_blk, uint32_t page,
                              FAR uint8_t *buf)
{
  uint32_t fixed;
  int res;
  int ret;

  ret = nand_read_col(phys_blk, page, 0, g_verify_buf,
                      sizeof(g_verify_buf));
  if (ret != OK)
    {
      return ret;
    }

  res = nandecc_correct(g_verify_buf, g_verify_buf + NAND_PAGE_SZ, &fixed);
  memcpy(buf, g_verify_buf, NAND_PAGE_SZ);

  /* A corrected bit stays flipped until the block is rewritten: do not flood
   * the log
   */

  if (res == NANDECC_BAD || (fixed > 0 && g_ecc_events < 16))
    {
      g_ecc_events += res != NANDECC_BAD;
      syslog(res == NANDECC_BAD ? LOG_ERR : LOG_WARNING,
             "nand: ecc 0x%02lx:%lu %lu bit(s) corrected%s\n",
             (unsigned long)phys_blk, (unsigned long)page,
             (unsigned long)fixed,
             res == NANDECC_BAD ? ", rest UNCORRECTABLE" : "");
    }

  return res == NANDECC_BAD ? -EILSEQ : OK;
}

static bool nand_check_dualboot_unlocked(void)
{
  uint8_t id[5];
  uint8_t hdr[8];
  uint32_t w0;

  if ((getreg32(OMAP_LCD_TIMING0) & 0x3ffu) != NAND_LCD_PPL)
    {
      syslog(LOG_ERR, "nand: not a " NAND_UNIT " LCD timing\n");
      return false;
    }

  if (nand_read_id(id) != OK)
    {
      syslog(LOG_ERR, "nand: read ID failed\n");
      return false;
    }

  if ((id[0] == 0x00 && id[1] == 0x00) ||
      (id[0] == 0xff && id[1] == 0xff))
    {
      syslog(LOG_ERR, "nand: invalid ID %02x %02x\n", id[0], id[1]);
      return false;
    }

  /* Verify 2048+64 large-page, 128 KiB erase block geometry */

  if (id[3] != 0x00 && id[3] != 0xff && id[3] != id[1])
    {
      uint32_t ps = 1024u << (id[3] & 3);
      uint32_t bs = 65536u << ((id[3] >> 4) & 3);
      uint32_t ob = (8u << ((id[3] >> 2) & 1)) * (ps / 512u);

      if (ps != NAND_PAGE_SZ || bs != NAND_BLK_SZ || ob != NAND_OOB_SZ)
        {
          syslog(LOG_ERR, "nand: unexpected geom %lu/%lu/%lu\n",
                 (unsigned long)ps, (unsigned long)ob, (unsigned long)bs);
          return false;
        }
    }

  if (nand_read_col(NAND_MON_BLK, 0, 0, hdr, 4) != OK)
    {
      syslog(LOG_ERR, "nand: failed reading the start menu\n");
      return false;
    }

  memcpy(&w0, hdr, 4);
  if (w0 != 0xea000002u)
    {
      syslog(LOG_ERR, "nand: blk 0x%02x bad entry %08lx\n",
             NAND_MON_BLK, (unsigned long)w0);
      return false;
    }

  if (nand_read_col(NAND_SLOTB_BLK, 0, 0, hdr, 8) != OK ||
      memcmp(hdr, SLOT_MAGIC_GARM, 8) != 0)
    {
      syslog(LOG_ERR, "nand: blk 0x%02x missing " SLOT_MAGIC_GARM "\n",
             NAND_SLOTB_BLK);
      return false;
    }

  memcpy(g_nand_id, id, 5);
  return true;
}

/* =========================================================================
 * MTD driver: /dev/mtdcfg (NAND_CFG_*, 1 MiB LittleFS config store)
 *
 * Return values follow what littlefs does with them (lfs_vfs.c hands them
 * through unchanged):
 *   - corrected read: the normal block count.  -EUCLEAN, which ftl.c and
 *     dhara.c take as "corrected", would be a failed read for littlefs.
 *   - uncorrectable read, bad block, failed program: -EILSEQ, the value of
 *     LFS_ERR_CORRUPT.  Only then does littlefs use the other copy of its
 *     metadata, or move the data to another block; -EIO or -EBADMSG would
 *     end the operation.
 * ========================================================================= */

static int mtdcfg_result(int ret)
{
  return ret == -EIO ? -EILSEQ : ret;
}

static int mtdcfg_erase(FAR struct mtd_dev_s *dev, off_t startblock,
                        size_t nblocks)
{
  size_t i;
  int ret = OK;

  UNUSED(dev);
  if (startblock < 0 ||
      (uint32_t)startblock + (uint32_t)nblocks > NAND_CFG_COUNT)
    {
      return -EACCES;
    }

  nxmutex_lock(&g_nand_lock);
  for (i = 0; i < nblocks; i++)
    {
      ret = nand_erase_block(NAND_CFG_FIRST + (uint32_t)startblock +
                             (uint32_t)i);
      if (ret != OK)
        {
          break;
        }
    }

  nxmutex_unlock(&g_nand_lock);
  return ret == OK ? (int)nblocks : mtdcfg_result(ret);
}

static ssize_t mtdcfg_bread(FAR struct mtd_dev_s *dev, off_t startblock,
                            size_t nblocks, FAR uint8_t *buffer)
{
  size_t i;
  int ret = OK;

  UNUSED(dev);
  if (startblock < 0 ||
      (uint32_t)startblock + (uint32_t)nblocks > NAND_CFG_COUNT * NAND_PPB)
    {
      return -EACCES;
    }

  nxmutex_lock(&g_nand_lock);
  for (i = 0; i < nblocks; i++)
    {
      uint32_t pg_abs = (uint32_t)startblock + (uint32_t)i;
      uint32_t blk = NAND_CFG_FIRST + (pg_abs / NAND_PPB);
      uint32_t page = pg_abs % NAND_PPB;

      ret = nand_read_page_ecc(blk, page, buffer + i * NAND_PAGE_SZ);
      if (ret != OK)
        {
          break;
        }
    }

  nxmutex_unlock(&g_nand_lock);
  return ret == OK ? (ssize_t)nblocks : ret;
}

static ssize_t mtdcfg_bwrite(FAR struct mtd_dev_s *dev, off_t startblock,
                             size_t nblocks, FAR const uint8_t *buffer)
{
  size_t i;
  int ret = OK;

  UNUSED(dev);
  if (startblock < 0 ||
      (uint32_t)startblock + (uint32_t)nblocks > NAND_CFG_COUNT * NAND_PPB)
    {
      return -EACCES;
    }

  nxmutex_lock(&g_nand_lock);
  for (i = 0; i < nblocks; i++)
    {
      uint32_t pg_abs = (uint32_t)startblock + (uint32_t)i;
      uint32_t blk = NAND_CFG_FIRST + (pg_abs / NAND_PPB);
      uint32_t page = pg_abs % NAND_PPB;

      ret = nand_prog_page(blk, page, buffer + i * NAND_PAGE_SZ);
      if (ret != OK)
        {
          break;
        }
    }

  nxmutex_unlock(&g_nand_lock);
  return ret == OK ? (ssize_t)nblocks : mtdcfg_result(ret);
}

static int mtdcfg_ioctl(FAR struct mtd_dev_s *dev, int cmd,
                        unsigned long arg)
{
  UNUSED(dev);
  switch (cmd)
    {
      case MTDIOC_GEOMETRY:
        {
          FAR struct mtd_geometry_s *geo = (FAR struct mtd_geometry_s *)arg;

          if (geo == NULL)
            {
              return -EINVAL;
            }

          geo->blocksize    = NAND_PAGE_SZ;
          geo->erasesize    = NAND_BLK_SZ;
          geo->neraseblocks = NAND_CFG_COUNT;
          return OK;
        }

      case BIOC_FLUSH:
        return OK;

      default:
        return -ENOTTY;
    }
}

static struct mtd_dev_s g_cfg_mtd =
{
  .erase  = mtdcfg_erase,
  .bread  = mtdcfg_bread,
  .bwrite = mtdcfg_bwrite,
  .read   = NULL,
  .ioctl  = mtdcfg_ioctl,
  .name   = "mtdcfg",
};

/* =========================================================================
 * /dev/fwupdate: in-OS Slot A updater (NAND_SLOTA_*, 1.875 MiB)
 * ========================================================================= */

#ifdef CONFIG_OMAP16XX_FWUPDATE

static struct
{
  uint32_t staged_len;
  uint32_t raw_len;
  uint32_t comp_len;
  uint32_t comp_crc;
  uint32_t nblks;
  int      err;
  char     state[24];
} g_fwu =
{
  .state = "idle",
};

static uint32_t fwu_read_nand_crc(uint32_t total_len)
{
  uint32_t done = 0;
  uint32_t crc = 0;

  while (done < total_len)
    {
      uint32_t off = SLOT_HDR_SIZE + done;
      uint32_t blk = NAND_SLOTA_FIRST + (off / NAND_BLK_SZ);
      uint32_t inb = off % NAND_BLK_SZ;
      uint32_t page = inb / NAND_PAGE_SZ;
      uint32_t col = inb % NAND_PAGE_SZ;
      uint32_t take = NAND_PAGE_SZ - col;

      if (take > total_len - done)
        {
          take = total_len - done;
        }

      if (nand_read_col(blk, page, col, g_verify_buf, take) != OK)
        {
          return 0;
        }

      crc = nand_crc32_ieee(crc, g_verify_buf, take);
      done += take;
    }

  return crc;
}

static int fwu_validate(bool from_ram)
{
  FAR const uint8_t *buf = (FAR const uint8_t *)(uintptr_t)OMAP_FWU_BUF;
  struct nand_slot_hdr_s h;
  uint32_t total;
  uint32_t crc;
  uint32_t nblks;
  uint32_t i;

  if (from_ram)
    {
      memcpy(&h, buf, sizeof(h));
      if (memcmp(h.magic, SLOT_MAGIC_NUTX, 8) != 0)
        {
          strlcpy(g_fwu.state, "bad_magic", sizeof(g_fwu.state));
          g_fwu.err = -EINVAL;
          return -EINVAL;
        }

      total = SLOT_HDR_SIZE + h.comp_len;
      if (total > OMAP_FWU_BUFSIZE)
        {
          strlcpy(g_fwu.state, "too_large", sizeof(g_fwu.state));
          g_fwu.err = -EFBIG;
          return -EFBIG;
        }

      g_fwu.staged_len = total;
    }
  else
    {
      if (g_fwu.staged_len < SLOT_HDR_SIZE)
        {
          strlcpy(g_fwu.state, "short", sizeof(g_fwu.state));
          g_fwu.err = -EINVAL;
          return -EINVAL;
        }

      memcpy(&h, buf, sizeof(h));
      total = SLOT_HDR_SIZE + h.comp_len;
      if (memcmp(h.magic, SLOT_MAGIC_NUTX, 8) != 0 ||
          total != g_fwu.staged_len)
        {
          strlcpy(g_fwu.state, "bad_hdr", sizeof(g_fwu.state));
          g_fwu.err = -EINVAL;
          return -EINVAL;
        }
    }

  if (h.version != 1u || h.flags != 1u || h.load_addr != NUTTX_LOAD_ADDR ||
      h.raw_len == 0u || h.raw_len > NUTTX_MAX_RAW ||
      h.comp_len == 0u || total > NAND_SLOTA_COUNT * NAND_BLK_SZ)
    {
      strlcpy(g_fwu.state, "bad_fields", sizeof(g_fwu.state));
      g_fwu.err = -EINVAL;
      return -EINVAL;
    }

  crc = nand_crc32_ieee(0, buf + SLOT_HDR_SIZE, h.comp_len);
  if (crc != h.comp_crc32)
    {
      syslog(LOG_ERR, "fwu: crc got=%08lx want=%08lx len=%lu\n",
             (unsigned long)crc, (unsigned long)h.comp_crc32,
             (unsigned long)h.comp_len);
      strlcpy(g_fwu.state, "bad_crc", sizeof(g_fwu.state));
      g_fwu.err = -EILSEQ;
      return -EILSEQ;
    }

  nblks = (total + NAND_BLK_SZ - 1u) / NAND_BLK_SZ;
  if (nblks == 0 || nblks > NAND_SLOTA_COUNT)
    {
      strlcpy(g_fwu.state, "too_big", sizeof(g_fwu.state));
      g_fwu.err = -EFBIG;
      return -EFBIG;
    }

  nxmutex_lock(&g_nand_lock);
  if (!nand_check_dualboot_unlocked())
    {
      nxmutex_unlock(&g_nand_lock);
      strlcpy(g_fwu.state, "bad_layout", sizeof(g_fwu.state));
      g_fwu.err = -ENODEV;
      return -ENODEV;
    }

  for (i = 0; i < nblks; i++)
    {
      if (nand_is_bad_block(NAND_SLOTA_FIRST + i))
        {
          nxmutex_unlock(&g_nand_lock);
          strlcpy(g_fwu.state, "bad_block", sizeof(g_fwu.state));
          g_fwu.err = -EIO;
          return -EIO;
        }
    }

  nxmutex_unlock(&g_nand_lock);

  g_fwu.raw_len  = h.raw_len;
  g_fwu.comp_len = h.comp_len;
  g_fwu.comp_crc = h.comp_crc32;
  g_fwu.nblks    = nblks;
  g_fwu.err      = 0;
  strlcpy(g_fwu.state, "checked", sizeof(g_fwu.state));
  return OK;
}

static int fwu_write_block(uint32_t slot_blk, uint32_t total)
{
  FAR const uint8_t *buf = (FAR const uint8_t *)(uintptr_t)OMAP_FWU_BUF;
  uint32_t phys = NAND_SLOTA_FIRST + slot_blk;
  uint32_t blk_off = slot_blk * NAND_BLK_SZ;
  uint32_t page;
  int ret;

  if (slot_blk >= NAND_SLOTA_COUNT)
    {
      return -EACCES;
    }

  ret = nand_erase_block(phys);
  if (ret != OK)
    {
      return ret;
    }

  for (page = 0; page < NAND_PPB; page++)
    {
      uint32_t off = blk_off + page * NAND_PAGE_SZ;

      if (off >= total)
        {
          break;
        }

      if (off + NAND_PAGE_SZ <= total)
        {
          ret = nand_prog_page(phys, page, buf + off);
        }
      else
        {
          static uint8_t pad[NAND_PAGE_SZ];
          uint32_t rem = total - off;

          memset(pad, 0xff, sizeof(pad));
          memcpy(pad, buf + off, rem);
          ret = nand_prog_page(phys, page, pad);
        }

      if (ret != OK)
        {
          return ret;
        }
    }

  return OK;
}

static int fwu_install(void)
{
  uint32_t total;
  uint32_t crc_rb;
  uint32_t b;
  int ret;

  ret = fwu_validate(false);
  if (ret != OK)
    {
      return ret;
    }

  total = SLOT_HDR_SIZE + g_fwu.comp_len;
  strlcpy(g_fwu.state, "writing", sizeof(g_fwu.state));

  nxmutex_lock(&g_nand_lock);

  /* Write blocks 1..nblks-1 first, header block 0 LAST */

  for (b = 1; b < g_fwu.nblks; b++)
    {
      ret = fwu_write_block(b, total);
      if (ret != OK)
        {
          nxmutex_unlock(&g_nand_lock);
          g_fwu.err = ret;
          strlcpy(g_fwu.state, "write_fail", sizeof(g_fwu.state));
          return ret;
        }
    }

  ret = fwu_write_block(0, total);
  if (ret != OK)
    {
      nxmutex_unlock(&g_nand_lock);
      g_fwu.err = ret;
      strlcpy(g_fwu.state, "hdr_fail", sizeof(g_fwu.state));
      return ret;
    }

  crc_rb = fwu_read_nand_crc(g_fwu.comp_len);
  nxmutex_unlock(&g_nand_lock);

  if (crc_rb != g_fwu.comp_crc)
    {
      g_fwu.err = -EILSEQ;
      strlcpy(g_fwu.state, "verify_fail", sizeof(g_fwu.state));
      return -EILSEQ;
    }

  g_fwu.err = 0;
  strlcpy(g_fwu.state, "done", sizeof(g_fwu.state));
  return OK;
}

static ssize_t fwu_read(FAR struct file *filep, FAR char *buffer,
                        size_t buflen)
{
  char line[128];
  int n;

  UNUSED(filep);
  if (filep->f_pos > 0)
    {
      return 0;
    }

  n = snprintf(line, sizeof(line),
               "state=%s total=%lu raw=%lu comp=%lu crc=%08lx blks=%lu err=%d\n",
               g_fwu.state,
               (unsigned long)g_fwu.staged_len,
               (unsigned long)g_fwu.raw_len,
               (unsigned long)g_fwu.comp_len,
               (unsigned long)g_fwu.comp_crc,
               (unsigned long)g_fwu.nblks,
               g_fwu.err);
  if ((size_t)n > buflen)
    {
      n = (int)buflen;
    }

  memcpy(buffer, line, n);
  filep->f_pos += n;
  return n;
}

static ssize_t fwu_write(FAR struct file *filep, FAR const char *buffer,
                         size_t buflen)
{
  FAR uint8_t *dst = (FAR uint8_t *)(uintptr_t)OMAP_FWU_BUF;

  UNUSED(filep);
  if (g_fwu.staged_len + buflen > OMAP_FWU_BUFSIZE)
    {
      return -EFBIG;
    }

  memcpy(dst + g_fwu.staged_len, buffer, buflen);
  g_fwu.staged_len += (uint32_t)buflen;
  return (ssize_t)buflen;
}

static int fwu_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  UNUSED(filep);
  UNUSED(arg);
  switch (cmd)
    {
      case FWU200IOC_RESET:
        memset(&g_fwu, 0, sizeof(g_fwu));
        strlcpy(g_fwu.state, "idle", sizeof(g_fwu.state));
        return OK;

      case FWU200IOC_LOADRAM:
        return fwu_validate(true);

      case FWU200IOC_CHECK:
        return fwu_validate(false);

      case FWU200IOC_INSTALL:
        return fwu_install();

      default:
        return -ENOTTY;
    }
}

static const struct file_operations g_fwu_fops =
{
  .read  = fwu_read,
  .write = fwu_write,
  .ioctl = fwu_ioctl,
};

#endif /* CONFIG_OMAP16XX_FWUPDATE */

/* =========================================================================
 * Initialization
 * ========================================================================= */

int omap16xx_nand_initialize(void)
{
  int ret;

  nxmutex_lock(&g_nand_lock);
  g_nand_ready = nand_check_dualboot_unlocked();
  nxmutex_unlock(&g_nand_lock);

  if (!g_nand_ready)
    {
      return -ENODEV;
    }

  syslog(LOG_INFO,
         "nand: id=%02x:%02x:%02x:%02x:%02x menu@0x%02x " SLOT_MAGIC_GARM
         "@0x%02x OK\n",
         g_nand_id[0], g_nand_id[1], g_nand_id[2],
         g_nand_id[3], g_nand_id[4], NAND_MON_BLK, NAND_SLOTB_BLK);

  ret = register_mtddriver("/dev/mtdcfg", &g_cfg_mtd, 0666, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "nand: register /dev/mtdcfg failed: %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "nand: /dev/mtdcfg registered (phys 0x%02x..0x%02x)\n",
         NAND_CFG_FIRST, NAND_CFG_FIRST + NAND_CFG_COUNT - 1);

#ifdef CONFIG_OMAP16XX_FWUPDATE
  ret = register_driver("/dev/fwupdate", &g_fwu_fops, 0666, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "nand: register /dev/fwupdate failed: %d\n", ret);
    }
  else
    {
      syslog(LOG_INFO,
             "nand: /dev/fwupdate registered (Slot A 0x%02x..0x%02x)\n",
             NAND_SLOTA_FIRST, NAND_SLOTA_FIRST + NAND_SLOTA_COUNT - 1);
    }
#endif

  return OK;
}
