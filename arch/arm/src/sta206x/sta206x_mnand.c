/****************************************************************************
 * arch/arm/src/sta206x/sta206x_mnand.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Internal moviNAND (Samsung KMAKG0000M, MMC, byte addressed, 0x3a6000
 * sectors) on SDI0 = ARM PL180, ST variant (f = 48 MHz / (div + 2)).
 * Polled PIO like Garmin's loader/navigator.  Commands: CMD0/1/2/3/7/9/12/
 * 13/16/17/18 plus CMD6 0x01b70100 (EXT_CSD BUS_WIDTH = 4 bit, a volatile
 * setting, same as Garmin); with CONFIG_STA206X_MNAND_WRITE also CMD24/25.
 *
 *   /dev/mnand0  whole device - ALWAYS read-only (loader, firmware regions)
 *   /dev/garmin  GARMIN FAT32 volume: sectors 0x1d000 .. +0x388e34 (region
 *                0x30; live 2026-12-18: identical to the drive backup);
 *                writable only with CONFIG_STA206X_MNAND_WRITE, and every
 *                write is range-checked against these bounds.
 *   /dev/fwupdate (CONFIG_STA206X_FWUPDATE) self-update of region 0x0e:
 *                those sectors are writable only while an install runs.
 *
 * Layout and command flow: docs/nuvi1390.md.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <syslog.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>

#include "chip.h"

#include <arch/board/board.h>
#include <stddef.h>
#include <stdio.h>

#include "arm_internal.h"
#include "chip.h"

#define SDI        0x101f6000u
#define R(o)       (*(volatile uint32_t *)(SDI + (o)))
#define PWR        R(0x00)
#define CLK        R(0x04)
#define ARG        R(0x08)
#define CMD        R(0x0c)
#define RSP0       R(0x14)
#define DTIMER     R(0x24)
#define DLEN       R(0x28)
#define DCTRL      R(0x2c)
#define STA        R(0x34)
#define ICR        R(0x38)
#define MASK       R(0x3c)
#define FIFO       R(0x80)

#define ST_CCRC    (1u << 0)
#define ST_DCRC    (1u << 1)
#define ST_CTO     (1u << 2)
#define ST_DTO     (1u << 3)
#define ST_RXOR    (1u << 5)
#define ST_CREND   (1u << 6)
#define ST_CSENT   (1u << 7)
#define ST_DEND    (1u << 8)
#define ST_SBERR   (1u << 9)
#define ST_TXUNDR  (1u << 4)
#define ST_DBCKEND (1u << 10)
#define ST_TXFULL  (1u << 16)
#define ST_RXAVL   (1u << 21)
#define ST_DERR    (ST_DCRC | ST_DTO | ST_RXOR | ST_SBERR)

#define C_RESP     (1u << 6)
#define C_LONG     (1u << 7)
#define C_EN       (1u << 10)

#define R_NONE     0
#define R_SHORT    1
#define R_NOCRC    2                             /* R3: CRC invalid by spec */
#define R_LONG     3

#define CLK_INIT   (0x100 | 118)                 /* 400 kHz, 1-bit */
#define CLK_DATA   (0x800 | 0x100 | 2)           /* 12 MHz, 4-bit (bit 11 wide bus) */
#define MAXBLK     8                             /* blocks per CMD18 with IRQs off */

#define NSECT      0x3a6000u                     /* EXT_CSD SEC_COUNT (live) */
#define GARMIN_FIRST 0x1d000u
#define GARMIN_COUNT 0x388e34u                   /* FAT32 BPB total sectors */

#define TICKS_MS   (STA_MTU_HZ / 1000)

#ifdef CONFIG_STA206X_FWUPDATE
/* Region 0x0e (System Software) = sectors 0x2600 .. 0xa600 (16 MB; live
 * 2026-12-18: sector 0x2600 = raw copy of the flashed image).  Below it are
 * the loader/boot regions: never written.  The window is only open while
 * fwu_install() holds g_lock.
 */

#  define REGION_FIRST   0x2600u
#  define REGION_END     0xa600u
#  define FWU_TEST_FIRST 0x8600u                 /* +12 MB: beyond stock 9.4 MB */

static bool g_fwu_window;
#endif

struct mnand_part_s
{
  uint32_t first;
  uint32_t count;
  const char *model;
};

static struct mnand_part_s g_whole =
{
  0, NSECT, "nuvi1390 moviNAND (read-only)"
};

static struct mnand_part_s g_garmin =
{
  GARMIN_FIRST, GARMIN_COUNT, "nuvi1390 GARMIN volume (read-only)"
};

static mutex_t g_lock = NXMUTEX_INITIALIZER;
static bool g_sector_mode;
static bool g_ready;

static uint32_t elapsed(uint32_t t0)
{
  return t0 - getreg32(STA_FREERUN);             /* down counter */
}

static int sdi_cmd(uint32_t idx, uint32_t arg, int rt, uint32_t *rsp)
{
  uint32_t c = idx | C_EN;
  uint32_t done;
  uint32_t s;
  uint32_t t0;

  if (rt != R_NONE)
    {
      c |= C_RESP;
    }

  if (rt == R_LONG)
    {
      c |= C_LONG;
    }

  ICR = 0xc5;
  ARG = arg;
  CMD = c;
  done = rt == R_NONE ? ST_CSENT : (ST_CREND | ST_CTO | ST_CCRC);
  t0 = getreg32(STA_FREERUN);
  while (!((s = STA) & done))
    {
      if (elapsed(t0) > 100 * TICKS_MS)
        {
          CMD = 0;
          return -ETIMEDOUT;
        }
    }

  if (rsp != NULL)
    {
      *rsp = RSP0;
    }

  ICR = 0xc5;
  if (s & ST_CTO)
    {
      return -ETIMEDOUT;
    }

  if ((s & ST_CCRC) && rt != R_NOCRC)
    {
      return -EIO;
    }

  return OK;
}

static int mnand_init(void)
{
  uint32_t ocr = 0;
  uint32_t t0;
  int ret;

  CLK = CLK_INIT;
  PWR = PWR | 3;                                 /* keep Garmin's 0x18 bits */
  MASK = 0;
  up_udelay(1000);

  sdi_cmd(0, 0, R_NONE, NULL);                   /* GO_IDLE */
  t0 = getreg32(STA_FREERUN);
  do
    {
      ret = sdi_cmd(1, 0x40300000u, R_NOCRC, &ocr);  /* Garmin's OCR arg */
      if (elapsed(t0) > 1000 * TICKS_MS)
        {
          return -ETIMEDOUT;
        }
    }
  while (ret < 0 || !(ocr & 0x80000000u));

  g_sector_mode = (ocr & 0x40000000u) != 0;      /* live: 0x80ff8080 = byte */

  if ((ret = sdi_cmd(2, 0, R_LONG, NULL)) < 0 ||
      (ret = sdi_cmd(3, 1u << 16, R_SHORT, NULL)) < 0 ||   /* RCA 1 */
      (ret = sdi_cmd(9, 1u << 16, R_LONG, NULL)) < 0 ||
      (ret = sdi_cmd(7, 1u << 16, R_SHORT, NULL)) < 0 ||
      (ret = sdi_cmd(16, 512, R_SHORT, NULL)) < 0)
    {
      return ret;
    }

  /* 4-bit bus: SWITCH (R1b) then wait until the card is back in tran. */

  if ((ret = sdi_cmd(6, 0x01b70100u, R_SHORT, NULL)) < 0)
    {
      return ret;
    }

  t0 = getreg32(STA_FREERUN);
  for (; ; )
    {
      uint32_t r1 = 0;
      if (sdi_cmd(13, 1u << 16, R_SHORT, &r1) == OK &&
          ((r1 >> 9) & 15) == 4 && (r1 & 0x100))
        {
          break;
        }

      if (elapsed(t0) > 500 * TICKS_MS)
        {
          return -ETIMEDOUT;
        }
    }

  CLK = CLK_DATA;
  return OK;
}

/* n (1..MAXBLK) blocks with CMD17/CMD18.  IRQs off while draining: no
 * hardware flow control is set up, so an interrupt could overrun the FIFO.
 */

static int mnand_read_blocks(uint32_t sector, uint32_t *buf, uint32_t nblk)
{
  irqstate_t flags;
  uint32_t words = nblk * 128;
  uint32_t n = 0;
  uint32_t s;
  uint32_t t0;
  int ret;

  flags = enter_critical_section();
  DCTRL = 0;
  ICR = 0x00c007ffu;
  DTIMER = 0xffffffffu;
  DLEN = nblk * 512;
  DCTRL = 0x93;                                  /* 2^9, card->host, enable */

  ret = sdi_cmd(nblk > 1 ? 18 : 17,
                g_sector_mode ? sector : sector * 512, R_SHORT, NULL);
  if (ret == OK)
    {
      t0 = getreg32(STA_FREERUN);
      for (; ; )
        {
          s = STA;
          while ((s & ST_RXAVL) && n < words)
            {
              buf[n++] = FIFO;
              s = STA;
            }

          if (s & (ST_DERR | ST_DEND))
            {
              break;
            }

          if (elapsed(t0) > 250 * TICKS_MS)
            {
              s |= ST_DTO;
              break;
            }
        }

      while ((STA & ST_RXAVL) && n < words)
        {
          buf[n++] = FIFO;
        }

      if ((s & ST_DERR) || n != words)
        {
          ret = -EIO;
        }
    }

  DCTRL = 0;
  ICR = 0x00c007ffu;
  if (nblk > 1)
    {
      sdi_cmd(12, 0, R_SHORT, NULL);             /* STOP_TRANSMISSION */
    }

  leave_critical_section(flags);
  return ret;
}

static int mnand_open(FAR struct inode *inode)
{
  return OK;
}

static int mnand_close(FAR struct inode *inode)
{
  return OK;
}

static ssize_t mnand_read(FAR struct inode *inode, FAR unsigned char *buffer,
                          blkcnt_t start, unsigned int nsectors)
{
  static uint32_t aligned[128];
  FAR struct mnand_part_s *p = inode->i_private;
  int ret;

  if (!g_ready)
    {
      return -ENODEV;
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

  for (unsigned int i = 0; i < nsectors; )
    {
      bool al = ((uintptr_t)buffer & 3) == 0;
      uint32_t nb = al ? nsectors - i : 1;
      FAR uint32_t *dst = al ? (FAR uint32_t *)(buffer + i * 512) : aligned;

      nb = nb > MAXBLK ? MAXBLK : nb;
      ret = -EIO;
      for (int tries = 0; tries < 3 && ret < 0; tries++)
        {
          ret = mnand_read_blocks(p->first + start + i, dst, nb);
        }

      if (ret < 0)
        {
          nxmutex_unlock(&g_lock);
          return i > 0 ? (ssize_t)i : ret;
        }

      if (!al)
        {
          memcpy(buffer + i * 512, aligned, 512);
        }

      i += nb;
    }

  nxmutex_unlock(&g_lock);
  return nsectors;
}

#ifdef CONFIG_STA206X_MNAND_WRITE
/* Wait until the card has finished programming (R1 state tran, READY). */

static int mnand_wait_ready(void)
{
  uint32_t t0 = getreg32(STA_FREERUN);

  for (; ; )
    {
      uint32_t r1 = 0;

      if (sdi_cmd(13, 1u << 16, R_SHORT, &r1) == OK &&
          ((r1 >> 9) & 15) == 4 && (r1 & 0x100))
        {
          return (r1 & 0xfdf90000u) ? -EIO : OK;   /* R1 error bits */
        }

      if (elapsed(t0) > 1000 * TICKS_MS)
        {
          return -ETIMEDOUT;
        }
    }
}

/* n (1..MAXBLK) blocks with CMD24/CMD25: command first, then the data path
 * (PL180 write order), FIFO fed with IRQs off.
 */

static int mnand_write_blocks(uint32_t sector, const uint32_t *buf,
                              uint32_t nblk)
{
  irqstate_t flags;
  uint32_t words = nblk * 128;
  uint32_t n = 0;
  uint32_t s = 0;
  uint32_t t0;
  int ret;

  /* The only sectors that can ever be written: the GARMIN volume, and
   * region 0x0e while a self-update holds the window open.
   */

  if (!(sector >= GARMIN_FIRST && sector + nblk <= GARMIN_FIRST + GARMIN_COUNT)
#ifdef CONFIG_STA206X_FWUPDATE
      && !(g_fwu_window && sector >= REGION_FIRST &&
           sector + nblk <= REGION_END)
#endif
     )
    {
      return -EPERM;
    }

  flags = enter_critical_section();
  DCTRL = 0;
  ICR = 0x00c007ffu;
  DTIMER = 0xffffffffu;
  DLEN = nblk * 512;

  ret = sdi_cmd(nblk > 1 ? 25 : 24,
                g_sector_mode ? sector : sector * 512, R_SHORT, NULL);
  if (ret == OK)
    {
      DCTRL = 0x91;                              /* 2^9, host->card, enable */
      t0 = getreg32(STA_FREERUN);
      for (; ; )
        {
          s = STA;
          while (!(s & ST_TXFULL) && n < words)
            {
              FIFO = buf[n++];
              s = STA;
            }

          if (s & (ST_DCRC | ST_DTO | ST_TXUNDR | ST_SBERR | ST_DEND))
            {
              break;
            }

          if (elapsed(t0) > 500 * TICKS_MS)
            {
              s |= ST_DTO;
              break;
            }
        }

      if ((s & (ST_DCRC | ST_DTO | ST_TXUNDR | ST_SBERR)) || n != words)
        {
          ret = -EIO;
        }
    }

  DCTRL = 0;
  ICR = 0x00c007ffu;
  if (nblk > 1)
    {
      sdi_cmd(12, 0, R_SHORT, NULL);             /* STOP_TRANSMISSION */
    }

  leave_critical_section(flags);

  if (mnand_wait_ready() < 0 && ret == OK)
    {
      ret = -EIO;
    }

  return ret;
}
#endif

static ssize_t mnand_write(FAR struct inode *inode,
                           FAR const unsigned char *buffer, blkcnt_t start,
                           unsigned int nsectors)
{
#ifdef CONFIG_STA206X_MNAND_WRITE
  static uint32_t aligned[128];
  FAR struct mnand_part_s *p = inode->i_private;
  int ret;

  /* Only the GARMIN FAT volume is ever writable: the raw device (loader,
   * region 0x0e, ...) stays read-only whatever the caller asks.
   */

  if (p != &g_garmin)
    {
      return -EROFS;
    }

  if (!g_ready)
    {
      return -ENODEV;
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

  for (unsigned int i = 0; i < nsectors; )
    {
      bool al = ((uintptr_t)buffer & 3) == 0;
      uint32_t nb = al ? nsectors - i : 1;
      FAR const uint32_t *src;
      uint32_t sector = p->first + start + i;

      nb = nb > MAXBLK ? MAXBLK : nb;
      if (al)
        {
          src = (FAR const uint32_t *)(buffer + i * 512);
        }
      else
        {
          memcpy(aligned, buffer + i * 512, 512);
          src = aligned;
        }

      /* belt and braces: never outside the GARMIN range */

      if (sector < GARMIN_FIRST ||
          sector + nb > GARMIN_FIRST + GARMIN_COUNT)
        {
          nxmutex_unlock(&g_lock);
          return -EROFS;
        }

      ret = -EIO;
      for (int tries = 0; tries < 3 && ret < 0; tries++)
        {
          ret = mnand_write_blocks(sector, src, nb);
        }

      if (ret < 0)
        {
          nxmutex_unlock(&g_lock);
          syslog(LOG_ERR, "mnand: write %lu+%lu failed %d\n",
                 (unsigned long)sector, (unsigned long)nb, ret);
          return i > 0 ? (ssize_t)i : ret;
        }

      i += nb;
    }

  nxmutex_unlock(&g_lock);
  return nsectors;
#else
  return -EROFS;                                 /* never touches hardware */
#endif
}


#ifdef CONFIG_STA206X_FWUPDATE
/****************************************************************************
 * /dev/fwupdate: self-update of region 0x0e (port of the nuvi52's, see
 * board.h).  The update file (struct nvu_header_s + image) is buffered at
 * FWU_BUF - 4 MB of RAM above the heap (CONFIG_RAM_SIZE ends it at
 * 0x03800000) - either by write()s or, with FWUIOC_LOADRAM, by the host
 * having put it there through the m5 monitor before NuttX started.
 * Everything is checked before a single sector is written.
 ****************************************************************************/

#define FWU_BUF        ((FAR uint8_t *)0x03800000)
#if CONFIG_RAM_START + CONFIG_RAM_SIZE > 0x03800000
#  error "the NuttX heap overlaps the /dev/fwupdate buffer at 0x03800000"
#endif
#define FWU_BUFSIZE    0x00400000u
#define FWU_IMAGE_BASE 0x00060000u
#define FWU_HWID       0x03ccu                  /* 972 */
#define FWU_VER        0x0276u                  /* 6.30: what the loader shows */

struct fwu_s
{
  uint32_t len;
  bool     checked;
  bool     busy;
  bool     touched;
  uint32_t plen;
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

/* Pointer at image offset 'o' -> offset of a halfword inside the image,
 * or -1.
 */

static int32_t fwu_ptr(FAR const uint8_t *p, uint32_t plen, uint32_t o)
{
  uint32_t a = fwu_u32(p + o);

  if (a < FWU_IMAGE_BASE || a - FWU_IMAGE_BASE > plen - 2)
    {
      return -1;
    }

  return (int32_t)(a - FWU_IMAGE_BASE);
}

static int fwu_check(void)
{
  FAR const uint8_t *b = FWU_BUF;
  FAR const uint8_t *p = FWU_BUF + sizeof(struct nvu_header_s);
  struct nvu_header_s h;
  uint32_t plen;
  int32_t pa;
  int32_t ph;
  int32_t pv;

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

  /* The loader's boot check, as tools/nuvi1390/flash_1390.py's pre-flight: ARM entry
   * branch, 0xa55a / HWID / version through the pointers at +4/+8/+0xc.
   */

  pa = fwu_ptr(p, plen, 4);
  ph = fwu_ptr(p, plen, 8);
  pv = fwu_ptr(p, plen, 12);
  if (fwu_u32(p) != 0xea000002u || pa < 0 || ph < 0 || pv < 0 ||
      fwu_u16(p + pa) != 0xa55a || fwu_u16(p + ph) != FWU_HWID ||
      fwu_u16(p + pv) != FWU_VER)
    {
      return fwu_bad("bad: not a bootable nuvi 1390 image");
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
  g_fwu.checked = true;
  g_fwu.state = "ready";
  return OK;
}

/* The update file was put at FWU_BUF by the host (m5 'L'): take its length
 * from the header, then fwu_check() verifies everything.
 */

static int fwu_loadram(void)
{
  FAR const struct nvu_header_s *h = (FAR const struct nvu_header_s *)FWU_BUF;

  g_fwu.len = 0;
  g_fwu.checked = false;
  if (memcmp(h->magic, NVU_MAGIC, 8) != 0 || h->header_size != sizeof(*h) ||
      h->payload_size > FWU_BUFSIZE - sizeof(*h))
    {
      g_fwu.state = "bad: no update file in RAM";
      return -ENOENT;
    }

  g_fwu.len = sizeof(*h) + h->payload_size;
  g_fwu.state = "loaded from RAM";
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

/* "Not bootable" sector 0: entry branch kept, but the 0xa55a pointer aims
 * at image offset 0x10, which holds 0xffff - the loader's only check fails
 * cleanly (no wild length) and it stays in its USB update mode.
 */

static void fwu_sector0_invalid(FAR uint32_t *dst)
{
  memset(dst, 0xff, 512);
  dst[0] = 0xea000002u;
  dst[1] = FWU_IMAGE_BASE + 0x10;
  dst[2] = FWU_IMAGE_BASE + 0x10;
  dst[3] = FWU_IMAGE_BASE + 0x10;
}

static int fwu_read(uint32_t sector, FAR uint32_t *buf)
{
  int ret = -EIO;

  for (int tries = 0; tries < 3 && ret < 0; tries++)
    {
      ret = mnand_read_blocks(sector, buf, 1);
    }

  return ret;
}

static int fwu_write_verify(uint32_t sector, FAR const uint32_t *buf)
{
  int ret = -EIO;

  for (int tries = 0; tries < 2; tries++)
    {
      ret = mnand_write_blocks(sector, buf, 1);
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

/* FWU_REAL: invalidate sector 0 of region 0x0e, write sectors 1..n-1,
 * write sector 0 last, read everything back; sectors that already hold the
 * right data are not rewritten.  FWU_TEST: the same at FWU_TEST_FIRST, only
 * if that area is erased or already holds this image.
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
  if (first < REGION_FIRST || first + n > REGION_END)
    {
      return -EFBIG;
    }

  ret = nxmutex_lock(&g_lock);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_STA206X_WDOG
  /* No hang watchdog while region 0x0e is being rewritten: a reboot from
   * a half-written region would only reach the warm m5 fallback.
   */

  sta206x_wdog_hold(true);
#endif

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

  /* 1. Make sector 0 unbootable (unless it already holds the new data). */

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
      fwu_sector0_invalid(g_fwu_sbuf);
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
#ifdef CONFIG_STA206X_WDOG
  sta206x_wdog_hold(false);
#endif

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

      case FWUIOC_LOADRAM:
        return fwu_loadram();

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

/* Read the installed region 0x0e image into FWU_BUF and check it the way
 * the loader does (word 0 = b, end pointer at +4 -> 0xA55A).  Polled
 * transfers; used by board_reset(9) to boot the installed firmware without
 * a hardware reset (the SP805 reset after NuttX ends in the loader's sleep
 * path, 2026-12-18).  Returns the image length or a negated errno.
 */

static int mnand_readboot(FAR uint32_t **image, bool panic)
{
  FAR uint32_t *dst = (FAR uint32_t *)FWU_BUF;
  FAR const uint8_t *b = FWU_BUF;
  uint32_t len;
  uint32_t nsec;
  uint32_t s;
  uint32_t n;
  int ret;

  if (!g_ready)
    {
      return -ENODEV;
    }

  if (panic)
    {
      /* Crash/hang context: no blocking, and the card may be in the middle
       * of a transfer: stop it and wait until it is ready again.
       */

      DCTRL = 0;
      ICR = 0x00c007ffu;
      sdi_cmd(12, 0, R_SHORT, NULL);
      mnand_wait_ready();
    }
  else
    {
      ret = nxmutex_lock(&g_lock);
      if (ret < 0)
        {
          return ret;
        }
    }

  ret = mnand_read_blocks(REGION_FIRST, dst, 1);
  if (ret < 0)
    {
      goto out;
    }

  if (dst[0] != 0xea000002u || dst[1] < 0x00060010u ||
      dst[1] - 0x00060000u + 2 > FWU_BUFSIZE)
    {
      ret = -ENOEXEC;
      goto out;
    }

  len  = dst[1] - 0x00060000u + 2;
  nsec = (len + 511) / 512;
  for (s = 1; s < nsec; s += n)
    {
      n = nsec - s > 64 ? 64 : nsec - s;
      ret = mnand_read_blocks(REGION_FIRST + s, dst + s * 128, n);
      if (ret < 0)
        {
          goto out;
        }
    }

  if (b[len - 2] != 0x5a || b[len - 1] != 0xa5)
    {
      ret = -ENOEXEC;
      goto out;
    }

  *image = dst;
  ret = (int)len;

out:
  if (!panic)
    {
      nxmutex_unlock(&g_lock);
    }

  return ret;
}

int sta206x_mnand_readboot(FAR uint32_t **image)
{
  return mnand_readboot(image, false);
}

/* Same from a crash or the hang watchdog's FIQ: IRQs off, polled, no lock. */

int sta206x_mnand_readboot_panic(FAR uint32_t **image)
{
  return mnand_readboot(image, true);
}

static const struct file_operations g_fwu_fops =
{
  .read  = fwu_dev_read,
  .write = fwu_dev_write,
  .ioctl = fwu_dev_ioctl,
};
#endif /* CONFIG_STA206X_FWUPDATE */

static int mnand_geometry(FAR struct inode *inode, FAR struct geometry *geo)
{
  FAR struct mnand_part_s *p = inode->i_private;

  if (geo == NULL)
    {
      return -EINVAL;
    }

  memset(geo, 0, sizeof(*geo));
  geo->geo_available    = g_ready;
#ifdef CONFIG_STA206X_MNAND_WRITE
  geo->geo_writeenabled = p == &g_garmin;
#else
  geo->geo_writeenabled = false;
#endif
  geo->geo_nsectors     = p->count;
  geo->geo_sectorsize   = 512;
  strlcpy(geo->geo_model, p->model, sizeof(geo->geo_model));
  return OK;
}

static int mnand_ioctl(FAR struct inode *inode, int cmd, unsigned long arg)
{
  return cmd == BIOC_FLUSH ? OK : -ENOTTY;
}

static const struct block_operations g_mnand_bops =
{
  .open     = mnand_open,
  .close    = mnand_close,
  .read     = mnand_read,
  .write    = mnand_write,
  .geometry = mnand_geometry,
  .ioctl    = mnand_ioctl,
};

int sta206x_mnand_initialize(void)
{
  int ret;

  nxmutex_lock(&g_lock);
  ret = mnand_init();
  g_ready = ret == OK;
  nxmutex_unlock(&g_lock);
  if (ret < 0)
    {
      syslog(LOG_ERR, "mnand: init failed %d\n", ret);
      return ret;
    }

  syslog(LOG_INFO, "mnand: ready (%s addressing)\n",
         g_sector_mode ? "sector" : "byte");
  register_blockdriver("/dev/mnand0", &g_mnand_bops, 0444, &g_whole);
#ifdef CONFIG_STA206X_FWUPDATE
  register_driver("/dev/fwupdate", &g_fwu_fops, 0666, NULL);
#endif
#ifdef CONFIG_STA206X_MNAND_WRITE
  g_garmin.model = "nuvi1390 GARMIN volume";
  return register_blockdriver("/dev/garmin", &g_mnand_bops, 0666, &g_garmin);
#else
  return register_blockdriver("/dev/garmin", &g_mnand_bops, 0444, &g_garmin);
#endif
}
