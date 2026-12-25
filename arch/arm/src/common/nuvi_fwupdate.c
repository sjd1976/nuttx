/****************************************************************************
 * arch/arm/src/common/nuvi_fwupdate.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * /dev/fwupdate, shared by the nuvi 52 and the nuvi 1390: self-update of
 * region 0x0e.  The update file (struct nvu_header_s + image, see board.h)
 * is buffered in RAM and everything is checked before a single sector is
 * written.  The storage driver supplies the sector access and enforces its
 * own write window (nuvi_fwupdate.h).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <arch/board/board.h>

#include "nuvi_fwupdate.h"

#define FWU_BUF        (g_ops->buf)
#define FWU_BUFSIZE    (g_ops->bufsize)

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

static FAR const struct nuvi_fwu_ops_s *g_ops;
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

static int fwu_bad(FAR const char *why)
{
  g_fwu.state = why;
  g_fwu.checked = false;
  return -EINVAL;
}

static int fwu_check(void)
{
  FAR const uint8_t *b = FWU_BUF;
  FAR const uint8_t *p = FWU_BUF + sizeof(struct nvu_header_s);
  struct nvu_header_s h;
  FAR const char *why;
  uint32_t plen;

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

  if (h.hwid != g_ops->hwid)
    {
      return fwu_bad("bad: for another device (HWID)");
    }

  plen = h.payload_size;
  if (plen != g_fwu.len - sizeof(h))
    {
      return fwu_bad("bad: incomplete file");
    }

  if (plen < 0x100 || (plen & 1) != 0 ||
      g_ops->test_first + (plen + 511) / 512 > g_ops->region_end)
    {
      return fwu_bad("bad: image size");
    }

  if (fwu_crc32(0, p, plen) != h.payload_crc)
    {
      return fwu_bad("bad: image CRC");
    }

  /* What the loader checks before it boots an image. */

  why = g_ops->image_check(p, plen);
  if (why != NULL)
    {
      return fwu_bad(why);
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

#ifdef FWUIOC_LOADRAM
/* The update file was put at FWU_BUF by the host (monitor 'L'): take its length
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
#endif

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
      ret = g_ops->read(sector, buf);
    }

  return ret;
}

static int fwu_write_verify(uint32_t sector, FAR const uint32_t *buf)
{
  int ret = -EIO;

  for (int tries = 0; tries < 2; tries++)
    {
      ret = g_ops->write(sector, buf);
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

/* A write is under way (nuvi_crash.c: do not restart now). */

volatile bool g_nuvi_fwu_busy;

static int fwu_fail(uint32_t sector, int err, FAR const char *state)
{
  g_fwu.fail_sector = sector;
  g_fwu.err = err;
  g_fwu.state = state;
  return err;
}

/* FWU_REAL: invalidate sector 0 of region 0x0e, write sectors 1..n-1,
 * write sector 0 last, read everything back; sectors that already hold the
 * right data are not rewritten.  FWU_TEST: the same at test_first, only
 * if that area is erased or already holds this image.
 */

static int fwu_install(int mode)
{
  uint32_t first = mode == FWU_TEST ? g_ops->test_first : g_ops->region_first;
  uint32_t n;
  int ret;

  if (!g_fwu.checked)
    {
      return -EINVAL;
    }

  n = (g_fwu.plen + 511) / 512;
  if (first < g_ops->region_first || first + n > g_ops->region_end)
    {
      return -EFBIG;
    }

  g_nuvi_fwu_busy = true;
  ret = g_ops->begin();
  if (ret < 0)
    {
      g_nuvi_fwu_busy = false;
      return ret;
    }

  g_fwu.done = 0;
  g_fwu.total = 2 * n;
  g_fwu.written = 0;
  g_fwu.skipped = 0;
  g_fwu.fail_sector = 0;
  g_fwu.err = 0;
  g_fwu.touched = false;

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
      g_ops->sector0_invalid(g_fwu_sbuf);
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
  g_ops->end();
  g_nuvi_fwu_busy = false;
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

#ifdef FWUIOC_LOADRAM
      case FWUIOC_LOADRAM:
        return fwu_loadram();
#endif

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
int nuvi_fwupdate_register(FAR const struct nuvi_fwu_ops_s *ops)
{
  g_ops = ops;
  return register_driver("/dev/fwupdate", &g_fwu_fops, 0666, NULL);
}
