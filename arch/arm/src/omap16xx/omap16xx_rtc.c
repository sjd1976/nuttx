/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_rtc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OMAP real-time clock (BCD registers, byte wide).
 *
 * Measured on the unit: writing it works, but only until the next reset;
 * then the previous date and time are back and have kept counting.  So the
 * clock is never written.  The difference to the real time is kept in a file
 * on the SD card and applied once the card is mounted.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <fcntl.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/wqueue.h>

#include "arm_internal.h"
#include "chip.h"

#define RTC(o)      (0xfffb4800 + (o))
#define RTC_STATUS  RTC(0x44)                    /* bit 0: updating */
#define YEAR_BASE   90                           /* struct tm years */
#ifdef CONFIG_ARCH_BOARD_NUVI200                         /* may share a card with a 350 */
#  define SAVE_PATH "/mnt/sd/nuvi200.clk"
#  ifdef CONFIG_OMAP16XX_NAND
#    define SAVE_PATH_CFG "/mnt/cfg/nuvi200.clk"
#  endif
#else
#  define SAVE_PATH "/mnt/sd/nuvi350.clk"
#  ifdef CONFIG_OMAP16XX_NAND
#    define SAVE_PATH_CFG "/mnt/cfg/nuvi350.clk"
#  endif
#endif
#define SAVE_MAGIC  0x334b4c43

struct save_s
{
  uint32_t magic;
  int32_t  offset;                               /* real time - clock, s */
  uint32_t raw;                                  /* clock when saved */
  uint32_t check;
};

volatile bool g_rtc_enabled = false;

static int32_t g_offset;                         /* 0 = not known */
static struct work_s g_work;

static int bcd(int reg)
{
  uint8_t v = getreg8(RTC(reg));

  return (v >> 4) * 10 + (v & 15);
}

static uint32_t rtc_raw(void)
{
  struct tm tm =
  {
    0
  };

  irqstate_t flags = enter_critical_section();

  for (int i = 0; i < 10000 && (getreg8(RTC_STATUS) & 1) != 0; i++)
    {
    }

  tm.tm_sec  = bcd(0x00);
  tm.tm_min  = bcd(0x04);
  tm.tm_hour = bcd(0x08);
  tm.tm_mday = bcd(0x0c);
  tm.tm_mon  = bcd(0x10) - 1;
  tm.tm_year = bcd(0x14) + YEAR_BASE;
  leave_critical_section(flags);
  return tm.tm_mon < 0 || tm.tm_mon > 11 ? 0 : (uint32_t)timegm(&tm);
}

static uint32_t save_check(FAR const struct save_s *s)
{
  return ~(s->magic ^ (uint32_t)s->offset ^ s->raw);
}

static void save_work(FAR void *arg)
{
  struct file f;
  struct save_s s;

  s.magic  = SAVE_MAGIC;
  s.offset = g_offset;
  s.raw    = rtc_raw();
  s.check  = save_check(&s);
#ifdef SAVE_PATH_CFG
  if (file_open(&f, SAVE_PATH_CFG, O_WRONLY | O_CREAT | O_TRUNC, 0666) >= 0)
    {
      file_write(&f, &s, sizeof(s));
      file_close(&f);
      return;
    }
#endif
  if (file_open(&f, SAVE_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0666) >= 0)
    {
      file_write(&f, &s, sizeof(s));
      file_close(&f);
    }
}

int up_rtc_initialize(void)
{
  g_rtc_enabled = true;
  return OK;
}

int up_rtc_getdatetime(FAR struct tm *tp)
{
  time_t t = (time_t)rtc_raw() + g_offset;

  if (g_offset == 0)
    {
      return -EIO;                               /* date not known */
    }

  gmtime_r(&t, tp);
  return OK;
}

int up_rtc_settime(FAR const struct timespec *ts)
{
  int32_t old = g_offset;

  g_offset = (int32_t)(ts->tv_sec - (time_t)rtc_raw());
  if (g_offset - old > 1 || old - g_offset > 1)
    {
      work_queue(LPWORK, &g_work, save_work, NULL, MSEC2TICK(500));
    }

  return OK;
}

/* Called once the SD card is mounted */

void omap16xx_rtc_restore(void)
{
  struct file f;
  struct save_s s;
  struct timespec ts;
  uint32_t raw = rtc_raw();
  ssize_t n;
  int ret = -ENOENT;

#ifdef SAVE_PATH_CFG
  ret = file_open(&f, SAVE_PATH_CFG, O_RDONLY);
#endif
  if (ret < 0)
    {
      ret = file_open(&f, SAVE_PATH, O_RDONLY);
    }

  if (ret < 0)
    {
      return;
    }

  n = file_read(&f, &s, sizeof(s));
  file_close(&f);

  /* A clock behind the saved value has lost its time */

  if (n != sizeof(s) || s.magic != SAVE_MAGIC || s.check != save_check(&s) ||
      raw < s.raw)
    {
      return;
    }

  g_offset = s.offset;
  ts.tv_sec = (time_t)raw + g_offset;
  ts.tv_nsec = 0;
  clock_settime(CLOCK_REALTIME, &ts);
}
