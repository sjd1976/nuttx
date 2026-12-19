/****************************************************************************
 * arch/arm/src/mt3351/mt3351_rtc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Real-time clock of the MT3351 (0x8002c000), layout from GarminOS
 * (static RE 2026-11-22, read path LIVE-confirmed with powertest.c):
 *   +0x04..+0x10  key bytes a3 57 67 d2, +0x14 low byte 0x5a = valid/commit
 *   +0x18  control: bit6 busy (wait for 0 before reading or writing)
 *   +0x1c year - 2000 (7 bits), +0x20 month, +0x24 day, +0x28 weekday,
 *   +0x2c hour, +0x30 minute, +0x34 second (binary, not BCD)
 * The clock keeps running from the main battery while the unit is off.
 * We keep it in UTC.  Setting: wait busy, write the fields, then 0x5a to
 * +0x14 (GarminOS's setter).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>

#include "arm_internal.h"
#include "chip.h"

#define RTC_BASE   0x8002c000u
#define RTC(o)     (RTC_BASE + (o))
#define TIMER2     0x8002a068u

volatile bool g_rtc_enabled = false;

static bool rtc_wait(void)
{
  uint32_t t = getreg32(TIMER2);

  while (getreg32(RTC(0x18)) & 0x40)
    {
      if (getreg32(TIMER2) - t > 91406)          /* 100 ms */
        {
          return false;
        }
    }

  return true;
}

static bool rtc_valid(void)
{
  return (getreg32(RTC(0x04)) & 0xff) == 0xa3 &&
         (getreg32(RTC(0x08)) & 0xff) == 0x57 &&
         (getreg32(RTC(0x0c)) & 0xff) == 0x67 &&
         (getreg32(RTC(0x10)) & 0xff) == 0xd2 &&
         (getreg32(RTC(0x14)) & 0xff) == 0x5a;
}

static void rtc_read(struct tm *tp)
{
  memset(tp, 0, sizeof(*tp));
  tp->tm_year = (int)(getreg32(RTC(0x1c)) & 0x7f) + 100;   /* since 1900 */
  tp->tm_mon  = (int)(getreg32(RTC(0x20)) & 0x0f) - 1;
  tp->tm_mday = (int)(getreg32(RTC(0x24)) & 0x1f);
  tp->tm_hour = (int)(getreg32(RTC(0x2c)) & 0x1f);
  tp->tm_min  = (int)(getreg32(RTC(0x30)) & 0x3f);
  tp->tm_sec  = (int)(getreg32(RTC(0x34)) & 0x3f);
}

int up_rtc_initialize(void)
{
  g_rtc_enabled = rtc_valid();
  return OK;
}

int up_rtc_getdatetime(FAR struct tm *tp)
{
  struct tm a;
  irqstate_t flags;

  if (!g_rtc_enabled)
    {
      return -EIO;
    }

  /* Read twice and retry on a change (rollover during the read). */

  for (int i = 0; i < 3; i++)
    {
      flags = enter_critical_section();
      if (!rtc_wait())
        {
          leave_critical_section(flags);
          return -EBUSY;
        }

      rtc_read(&a);
      rtc_read(tp);
      leave_critical_section(flags);

      if (memcmp(&a, tp, sizeof(a)) == 0)
        {
          break;
        }
    }

  if (tp->tm_mon < 0 || tp->tm_mon > 11 || tp->tm_mday < 1)
    {
      return -EIO;
    }

  return OK;
}

int up_rtc_settime(FAR const struct timespec *tp)
{
  struct tm t;
  irqstate_t flags;
  time_t s = tp->tv_sec;

  gmtime_r(&s, &t);
  if (t.tm_year < 100 || t.tm_year > 199)           /* 2000..2099 only */
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  if (!rtc_wait())
    {
      leave_critical_section(flags);
      return -EBUSY;
    }

  putreg32(t.tm_year - 100, RTC(0x1c));
  putreg32(t.tm_mon + 1, RTC(0x20));
  putreg32(t.tm_mday, RTC(0x24));
  putreg32(t.tm_wday, RTC(0x28));
  putreg32(t.tm_hour, RTC(0x2c));
  putreg32(t.tm_min, RTC(0x30));
  putreg32(t.tm_sec, RTC(0x34));
  modifyreg32(RTC(0x14), 0xff, 0x5a);              /* commit (GarminOS) */
  leave_critical_section(flags);

  g_rtc_enabled = rtc_valid();
  return OK;
}
