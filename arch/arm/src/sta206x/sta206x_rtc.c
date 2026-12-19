/****************************************************************************
 * arch/arm/src/sta206x/sta206x_rtc.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RTC 0x101e8000: ST derivative of the ARM PL031 (PeriphID 0x00180031,
 * Linux rtc-pl031 "stv1"): DR +0x00 = seconds counter, LR +0x08 = load,
 * CR +0x0c bit 26 = CWEN (clockwatch enable; the loader leaves it off with
 * CR = 0x7fff).  Live 2026-12-18: after CWEN the counter advances 1/s.
 * Whether it keeps running while the unit is off is not measured yet.
 * We keep UTC; reads fail (-EIO) until the clock was set (>= 2020).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <time.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>

#include "arm_internal.h"

#define RTC_DR     0x101e8000u
#define RTC_LR     0x101e8008u
#define RTC_CR     0x101e800cu
#define CR_CWEN    (1u << 26)
#define VALID_MIN  1577836800u                       /* 2020-01-01 */

volatile bool g_rtc_enabled = false;

int up_rtc_initialize(void)
{
  if (!(getreg32(RTC_CR) & CR_CWEN))
    {
      modifyreg32(RTC_CR, 0, CR_CWEN);
    }

  g_rtc_enabled = true;          /* clock_settime() only writes when set */
  return OK;
}

int up_rtc_getdatetime(FAR struct tm *tp)
{
  time_t s;

  s = getreg32(RTC_DR);
  if ((uint32_t)s < VALID_MIN)
    {
      return -EIO;                                  /* never set */
    }

  gmtime_r(&s, tp);
  return OK;
}

int up_rtc_settime(FAR const struct timespec *tp)
{
  if ((uint32_t)tp->tv_sec < VALID_MIN)
    {
      return -EINVAL;
    }

  putreg32((uint32_t)tp->tv_sec, RTC_LR);
  return OK;
}
