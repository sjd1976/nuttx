/****************************************************************************
 * arch/arm/src/mt3351/mt3351_reset.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * System reset through the MediaTek watchdog (LIVE-confirmed 2026-11-22):
 * MODE 0x80003000 (key 0x22 << 8, bit0 enable, bit3 IRQ mode = keep 0),
 * LENGTH +0x04 = (n << 5) | 0x08 with n x 15.6 ms, RESTART +0x08 = 0x1971.
 * A watchdog reset boots back into the usbdebug monitor in ~2 s.
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"

#define WDT_MODE    0x80003000
#define WDT_LENGTH  0x80003004
#define WDT_RESTART 0x80003008

void up_systemreset(void)
{
  up_irq_save();

#ifdef CONFIG_MT3351_CRASHLOG
  mt3351_crash_clean();
#endif

#ifdef CONFIG_MT3351_DCACHE
  mt3351_dcache_clean_all();
#endif

  uint32_t mode = getreg32(WDT_MODE) & 0xf6;     /* keep other bits */

  putreg32(0x2200 | mode, WDT_MODE);             /* disable, reset mode */
  putreg32((1u << 5) | 0x08, WDT_LENGTH);        /* 1 x 15.6 ms */
  putreg32(0x1971, WDT_RESTART);
  putreg32(0x2201 | mode, WDT_MODE);             /* enable */

  for (; ; );
}
