/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_wdog.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Watchdog and reset.  The load value only reaches the counter by a trigger
 * write while the watchdog runs (measured), hence start first, reload second.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "chip.h"

static uint32_t g_trigger = 0x1971;

static void wdog_write(uint32_t value, uint32_t reg)
{
  putreg32(value, reg);
  while ((getreg32(OMAP_WDT_WPS) & 0x1f) != 0)
    {
    }
}

void omap16xx_wdog_start(uint32_t ms)
{
  wdog_write(0xaaaa, OMAP_WDT_SPR);              /* stop */
  wdog_write(0x5555, OMAP_WDT_SPR);
  wdog_write(0x20, OMAP_WDT_CNTRL);              /* prescaler /1 */
  wdog_write(0u - ms * 32768 / 1000, OMAP_WDT_LDR);
  wdog_write(0xbbbb, OMAP_WDT_SPR);              /* start */
  wdog_write(0x4444, OMAP_WDT_SPR);
  g_trigger = ~g_trigger;
  wdog_write(g_trigger, OMAP_WDT_TGR);
}

/* From the tick interrupt: never waits */

void omap16xx_wdog_feed(void)
{
  if ((getreg32(OMAP_WDT_WPS) & 0x08) == 0)
    {
      g_trigger = ~g_trigger;
      putreg32(g_trigger, OMAP_WDT_TGR);
    }
}

#ifdef CONFIG_OMAP16XX_WARM_LOADER
/* Leave the CPU as the stock software hands it over: MMU and D-cache off */

static void warm_loader(void)
{
  const volatile uint32_t *src = (const volatile uint32_t *)OMAP_WARM_BASE;
  volatile uint32_t *dst = (volatile uint32_t *)OMAP_LOADER_BASE;
  uint32_t len = src[1];

  if (src[0] != OMAP_WARM_MAGIC || len < 16 || len > OMAP_WARM_MAXLEN ||
      (src[2] >> 24) != 0xea)
    {
      return;
    }

  wdog_write(0xaaaa, OMAP_WDT_SPR);              /* stop */
  wdog_write(0x5555, OMAP_WDT_SPR);
  putreg32(0xffffffff, OMAP_IH1_BASE + OMAP_IH_MIR);
  for (uint32_t i = 0; i < (len + 3) / 4; i++)
    {
      dst[i] = src[2 + i];
    }

  __asm__ __volatile__
  (
    "1: mrc p15, 0, r15, c7, c14, 3\n"         /* clean + invalidate D-cache */
    "bne  1b\n"
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c7, c10, 4\n"            /* drain write buffer */
    "mcr  p15, 0, r0, c7, c5, 0\n"             /* invalidate I-cache */
    "mcr  p15, 0, %1, c1, c0, 0\n"             /* RAM is mapped 1:1 */
    "nop\n nop\n nop\n"
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c8, c7, 0\n"             /* invalidate TLBs */
    "mov  r12, #12\n"
    "bx   %0\n"
    :
    : "r"(OMAP_LOADER_BASE), "r"(0x00051078)
    : "r0", "r12", "cc", "memory"
  );
}
#endif

void up_systemreset(void)
{
  up_irq_save();
  putreg32(1, OMAP_LASTTICK + 20);
#ifdef CONFIG_OMAP16XX_WARM_LOADER
  warm_loader();
#endif
  omap16xx_wdog_start(100);
  for (; ; )
    {
    }
}

void omap16xx_reboot_boot(void)
{
  up_irq_save();
  putreg32(0, OMAP_LASTTICK + 20);              /* warm == 0 -> autoboot Slot A */
#ifdef CONFIG_OMAP16XX_WARM_LOADER
  warm_loader();
#endif
  omap16xx_wdog_start(100);
  for (; ; )
    {
    }
}
