/****************************************************************************
 * arch/arm/src/mt3351/mt3351_mmu.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Optional: enable the ARM1136 MMU with a flat (VA == PA) section map so
 * that the D-cache can be used.  GarminOS and the loader run with the MMU
 * off, and on ARMv6 that makes every data access uncached.
 *
 * Map (1 MB sections, ARMv6 descriptor format, XP = 1, all domain 0 =
 * manager, so no permission faults):
 *   0x10000000-0x11bfffff  normal, write-back cached (code, heap, monitor)
 *   0x11c00000-0x11ffffff  normal, NON-cacheable (LCD framebuffers + the
 *                          monitor's fatal stack)
 *   everything else        strongly ordered (MMIO, ITCM, boot ROM, ...)
 * NuttX itself stays a no-MMU build; there is no DMA except the LCD scan-out,
 * which only reads the non-cacheable framebuffer region.
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "chip.h"

#define SECT_SO      0x00000c02u     /* AP=11, TEX=000 C=0 B=0: strongly ordered */
#define SECT_WB      0x00000c0eu     /* AP=11, TEX=000 C=1 B=1: normal write-back */
#define SECT_NC      0x00001c02u     /* AP=11, TEX=001 C=0 B=0: normal non-cacheable */

static uint32_t g_pgtable[4096] __attribute__((aligned(16384)));

void mt3351_mmu_enable(void)
{
  uint32_t ctrl;

  for (uint32_t i = 0; i < 4096; i++)
    {
      uint32_t attr;

      if (i >= 0x100 && i < 0x11c)
        {
          attr = SECT_WB;
        }
      else if (i >= 0x11c && i < 0x120)
        {
          attr = SECT_NC;
        }
      else
        {
          attr = SECT_SO;
        }

      g_pgtable[i] = (i << 20) | attr;
    }

  __asm__ __volatile__
  (
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c7, c10, 4\n"      /* drain write buffer (DSB) */
    "mcr  p15, 0, r0, c7, c6, 0\n"       /* invalidate entire D-cache */
    "mcr  p15, 0, r0, c8, c7, 0\n"       /* invalidate unified TLB */
    "mcr  p15, 0, r0, c2, c0, 2\n"       /* TTBCR = 0: TTBR0 only */
    "mcr  p15, 0, %0, c2, c0, 0\n"       /* TTBR0 = page table */
    "mvn  r0, #0\n"
    "mcr  p15, 0, r0, c3, c0, 0\n"       /* all domains: manager */
    :
    : "r"(g_pgtable)
    : "r0", "memory"
  );

  __asm__ __volatile__("mrc p15, 0, %0, c1, c0, 0" : "=r"(ctrl));
  ctrl |= (1u << 23)                     /* XP: ARMv6 descriptor format */
       |  (1u << 11)                     /* Z: branch prediction */
       |  (1u << 2)                      /* C: D-cache */
       |  (1u << 0);                     /* M: MMU */
  __asm__ __volatile__
  (
    "mcr  p15, 0, %0, c1, c0, 0\n"
    "nop\n"
    "nop\n"
    "nop\n"
    :
    : "r"(ctrl)
    : "memory"
  );
}

/* Write all dirty D-cache lines back to DRAM (e.g. before a watchdog reset
 * so that a post-mortem read sees current data).
 */

void mt3351_dcache_clean_all(void)
{
  __asm__ __volatile__
  (
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c7, c10, 0\n"      /* clean entire D-cache */
    "mcr  p15, 0, r0, c7, c10, 4\n"      /* drain write buffer */
    : : : "r0", "memory"
  );
}
