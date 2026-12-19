/****************************************************************************
 * arch/arm/src/sta206x/sta206x_mmu.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARM926 MMU with a flat (VA == PA) 1 MB section map, so the D-cache can be
 * used (ARM926: no D-cache without the MMU).  ARMv5 section descriptors:
 *   0x000-0x03b  RAM, write-back cached (vectors at 0, m4b monitor, NuttX)
 *   0x03c-0x03f  RAM, uncached + bufferable (log ring, LCD framebuffers)
 *   rest         uncached, unbuffered (MMIO, SRAM, ROM)
 * Domain 0 = manager (no permission checks).  NuttX stays a no-MMU build.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>

#include "chip.h"

#define SECT_DEV   0x00000c12u          /* AP=11, bit4, C=0 B=0 */
#define SECT_WB    0x00000c1eu          /* AP=11, bit4, C=1 B=1 */
#define SECT_NCB   0x00000c16u          /* AP=11, bit4, C=0 B=1 */

static uint32_t g_pgtable[4096] __attribute__((aligned(16384)));

void sta206x_mmu_enable(void)
{
  uint32_t ctrl;

  for (uint32_t i = 0; i < 4096; i++)
    {
      uint32_t attr = i < 0x03c ? SECT_WB : i < 0x040 ? SECT_NCB : SECT_DEV;
      g_pgtable[i] = (i << 20) | attr;
    }

  __asm__ __volatile__
  (
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c7, c10, 4\n"      /* drain write buffer */
    "mcr  p15, 0, r0, c7, c6, 0\n"       /* invalidate D-cache */
    "mcr  p15, 0, r0, c7, c5, 0\n"       /* invalidate I-cache */
    "mcr  p15, 0, r0, c8, c7, 0\n"       /* invalidate TLBs */
    "mcr  p15, 0, %0, c2, c0, 0\n"       /* TTB */
    "mov  r0, #1\n"
    "mcr  p15, 0, r0, c3, c0, 0\n"       /* domain 0 manager... */
    "mvn  r0, #0\n"
    "mcr  p15, 0, r0, c3, c0, 0\n"       /* ...all domains manager */
    :
    : "r"(g_pgtable)
    : "r0", "memory"
  );

  __asm__ __volatile__("mrc p15, 0, %0, c1, c0, 0" : "=r"(ctrl));
  ctrl |= (1u << 12) | (1u << 3) | (1u << 2) | (1u << 0);  /* I, W, C, M */
  __asm__ __volatile__("mcr p15, 0, %0, c1, c0, 0\n nop\n nop\n nop\n"
                       : : "r"(ctrl) : "memory");
}

/* Clean + invalidate the D-cache and switch MMU/caches off again (before
 * handing control back to the monitor, which runs MMU off).
 */

void sta206x_mmu_disable(void)
{
  uint32_t ctrl;

  __asm__ __volatile__
  (
    "1: mrc p15, 0, r15, c7, c14, 3\n"   /* test, clean and invalidate */
    "   bne 1b\n"
    "   mov r0, #0\n"
    "   mcr p15, 0, r0, c7, c10, 4\n"
    : : : "r0", "memory", "cc"
  );
  __asm__ __volatile__("mrc p15, 0, %0, c1, c0, 0" : "=r"(ctrl));
  ctrl &= ~((1u << 2) | (1u << 0));
  __asm__ __volatile__("mcr p15, 0, %0, c1, c0, 0\n nop\n nop\n nop\n"
                       "mov r0, #0\n mcr p15, 0, r0, c7, c5, 0\n"
                       "mcr p15, 0, r0, c8, c7, 0\n"
                       : : "r"(ctrl) : "r0", "memory");
}
