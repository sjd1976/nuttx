/****************************************************************************
 * boards/arm/sta206x/nuvi1390/src/nuvi1390_poweroff.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Power off the way the stock software does (see docs/nuvi1390.md):
 *   PMIC: 0x08 = 0x07 (touch converter off), 0x01 = 0x3d (power path),
 *   backlight off; then, running from on-chip SRAM (SDRAM goes into
 *   self-refresh): PMU 0x101e9000 &= ~0x13 [I: releases the PMIC hold
 *   lines], SDRAM controller +0x20 |= 4, wait +0x04 bit 2, SRC +0x08 = 0,
 *   PMU &= ~0x10, SRC mode SLOW (wait status 2), SRC mode SLEEP, loop.
 * Our routine is copied over Garmin's copy at 0xa0020008 (same purpose;
 * 0xa0020000 = board word, kept).
 ****************************************************************************/

#include <nuttx/config.h>

#include <string.h>
#include <unistd.h>
#include <sys/boardctl.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/irq.h>

#include "arm_internal.h"

int sta206x_pmic_write(uint8_t reg, uint8_t val);
int sta206x_pmic_read(uint8_t reg);
void sta206x_mmu_disable(void);

#define SRAM_PWROFF  0xa0020008u

extern const uint8_t nuvi1390_pwroff_start[];
extern const uint8_t nuvi1390_pwroff_end[];

__asm__
(
  "  .section .text.nuvi1390_pwroff, \"ax\"\n"
  "  .arm\n"
  "  .balign 4\n"
  "  .global nuvi1390_pwroff_start\n"
  "nuvi1390_pwroff_start:\n"
  "  ldr  r3, 9f\n"                       /* PMU */
  "  ldr  r0, [r3]\n"
  "  bic  r0, r0, #0x13\n"
  "  str  r0, [r3]\n"
  "  ldr  r0, 9f+4\n"                     /* SDRAM controller */
  "  ldr  r1, [r0, #0x20]\n"
  "  orr  r1, r1, #4\n"                   /* self-refresh request */
  "  str  r1, [r0, #0x20]\n"
  "1: ldr  r1, [r0, #4]\n"
  "  tst  r1, #4\n"
  "  beq  1b\n"
  "  ldr  r0, 9f+8\n"                     /* SRC */
  "  mov  r1, #0\n"
  "  str  r1, [r0, #8]\n"
  "  ldr  r1, [r3]\n"
  "  bic  r1, r1, #0x10\n"
  "  str  r1, [r3]\n"
  "  ldr  r1, [r0]\n"
  "  bic  r1, r1, #7\n"
  "  orr  r1, r1, #2\n"                   /* SLOW */
  "  str  r1, [r0]\n"
  "2: ldr  r1, [r0]\n"
  "  and  r1, r1, #0x78\n"
  "  cmp  r1, #0x10\n"
  "  bne  2b\n"
  "  ldr  r1, [r0]\n"
  "  bic  r1, r1, #7\n"                   /* SLEEP */
  "  str  r1, [r0]\n"
  "3: b    3b\n"
  "9: .word 0x101e9000, 0x10110000, 0x101e0000\n"
  "  .global nuvi1390_pwroff_end\n"
  "nuvi1390_pwroff_end:\n"
  "  .text\n"
);

int board_power_off(int status)
{
  size_t n = nuvi1390_pwroff_end - nuvi1390_pwroff_start;

  UNUSED(status);

  sync();                                       /* flush the GARMIN volume */

  sta206x_pmic_write(0x08, 0x07);               /* touch converter off */
  sta206x_pmic_write(0x16, sta206x_pmic_read(0x16) & ~0x80);  /* backlight */
  sta206x_pmic_write(0x01, 0x3d);               /* Garmin's power-off path */

  up_irq_save();
#ifdef CONFIG_STA206X_WDOG
  {
    void sta206x_wdog_disable(void);
    sta206x_wdog_disable();                     /* SDRAM goes to self-refresh */
  }
#endif

#ifdef CONFIG_STA206X_DCACHE
  sta206x_mmu_disable();                        /* also cleans the D-cache */
#endif
  memcpy((void *)SRAM_PWROFF, nuvi1390_pwroff_start, n);
  __asm__ __volatile__("mov r0, #0\n\t"
                       "mcr p15, 0, r0, c7, c5, 0\n\t"   /* I-cache */
                       "mcr p15, 0, r0, c7, c10, 4\n\t"
                       : : : "r0", "memory");
  ((void (*)(void))SRAM_PWROFF)();
  for (; ; );
}
