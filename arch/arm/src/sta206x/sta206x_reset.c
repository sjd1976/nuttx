/****************************************************************************
 * arch/arm/src/sta206x/sta206x_reset.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Reset via the SP805 watchdog (0x101e1000), as the m4b monitor's 'R'
 * (live-tested 2026-12-17: the unit reboots into the monitor in ~5 s).
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/arch.h>

#include "arm_internal.h"
#include "chip.h"

/* m4b (flashed 2026-12-17, sha256 6fbe1de1...) .data = 0x63f00..0x63f9f,
 * pristine copy from m4b.bin: restored so the re-entered monitor starts
 * exactly as after a boot (its statics, e.g. in_prog, are stale otherwise).
 */

#define M4B_DATA     0x00063f00
#define M4B_HDR1     0x00063fa0           /* header [4] = image end */
#define M4B_HDR2     0x000622e0           /* header [8] = HWID ptr  */

static const uint32_t g_m4b_data[40] =
{
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xffff0008,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00200209, 0x80000101, 0x00040932,
    0x00ff0200, 0x05070000, 0x00400281, 0x01050700, 0x00004002,
    0xffffffff, 0x00000000, 0x00000000, 0x00000040, 0x00000040,
    0x00000000, 0x00000000, 0x00000000, 0x00000001, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000
};

/* Start a region 0x0e image like the loader does: copy it to 0x60000 and
 * jump there in system mode with IRQ/FIQ off (MMU off here; m5 copes with
 * both).  The warm flag is cleared, so m5 autoboots its payload.  Used for
 * "reboot 9" (boot the installed firmware) instead of the SP805, whose reset
 * after NuttX ends in the loader's sleep path (2026-12-18).  No return.
 */

void sta206x_boot_image(FAR const uint32_t *img, uint32_t len)
{
  volatile uint32_t *dst = (volatile uint32_t *)0x00060000;
  uint32_t i;

  up_irq_save();
#ifdef CONFIG_STA206X_WDOG
  sta206x_wdog_disable();                        /* m5 must not be bitten */
#endif
  putreg32(0xffffffff, STA_VIC_INTENCLEAR(0));
  putreg32(0xffffffff, STA_VIC_INTENCLEAR(1));
  putreg32(0, STA_VIC_INTSELECT(0));
  putreg32(0, STA_MTU_IMSC(STA_MTU1_BASE));
  putreg32(0x0f, STA_MTU_ICR(STA_MTU1_BASE));
  putreg32(0, STA_MTU_CR(STA_MTU1_BASE, 2));
  putreg8(getreg8(STA_USB_BASE + 1) & ~0x40, STA_USB_BASE + 1);

#ifdef CONFIG_STA206X_DCACHE
  void sta206x_mmu_disable(void);
  sta206x_mmu_disable();                         /* cleans + disables D */
#endif

  for (i = 0; i < (len + 3) / 4; i++)
    {
      dst[i] = img[i];
    }

  putreg32(0, 0x03dff000);                       /* no warm flag: autoboot */
  putreg32(0, 0x03dff004);
  __asm__ __volatile__(
    "mov r0, #0\n\t"
    "mcr p15, 0, r0, c7, c10, 4\n\t"
    "mcr p15, 0, r0, c7, c5, 0\n\t"
    "msr cpsr_c, #0xdf\n\t"
    "ldr r0, =0x60000\n\t"
    "bx r0\n\t" ::: "r0", "memory");
  for (; ; );
}

void up_systemreset(void)
{
  up_irq_save();
#ifdef CONFIG_STA206X_WDOG
  sta206x_wdog_disable();
#endif

  /* Leave the hardware as the m4b monitor does when its (working) 'R'
   * resets: no VIC sources, no MTU interrupt, USB soft-disconnected.
   * NuttX's first reset left IRQ 5 enabled + pending and the unit hung
   * with a blank lit screen (loader stuck?) - 2026-12-17.
   */

  putreg32(0xffffffff, STA_VIC_INTENCLEAR(0));
  putreg32(0, STA_VIC_INTSELECT(0));
  putreg32(0, STA_MTU_IMSC(STA_MTU1_BASE));
  putreg32(0x0f, STA_MTU_ICR(STA_MTU1_BASE));
  putreg32(0, STA_MTU_CR(STA_MTU1_BASE, 2));
  putreg8(getreg8(STA_USB_BASE + 1) & ~0x40, STA_USB_BASE + 1);  /* POWER.SOFTCONN off */
  /* The SP805 reset hangs after NuttX ran (blank lit screen, no USB;
   * cause unknown, 2026-12-17), while the m4b monitor is still intact at
   * 0x60000 (NuttX never writes below 0x01000000 except the vectors at 0).
   * So "reboot" = restart the monitor in place: it re-installs its vectors,
   * soft-disconnects for 1 s and enumerates again.
   */

  /* m5 monitor (baremetal/m5): word at 0x60010 = b +4, 0x60014 = "M5WR".  It keeps its own
   * pristine .data; we only set the warm flag (= stay in the monitor, no
   * autoboot) and jump.
   */

  if (getreg32(0x60000) == 0xea000002 && getreg32(0x60010) == 0xea000000 &&
      getreg32(0x60014) == 0x5257354d)
    {
#ifdef CONFIG_STA206X_DCACHE
      void sta206x_mmu_disable(void);
      sta206x_mmu_disable();
#endif
      putreg32(0x4d524157, 0x03dff000);          /* "WARM" */
      putreg32(0x3530354d, 0x03dff004);          /* "M505" */
      __asm__ __volatile__(
        "mov r0, #0\n\t"
        "mcr p15, 0, r0, c7, c10, 4\n\t"
        "mcr p15, 0, r0, c7, c5, 0\n\t"
        "msr cpsr_c, #0xdf\n\t"
        "ldr r0, =0x60000\n\t"
        "bx r0\n\t" ::: "r0", "memory");
    }

  if (getreg32(0x60000) == 0xea000002 && getreg32(0x60004) == M4B_HDR1 &&
      getreg32(0x60008) == M4B_HDR2)
    {
#ifdef CONFIG_STA206X_DCACHE
      void sta206x_mmu_disable(void);
      sta206x_mmu_disable();                     /* monitor runs MMU off */
#endif
      for (int i = 0; i < 40; i++)
        {
          putreg32(g_m4b_data[i], M4B_DATA + 4 * i);
        }

      __asm__ __volatile__(
        "mov r0, #0\n\t"
        "mcr p15, 0, r0, c7, c10, 4\n\t"        /* drain write buffer */
        "mcr p15, 0, r0, c7, c5, 0\n\t"         /* invalidate I-cache */
        "msr cpsr_c, #0xdf\n\t"                  /* SYS mode, IRQ/FIQ off */
        "ldr r0, =0x60000\n\t"
        "bx r0\n\t" ::: "r0", "memory");
    }

  putreg32(0x1acce551, STA_WDT_BASE + 0xc00);    /* unlock */
  putreg32(0x1000, STA_WDT_BASE + 0x000);        /* load */
  putreg32(0, STA_WDT_BASE + 0x00c);             /* clear */
  putreg32(3, STA_WDT_BASE + 0x008);             /* INTEN | RESEN */
  putreg32(0, STA_WDT_BASE + 0xc00);
  for (; ; );
}
