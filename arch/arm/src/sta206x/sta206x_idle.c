/****************************************************************************
 * arch/arm/src/sta206x/sta206x_idle.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * IDLE: ARM926 wait-for-interrupt instead of spinning at ~351 MHz.  The
 * sequence is Linux's cpu_arm926_do_idle (arch/arm/mm/proc-arm926.S):
 * drain the write buffer, I-cache off (and FIQ masked) around the CP15
 * c7,c0,4 wait, then restore.  IRQs are masked here as Linux does; the
 * core still wakes on nIRQ and the IRQ is taken at up_irq_restore().
 * Wake sources: the 1 kHz MTU tick (which also polls the USB console),
 * USB, GPS and the other VIC interrupts.  DMA (audio) and the LCD keep
 * running: only the core clock stops.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdbool.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"

/* Runtime switch (/dev/power "wfi 0|1", for power measurements): false =
 * return at once, i.e. the IDLE loop spins like it did before WFI.
 */

volatile bool g_sta206x_idle_wfi = true;

void up_idle(void)
{
#if defined(CONFIG_SUPPRESS_INTERRUPTS) || defined(CONFIG_SUPPRESS_TIMER_INTS)
  nxsched_process_timer();
#else
  irqstate_t flags;

  if (!g_sta206x_idle_wfi)
    {
      return;
    }

#ifdef ARM_THREADS_FIQ_ENABLED
  /* The IDLE thread started with FIQ masked (arm_head.S): unmask it so the
   * hang watchdog's FIQ is taken here too.
   */

  __asm__ __volatile__("mrs r0, cpsr\n\tbic r0, r0, #0x40\n\t"
                       "msr cpsr_c, r0" ::: "r0", "memory");
#endif

  flags = up_irq_save();

  __asm__ __volatile__(
    "mov   r0, #0\n\t"
    "mrc   p15, 0, r1, c1, c0, 0\n\t"           /* control register */
    "mcr   p15, 0, r0, c7, c10, 4\n\t"          /* drain write buffer */
    "bic   r2, r1, #(1 << 12)\n\t"
    "mrs   r3, cpsr\n\t"
    "orr   ip, r3, #0x40\n\t"                   /* FIQ off while I$ off */
    "msr   cpsr_c, ip\n\t"
    "mcr   p15, 0, r2, c1, c0, 0\n\t"           /* I-cache off */
    "mcr   p15, 0, r0, c7, c0, 4\n\t"           /* wait for interrupt */
    "mcr   p15, 0, r1, c1, c0, 0\n\t"           /* restore I-cache */
    "msr   cpsr_c, r3\n\t"
    ::: "r0", "r1", "r2", "r3", "ip", "memory");

  up_irq_restore(flags);
#endif
}
