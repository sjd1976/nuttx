/****************************************************************************
 * arch/arm/src/sta206x/sta206x_irq.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * PL190 VIC, two banks (IRQs 0-31 at +0x00, 32-63 at +0x20, Nomadik style).  Live-tested 2026-12-17: MTU1 = IRQ 5,
 * 1001 interrupts in 1000 ms.  Bank 1 (32-63, USB = 60) is not decoded yet.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm.h"
#include "arm_internal.h"
#include "chip.h"

extern uint32_t _vector_start[];
extern uint32_t _vector_end[];

static void sta206x_copyvectors(void)
{
  volatile uint32_t *dest;
  uint32_t *src = _vector_start;
  uintptr_t zero = 0;

  __asm__ __volatile__("" : "+r"(zero));   /* address 0 is real RAM (MMU off) */
  dest = (volatile uint32_t *)zero;

  while (src < _vector_end)
    {
      *dest++ = *src++;
    }

  /* Drain the write buffer and invalidate the I-cache (ARM926 forms). */

  __asm__ __volatile__("1: mrc p15, 0, r15, c7, c10, 3\n\t"   /* clean D-cache (ARM926) */
                       "bne 1b\n\t"
                       "mcr p15, 0, %0, c7, c10, 4\n\t"
                       "mcr p15, 0, %0, c7, c5, 0" :: "r"(0) : "memory", "cc");
}

void up_irqinitialize(void)
{
  for (int b = 0; b < 2; b++)
    {
      putreg32(0xffffffff, STA_VIC_INTENCLEAR(b)); /* loader leaves 5,13,15,28,30 on */
      putreg32(0, STA_VIC_INTSELECT(b));           /* all IRQ, no FIQ */
    }
  sta206x_copyvectors();

#ifndef CONFIG_SUPPRESS_INTERRUPTS
  arm_color_intstack();
  up_irq_restore(PSR_MODE_SYS | PSR_F_BIT);
#endif
}

void up_disable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      putreg32(1u << (irq & 31), STA_VIC_INTENCLEAR(irq >> 5));
    }
}

void up_enable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      putreg32(1u << (irq & 31), STA_VIC_INTENABLE(irq >> 5));
    }
}

void arm_ack_irq(int irq)
{
  UNUSED(irq);                                   /* sources are acked at the peripheral */
}

uint32_t *arm_decodeirq(uint32_t *regs)
{
  for (int b = 0; b < 2; b++)
    {
      uint32_t sta = getreg32(STA_VIC_IRQSTATUS(b));

      while (sta != 0)
        {
          int bit = __builtin_ctz(sta);

          regs = arm_doirq(32 * b + bit, regs);
          sta &= ~(1u << bit);
        }
    }

  return regs;
}
