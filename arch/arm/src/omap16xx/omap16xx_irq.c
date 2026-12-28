/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_irq.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Two-level interrupt handler: 32 level 1 lines, level 2 cascaded on line 0.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm.h"
#include "arm_internal.h"
#include "chip.h"

#define NBANKS  (NR_IRQS / 32)

extern uint32_t _vector_start[];
extern uint32_t _vector_end[];

/* 1 = level sensitive, 0 = edge (OMAP16xx interrupt mapping) */

static const uint32_t g_level[NBANKS] =
{
  0xb3fefe8f, 0xfdb7c1fd, 0xffffb7ff, 0xffffffff, 0xffffffff
};

/* Shadow of the mask registers */

static uint32_t g_mask[NBANKS];

void up_irqinitialize(void)
{
  volatile uint32_t *dst = (volatile uint32_t *)OMAP_VECTOR_RAM;
  const uint32_t *src = _vector_start;

  for (int b = 0; b < NBANKS; b++)
    {
      uint32_t base = OMAP_IH_BASE(b);

      g_mask[b] = 0xffffffff;
      putreg32(0xffffffff, base + OMAP_IH_MIR);
      putreg32(0, base + OMAP_IH_ITR);
      for (int i = 0; i < 32; i++)
        {
          putreg32(((g_level[b] >> i) & 1) << 1, base + OMAP_IH_ILR(i));
        }
    }

  putreg32(3, OMAP_IH_BASE(1) + OMAP_IH_CONTROL);
  putreg32(3, OMAP_IH_BASE(0) + OMAP_IH_CONTROL);

  while (src < _vector_end)
    {
      *dst++ = *src++;
    }

  __asm__ __volatile__("mcr p15, 0, %0, c7, c10, 4\n\t"  /* drain writes */
                       "mcr p15, 0, %0, c7, c5, 0"       /* flush I-cache */
                       : : "r"(0) : "memory");

  up_enable_irq(OMAP_IRQ_IH2);

#ifndef CONFIG_SUPPRESS_INTERRUPTS
  arm_color_intstack();
  up_irq_restore(PSR_MODE_SYS | PSR_F_BIT);
#endif
}

void up_disable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      irqstate_t flags = up_irq_save();

      g_mask[irq >> 5] |= 1u << (irq & 31);
      putreg32(g_mask[irq >> 5], OMAP_IH_BASE(irq >> 5) + OMAP_IH_MIR);
      up_irq_restore(flags);
    }
}

void up_enable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      irqstate_t flags = up_irq_save();

      g_mask[irq >> 5] &= ~(1u << (irq & 31));
      putreg32(g_mask[irq >> 5], OMAP_IH_BASE(irq >> 5) + OMAP_IH_MIR);
      up_irq_restore(flags);
    }
}

void arm_ack_irq(int irq)
{
  UNUSED(irq);                          /* done in arm_decodeirq() */
}

uint32_t *arm_decodeirq(uint32_t *regs)
{
  /* Reading SIR clears an edge request; the CONTROL write after the handler
   * lets the controller present the next interrupt.
   */

  int irq = getreg32(OMAP_IH1_BASE + OMAP_IH_SIR_IRQ) & 31;

  if (irq == OMAP_IRQ_IH2)
    {
      irq = 32 + (getreg32(OMAP_IH2_BASE + OMAP_IH_SIR_IRQ) & 127);
      regs = arm_doirq(irq, regs);
      putreg32(1, OMAP_IH2_BASE + OMAP_IH_CONTROL);
    }
  else
    {
      regs = arm_doirq(irq, regs);
    }

  putreg32(1, OMAP_IH1_BASE + OMAP_IH_CONTROL);
  return regs;
}
