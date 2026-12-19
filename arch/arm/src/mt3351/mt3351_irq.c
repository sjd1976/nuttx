/* arch/arm/src/mt3351/mt3351_irq.c */
/****************************************************************************
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdio.h>

#include <stdint.h>
#include <string.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm.h"
#include "arm_internal.h"
#include "chip.h"

/* The vector table (arm_vectortab.S, _vector_start.._vector_end) is a
 * self-contained block of 'ldr pc,[pc,#..]' plus absolute addresses, so it can
 * simply be copied to address 0, which is ITCM bank 0 on this chip (enabled at
 * base 0 by the boot loader / GarminOS-style setup; V bit = 0 -> low vectors).
 */

extern uint32_t _vector_start[];
extern uint32_t _vector_end[];

static void mt3351_copyvectors(void)
{
  volatile uint32_t *dest;
  uint32_t *src = _vector_start;
  uintptr_t zero = 0;

  /* Hide the null address from the optimiser (address 0 is real memory). */

  __asm__ __volatile__("" : "+r"(zero));
  dest = (volatile uint32_t *)zero;

  while (src < _vector_end)
    {
      *dest++ = *src++;
    }

  mt3351_fbdbg(11, 0xfd20);                      /* orange: vectors copied */

  /* No I-cache maintenance: the vectors live in ITCM, and TCM is never
   * cached, so instruction fetches from 0x0 already see the new table.
   * (The c7,c5,0 / c7,c5,4 pair hung here on the first NuttX boots,
   * although the same pair works in the usbdebug monitor - not understood.)
   */
}

void up_irqinitialize(void)
{
  mt3351_fbdbg(1, 0xffe0);                       /* yellow: irq init */
  up_puts("[mt3351] up_irqinitialize: start\n");

  /* Disable every source.  The boot loader leaves IRQ 39 (timer) enabled. */

  putreg32(0xffffffff, MT3351_CIRQ_DIS(0));
  putreg32(0xffffffff, MT3351_CIRQ_DIS(32));
  mt3351_fbdbg(9, 0xfd20);                       /* orange: all IRQs disabled */
  up_puts("[mt3351] irq: all disabled\n");

  /* Clear pending timer status (the tick timer may already be running). */

  putreg32(getreg32(MT3351_GPT_IRQSTA), MT3351_GPT_IRQACK);
  mt3351_fbdbg(10, 0xfd20);                      /* orange: timer acked */
  up_puts("[mt3351] irq: timer acked\n");

  mt3351_copyvectors();
  mt3351_fbdbg(2, 0x07e0);                       /* green: vectors installed */
  up_puts("[mt3351] irq: vectors installed, enabling CPU IRQs\n");

#ifndef CONFIG_SUPPRESS_INTERRUPTS
  arm_color_intstack();
  up_irq_restore(PSR_MODE_SYS | PSR_F_BIT);
#endif
}

void up_disable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      putreg32(1u << (irq & 31), MT3351_CIRQ_DIS(irq));
    }
}

void up_enable_irq(int irq)
{
  if ((unsigned)irq < NR_IRQS)
    {
      putreg32(1u << (irq & 31), MT3351_CIRQ_EN(irq));
    }
}

/* EOI is written after the handler ran (as the Garmin loader does), so the
 * generic ack hook is empty.
 */

void arm_ack_irq(int irq)
{
  UNUSED(irq);
}

uint32_t *arm_decodeirq(uint32_t *regs)
{
  uint32_t sta = getreg32(MT3351_CIRQ_STA);

  if ((sta & MT3351_CIRQ_STA_NONE) == 0)
    {
      int irq = (int)(sta & MT3351_CIRQ_STA_MASK);

      if (irq < NR_IRQS)
        {
          regs = arm_doirq(irq, regs);
          putreg32((uint32_t)irq, MT3351_CIRQ_EOI);
        }
    }

  return regs;
}
