/****************************************************************************
 * arch/arm/src/sta206x/sta206x_timerisr.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * System tick on MTU1 timer 2 (the loader's own 1 kHz tick: 3.25 MHz,
 * periodic, IRQ 5, ack = MTU_ICR bit 2).  Live-tested 2026-12-17.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <arch/irq.h>

#include "arm_internal.h"
#include "chip.h"

#define TICK_HZ   (1000000 / CONFIG_USEC_PER_TICK)
#define TICK_LOAD (STA_MTU_HZ / TICK_HZ)
#define TICK_MTU  STA_MTU1_BASE
#define TICK_N    2

void sta206x_usbcon_poll(void);

static int sta206x_timerisr(int irq, uint32_t *regs, void *arg)
{
#ifdef CONFIG_STA206X_TICK_HEARTBEAT
  static unsigned int ticks;

  if ((++ticks & 31) == 0)
    {
      volatile uint16_t *fb = (volatile uint16_t *)STA_FB_BASE;
      uint16_t c = (ticks & 32) ? 0xf800 : 0x001f;

      for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++)
          fb[y * STA_FB_WIDTH + STA_FB_WIDTH - 8 + x] = c;
    }
#endif

  putreg32(1u << TICK_N, STA_MTU_ICR(TICK_MTU));
  nxsched_process_timer();
  sta206x_usbcon_poll();
  return 0;
}

void up_timer_initialize(void)
{
  putreg32(0, STA_MTU_CR(TICK_MTU, TICK_N));
  putreg32(TICK_LOAD, STA_MTU_LR(TICK_MTU, TICK_N));
  putreg32(TICK_LOAD, STA_MTU_BGLR(TICK_MTU, TICK_N));
  putreg32(STA_MTU_CR_ENA | STA_MTU_CR_PERIODIC | STA_MTU_CR_32BIT,
           STA_MTU_CR(TICK_MTU, TICK_N));
  putreg32(1u << TICK_N, STA_MTU_ICR(TICK_MTU));
  putreg32(getreg32(STA_MTU_IMSC(TICK_MTU)) | (1u << TICK_N),
           STA_MTU_IMSC(TICK_MTU));

  irq_attach(STA206X_IRQ_MTU1, (xcpt_t)sta206x_timerisr, NULL);
  up_enable_irq(STA206X_IRQ_MTU1);
}
