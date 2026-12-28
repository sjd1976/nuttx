/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_timerisr.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * System tick on MPU timer 1.  Also feeds the watchdog and serves the USB
 * console.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <arch/irq.h>

#include "arm_internal.h"
#include "chip.h"
#include "sched/sched.h"

/* Leave a trace for the case that everything stops (chip.h) */

static void last_tick(void)
{
  volatile uint32_t *p = (volatile uint32_t *)OMAP_LASTTICK;
  FAR struct tcb_s *tcb = running_task();
  FAR const uint32_t *regs = tcb->xcp.regs;

  p[0] = (uint32_t)clock_systime_ticks();
  p[4] = tcb->pid;
  p[5] = 0;
  if (regs != NULL)
    {
      p[1] = regs[REG_PC];
      p[2] = regs[REG_LR];
      p[3] = regs[REG_SP];
    }

#if CONFIG_TASK_NAME_SIZE >= 8
  for (int i = 0; i < 8; i++)
    {
      ((volatile char *)&p[6])[i] = tcb->name[i];
    }
#endif
}

static int omap16xx_timerisr(int irq, void *context, void *arg)
{
#if CONFIG_OMAP16XX_WDOG_SEC > 0
  static unsigned int ticks;

  if (++ticks >= TICK_PER_SEC)
    {
      ticks = 0;
      omap16xx_wdog_feed();
    }
#endif

  last_tick();
  nxsched_process_timer();
  omap16xx_usbcon_poll();
  return 0;
}

void up_timer_initialize(void)
{
  putreg32(OMAP_TIMER_CLKEN, OMAP_TIMER1_CNTL);
  putreg32(OMAP_TIMER_HZ / (1000000 / CONFIG_USEC_PER_TICK) - 1,
           OMAP_TIMER1_LOAD);
  putreg32(OMAP_TIMER_CLKEN | OMAP_TIMER_AR | OMAP_TIMER_ST,
           OMAP_TIMER1_CNTL);

  irq_attach(OMAP_IRQ_TIMER1, omap16xx_timerisr, NULL);
  up_enable_irq(OMAP_IRQ_TIMER1);
}
