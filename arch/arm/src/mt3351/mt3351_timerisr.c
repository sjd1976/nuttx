/* arch/arm/src/mt3351/mt3351_timerisr.c */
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
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <arch/irq.h>

#include <nuttx/sched.h>
#include "sched/sched.h"
#include "arm_internal.h"
#include "chip.h"

/* System tick on GPT channel 1 (IRQ 39).  Tick = 58.5 MHz / (COMPARE + 1).
 * After changing COMPARE the count must be restarted with CON = 0x13 (else it
 * runs on to the 32-bit wrap, ~73 s) - verified live with tickrate.c.
 */

#define TICK_HZ        (1000000 / CONFIG_USEC_PER_TICK)
#define TICK_COMPARE   ((MT3351_GPT_SRC_HZ / TICK_HZ) - 1)

void mt3351_usbcon_poll(void);

#if CONFIG_MT3351_FBSNAP_SEC > 0
/* Debug screenshot: copy the visible framebuffer to SNAP_BASE 0x11100000 (outside the
 * NuttX heap and the framebuffers) so it survives a watchdog reset and can
 * be read back with the usbdebug monitor (tools/nuvi52/fbsnap.py).
 */

#define SNAP_BASE 0x11100000          /* survives a WDT reset; 0x10f00000-0x110000ff does NOT */

static void mt3351_fbsnap(unsigned int ticks)
{
  volatile uint32_t *hdr = (volatile uint32_t *)SNAP_BASE;
  const uint32_t *src = (const uint32_t *)getreg32(0x80130020);
  uint32_t *dst = (uint32_t *)(SNAP_BASE + 16);

  if ((uintptr_t)src < 0x11c00000 || (uintptr_t)src > 0x11f00000)
    {
      src = (const uint32_t *)0x11d40000;
    }

  for (int i = 0; i < 480 * 272 / 2; i++)
    {
      dst[i] = src[i];
    }

  hdr[1] = ticks;
  hdr[2] = (272 << 16) | 480;
  hdr[3] = (uint32_t)(uintptr_t)src;
  hdr[0] = 0x4e534246;                           /* "FBSN" - written last */
#ifdef CONFIG_MT3351_DCACHE
  mt3351_dcache_clean_all();                     /* must reach DRAM before the reset */
#endif
}
#endif

/* Sampling profiler (2026-11-22): every tick records the interrupted PC and
 * task id into a ring in non-cacheable RAM (survives a watchdog reset).
 * Read it with the NSH 'prof' command or tools/nuviprof.py.
 */

#define PROF_BASE   0x11e00000u
#define PROF_N      65536u                       /* entries, power of two */
#define PROF_MAGIC  0x464f5250u                  /* "PROF" */

struct prof_hdr_s
{
  uint32_t magic;
  uint32_t n;
  uint32_t idx;                                  /* total samples */
  uint32_t pad;
};

#define PROFH  ((volatile struct prof_hdr_s *)PROF_BASE)
#define PROFE  ((volatile uint32_t *)(PROF_BASE + 0x10))   /* pc, pid pairs */

static void prof_sample(uint32_t *regs)
{
  uint32_t i = PROFH->idx;
  uint32_t k = (i & (PROF_N - 1)) * 2;
  FAR struct tcb_s *tcb = this_task();

  PROFE[k]     = regs != NULL ? regs[REG_PC] : 0;
  PROFE[k + 1] = tcb != NULL ? tcb->pid : 0xffff;
  PROFH->idx   = i + 1;
}

static int mt3351_timerisr(int irq, uint32_t *regs, void *arg)
{
  static unsigned int ticks;
  uint32_t sta = getreg32(MT3351_GPT_IRQSTA);

  if ((++ticks & 31) == 0)                       /* heartbeat: square 8 flickers */
    {
      mt3351_fbdbg(8, (ticks & 32) ? 0xf800 : 0x001f);
    }

#if CONFIG_MT3351_FBSNAP_SEC > 0
  if (ticks == 1)
    {
      putreg32(0, SNAP_BASE);                   /* invalidate an old snapshot */
    }
  else if (ticks == CONFIG_MT3351_FBSNAP_SEC * TICK_PER_SEC)
    {
      mt3351_fbsnap(ticks);
    }
#endif

#ifdef CONFIG_MT3351_GPS
  mt3351_gps_poll();                           /* drain the GPS UART FIFO */
#endif

#ifdef CONFIG_MT3351_WDT_KEEPALIVE
  if ((ticks % TICK_PER_SEC) == 0)
    {
      putreg32(0x1971, 0x80003008);              /* feed the 10 s watchdog */
    }
#endif

#if CONFIG_MT3351_WDT_AUTORESET > 10
  /* Extended auto-reset: keep feeding the 10 s hardware watchdog until
   * N-10 s, so the unit resets at ~N s (or within 10 s if we die).
   */

  if ((ticks % TICK_PER_SEC) == 0 &&
      ticks < (CONFIG_MT3351_WDT_AUTORESET - 10) * TICK_PER_SEC)
    {
      putreg32(0x1971, 0x80003008);
    }
#endif

  prof_sample(regs);
  putreg32(sta, MT3351_GPT_IRQACK);              /* write-1-to-clear */
  if (sta & 1)
    {
      nxsched_process_timer();
    }

  mt3351_usbcon_poll();                          /* service the USB console */
  return 0;
}

void up_timer_initialize(void)
{
  PROFH->magic = 0;
  PROFH->n     = PROF_N;
  PROFH->idx   = 0;
  PROFH->magic = PROF_MAGIC;

  mt3351_fbdbg(3, 0x07ff);                       /* cyan: timer init */
  up_puts("[mt3351] up_timer_initialize\n");

  putreg32(TICK_COMPARE, MT3351_GPT1_COMPARE);
  putreg32(0x13, MT3351_GPT1_CON);               /* restart (loader init value) */
  putreg32(getreg32(MT3351_GPT_IRQSTA), MT3351_GPT_IRQACK);
  putreg32(getreg32(MT3351_GPT_IRQEN) | 1, MT3351_GPT_IRQEN);

  irq_attach(MT3351_IRQ_GPT, (xcpt_t)mt3351_timerisr, NULL);
  up_enable_irq(MT3351_IRQ_GPT);
  up_puts("[mt3351] timer: IRQ 39 enabled\n");
}
