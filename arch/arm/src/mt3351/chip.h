/* arch/arm/src/mt3351/chip.h */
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

#ifndef __ARCH_ARM_SRC_MT3351_CHIP_H
#define __ARCH_ARM_SRC_MT3351_CHIP_H

/* Register map reverse-engineered from the Garmin nuvi 52 boot loader and
 * confirmed live (see the project notes, CLAUDE.md "Firmware facts").
 */

/* CIRQ interrupt controller */

#define MT3351_CIRQ_BASE        0x80022040
#define MT3351_CIRQ_EN(n)       (MT3351_CIRQ_BASE + 0x00 + 4 * ((n) >> 5)) /* W1: enable  */
#define MT3351_CIRQ_DIS(n)      (MT3351_CIRQ_BASE + 0x08 + 4 * ((n) >> 5)) /* W1: disable */
#define MT3351_CIRQ_STA         (MT3351_CIRQ_BASE + 0x38) /* 5:0 irq, bit8 = none */
#define MT3351_CIRQ_EOI         (MT3351_CIRQ_BASE + 0x3c) /* write irq number */
#define MT3351_CIRQ_STA_NONE    (1 << 8)
#define MT3351_CIRQ_STA_MASK    0x3f

/* GPT timer block: ch1 = system tick, ch2 = free-running 914 kHz counter */

#define MT3351_GPT_BASE         0x8002a000
#define MT3351_GPT_IRQEN        (MT3351_GPT_BASE + 0x00)
#define MT3351_GPT_IRQSTA       (MT3351_GPT_BASE + 0x04)
#define MT3351_GPT_IRQACK       (MT3351_GPT_BASE + 0x08)
#define MT3351_GPT1_CON         (MT3351_GPT_BASE + 0x10)
#define MT3351_GPT1_CLK         (MT3351_GPT_BASE + 0x14)
#define MT3351_GPT1_COUNT       (MT3351_GPT_BASE + 0x18)
#define MT3351_GPT1_COMPARE     (MT3351_GPT_BASE + 0x1c)
#define MT3351_GPT2_COUNT       (MT3351_GPT_BASE + 0x68)
#define MT3351_GPT_SRC_HZ       58500000   /* clock source 2 = 117 MHz bus / 2 */
#define MT3351_GPT2_HZ          914062     /* 58.5 MHz / 2^6 */

/* Mentor MUSB USB controller */

#define MT3351_USB_BASE         0x80100000

/* LCD controller and framebuffer (set up by the boot block) */

#define MT3351_LCD_BASE         0x80130000
#define MT3351_LCD_L0ADDR       (MT3351_LCD_BASE + 0x20)
#define MT3351_LCD_L0PITCH      (MT3351_LCD_BASE + 0x24)
#define MT3351_FB_BASE          0x11d40000
#define MT3351_FB_WIDTH         480
#define MT3351_FB_HEIGHT        272

/* common/nuvi_fb.c: framebuffer address register, the loader's value and
 * the uncached RAM it has to be in.
 */

#define NUVI_FB_ADDRREG         MT3351_LCD_L0ADDR
#define NUVI_FB_DEFAULT         MT3351_FB_BASE
#define NUVI_FB_RAMFIRST        0x11c00000
#define NUVI_FB_RAMEND          0x12000000

/* common/nuvi_crash.c: uncached RAM that survives a watchdog reset, after
 * the profiler ring
 */

#define NUVI_CRASH_BASE         0x11e90000
#define NUVI_CRASH_SIZE         0x00008000

/* Debug progress squares on the framebuffer (mt3351_fbdbg.c) */

#ifndef __ASSEMBLY__
void mt3351_fbdbg(int step, unsigned int rgb565);
#endif

int mt3351_touch_initialize(void);
int mt3351_emmc_initialize(void);
int mt3351_sdcard_initialize(void);
int mt3351_power_initialize(void);
int mt3351_pcm_initialize(void);
int mt3351_pcm_busy(void);
int mt3351_gps_initialize(void);
void mt3351_gps_poll(void);
int mt3351_backlight_initialize(void);
void mt3351_backlight_set(int level);
int mt3351_backlight_get(void);

void mt3351_crash_early(void);
void mt3351_crash_clean(void);
int mt3351_crash_initialize(void);

void mt3351_mmu_enable(void);
void mt3351_dcache_clean_all(void);

#endif /* __ARCH_ARM_SRC_MT3351_CHIP_H */
