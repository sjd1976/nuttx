/****************************************************************************
 * arch/arm/src/arm/arm_nommuhead.S
 *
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "arm.h"
#include "arm_internal.h"

/****************************************************************************
 * Macros
 ****************************************************************************/

	/* This macro will modify r0, r1, r2 and r14 */

#ifdef CONFIG_DEBUG_FEATURES
	.macro	showprogress, code
	mov		r0, #\code
	bl		arm_lowputc
	.endm
#else
	.macro	showprogress, code
	.endm
#endif

/****************************************************************************
 * OS Entry Point
 ****************************************************************************/

/* We assume the bootloader has already initialized most of the h/w for
 * us and that only leaves us having to do some os specific things
 * below.
 */
	.text
	.syntax	unified
	.arm
	.global __start
	.type	__start, #function
__start:
#ifdef CONFIG_ARCH_CHIP_STA206X
	/* nuvi1390: r0 = API table of the m4 monitor (in its image, 0x60000..
	 * 0x7ffff).  Anything else = a second entry (e.g. a jump through NULL):
	 * record lr/cpsr/sp/r0 at 0x03df0000 and stop.
	 */

	sub		r1, r0, #0x60000
	cmp		r1, #0x20000
	blo		1f
	ldr		r1, =0x03df0000
	str		lr, [r1]
	mrs		r2, cpsr
	str		r2, [r1, #4]
	str		sp, [r1, #8]
	str		r0, [r1, #12]
	ldr		r2, =0x5eca11ed
	str		r2, [r1, #16]
2:	b		2b
1:
	ldr		r1, =g_sta206x_bootarg
	str		r0, [r1]
#endif
#ifdef CONFIG_ARCH_CHIP_MT3351
	/* nuvi52: r0 = API table of the usbdebug resident monitor that started us
	 * from RAM.  Save it before anything else (g_mt3351_bootarg is in .data,
	 * so the BSS clear below does not touch it).
	 */

	/* A second entry (e.g. a call through a NULL pointer reaching the
	 * vector at 0) has r0 = 0: record lr/cpsr/sp at 0x11f01060 (survives
	 * a watchdog reset) and stop, so the watchdog restarts the unit.
	 */

	cmp		r0, #0x10000000
	bhs		1f
	ldr		r1, =0x11f01060
	str		lr, [r1]
	mrs		r2, cpsr
	str		r2, [r1, #4]
	str		sp, [r1, #8]
	ldr		r2, =0x5eca11ed
	str		r2, [r1, #12]
2:	b		2b
1:
	ldr		r1, =g_mt3351_bootarg
	str		r0, [r1]

	/* ARMv6 unaligned-access model: U=1 (bit 22), A=0 (bit 1).  The loader
	 * leaves U=0 (legacy rotated loads), which silently corrupts any
	 * unaligned access GCC or hand-written code may make.
	 */

	mrc		p15, 0, r1, c1, c0, 0
	orr		r1, r1, #0x00400000
	bic		r1, r1, #0x00000002
	mcr		p15, 0, r1, c1, c0, 0

#ifdef CONFIG_MT3351_ICACHE_OFF
	/* Experiment: run with the I-cache disabled (c1 bit 12 = 0), to take
	 * cache coherency of the RAM-loaded image out of the picture.
	 */

	mrc		p15, 0, r1, c1, c0, 0
	bic		r1, r1, #0x1000
	mcr		p15, 0, r1, c1, c0, 0
#endif
#endif

	/* First, setup initial processor mode */

	mov		r0, #(PSR_MODE_SYS | PSR_I_BIT | PSR_F_BIT )
	msr		cpsr, r0

	/* Setup system stack (and get the BSS range) */

	adr		r0, .Lbssinit
	ldmia		r0, {r4, r5, sp}

	showprogress	'A'

	/* Copy system .data sections to new home in RAM. */

#ifdef CONFIG_BOOT_RUNFROMFLASH

	adr		r3, .Ldatainit
	ldmia		r3, {r0, r1, r2}

1:	ldmia		r0!, {r3, r6 - r12}
	stmia		r1!, {r3, r6 - r12}
	cmp		r1, r2
	blt		1b

#endif

	showprogress	'B'

	/* Clear system BSS section */

	mov		r0, #0
1:	cmp		r4, r5
	strcc		r0, [r4], #4
	bcc		1b

	/* Perform early serial initialization */

	mov		fp, #0

#if defined(CONFIG_ARCH_CHIP_STA206X)
	bl		sta206x_earlyinit
#elif defined(CONFIG_ARCH_CHIP_OMAP16XX)
	bl		omap16xx_earlyinit
#elif defined(CONFIG_ARCH_CHIP_MT3351)
	/* MMU/D-cache, early vectors, console ring, debug watchdog: needed in
	 * every configuration, not only with a serial console.
	 */

	bl		mt3351_earlyinit
#elif defined(USE_EARLYSERIALINIT)
	bl		arm_earlyserialinit
#endif

#ifdef CONFIG_DEBUG_FEATURES
	mov		r0, #'C'
	bl		up_putc
	mov		r0, #'\n'
	bl		up_putc
#endif

	/* Initialize onboard LEDs */

#ifdef CONFIG_ARCH_LEDS
	bl		board_autoled_initialize
#endif

	/* Finally branch to the OS entry point */

	mov		lr, #0				/* LR = return address (none) */
	b		nx_start			/* Branch to nx_start */

	/* Variables:
	 * _sbss is the start of the BSS region (see ld.script)
	 * _ebss is the end of the BSS region (see ld.script)
	 * The idle task stack starts at the end of BSS and is
	 * of size CONFIG_IDLETHREAD_STACKSIZE.  The heap continues
	 * from there until the end of memory.  See g_idle_topstack
	 * below.
	 */

.Lbssinit:
	.long	_sbss
	.long	_ebss
	.long	_ebss+CONFIG_IDLETHREAD_STACKSIZE

#ifdef CONFIG_BOOT_RUNFROMFLASH
.Ldatainit:
	.long	_eronly	/* Where .data defaults are stored in FLASH */
	.long	_sdata	/* Where .data needs to reside in SDRAM */
	.long	_edata
#endif

	.size	__start, .-__start

	/* This global variable is unsigned long g_idle_topstack and is
	 * exported from here only because of its coupling to LCO
	 * above.
	 */

	.data
	.align	4
	.globl	g_idle_topstack
	.type	g_idle_topstack, object
g_idle_topstack:
	.long	_ebss+CONFIG_IDLETHREAD_STACKSIZE
	.size	g_idle_topstack, .-g_idle_topstack

	.end
