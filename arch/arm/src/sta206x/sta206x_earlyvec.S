/* Early exception reporter for the nuvi52 bring-up.
 * Installed at 0x0 by arm_earlyserialinit (before NuttX's own vectors, which
 * up_irqinitialize copies over it later).  Every exception prints its type,
 * the return address, SPSR, DFAR/DFSR/IFSR over the monitor's USB print()
 * and halts.  Uses a private stack, does not touch NuttX state.
 */

	.text
	.arm
	.global	sta206x_earlyvec_start
	.global	sta206x_earlyvec_end
sta206x_earlyvec_start:
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	ldr	pc, [pc, #0x18]
	.word	ev_reset, ev_undef, ev_swi, ev_pabt, ev_dabt, ev_resv, ev_irq, ev_fiq
sta206x_earlyvec_end:

ev_reset: mov	r0, #0
	b	ev_common
ev_undef: mov	r0, #1
	b	ev_common
ev_swi:	mov	r0, #2
	b	ev_common
ev_pabt: mov	r0, #3
	b	ev_common
ev_dabt: mov	r0, #4
	b	ev_common
ev_resv: mov	r0, #5
	b	ev_common
ev_irq:	mov	r0, #6
	b	ev_common
ev_fiq:	mov	r0, #7
ev_common:
	mov	r1, lr
	mrs	r2, spsr
	ldr	sp, =ev_stack_top
	mrc	p15, 0, r3, c6, c0, 0		/* DFAR */
	mrc	p15, 0, r12, c5, c0, 0		/* DFSR */
	mrc	p15, 0, lr, c5, c0, 1		/* IFSR */
	push	{r12, lr}
	bl	sta206x_earlyfault		/* (type, lr, spsr, dfar, [sp]=dfsr, ifsr) */
1:	b	1b

	.bss
	.balign	8
	.space	1024
ev_stack_top:
