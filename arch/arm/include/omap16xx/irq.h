/****************************************************************************
 * arch/arm/include/omap16xx/irq.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OMAP16xx interrupts: 0-31 level 1 handler, 32-159 level 2 (four banks).
 ****************************************************************************/

#ifndef __ARCH_ARM_INCLUDE_OMAP16XX_IRQ_H
#define __ARCH_ARM_INCLUDE_OMAP16XX_IRQ_H

#define OMAP_IRQ_IH2       0    /* cascade of the level 2 handler */
#define OMAP_IRQ_TIMER1    26   /* MPU timer 1, measured on the unit */

#define OMAP_IRQ_UART1     (32 + 14)
#define OMAP_IRQ_UART2     (32 + 15)
#define NR_IRQS            160

#endif /* __ARCH_ARM_INCLUDE_OMAP16XX_IRQ_H */
