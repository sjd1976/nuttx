/* arch/arm/include/sta206x/irq.h */

#ifndef __ARCH_ARM_INCLUDE_STA206X_IRQ_H
#define __ARCH_ARM_INCLUDE_STA206X_IRQ_H

/* VIC interrupt numbers (nuvi 1390; Nomadik-style numbering, see chip.h).
 * 0-31 = VIC bank 0, 32-63 = bank 1.
 */

#define STA206X_IRQ_MTU0       4   /* timer block 0x101e2000 (Nomadik MTU0) - unconfirmed */
#define STA206X_IRQ_MTU1       5   /* timer block 0x101e3000 - loader's timer IRQ (static) */
#define STA206X_IRQ_UART3     30   /* BC5 Bluetooth chip */
#define STA206X_IRQ_USB       60   /* MUSB 0x10200000 (loader, static) */

#define NR_IRQS               64

#endif /* __ARCH_ARM_INCLUDE_STA206X_IRQ_H */
