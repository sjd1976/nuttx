/****************************************************************************
 * arch/arm/src/mt3351/musbdev_port.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * What common/musbdev.c needs to know about this chip.
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_MT3351_MUSBDEV_PORT_H
#define __ARCH_ARM_SRC_MT3351_MUSBDEV_PORT_H

#define USB_BASE              MT3351_USB_BASE
#define MUSBDEV_IRQ           MT3351_IRQ_USB

/* Free-running timer, counting up */

#define MUSBDEV_NOW()         getreg32(MT3351_GPT2_COUNT)
#define MUSBDEV_NOW_HZ        MT3351_GPT2_HZ

/* EP0 + EP1..4; the FIFO RAM is divided by software, 64 bytes for each
 * endpoint and direction.
 */

#define MUSBDEV_NEPNUM        5
#define MUSBDEV_DYNFIFO       1
#define MUSBDEV_FIFO_MAX(ep)  FIFO_SLOT

#define MUSBDEV_LOGADDR       CONFIG_MT3351_USBDEV_LOGADDR
#define MUSBDEV_LOGSIZE       CONFIG_MT3351_USBDEV_LOGSIZE

#ifdef CONFIG_MT3351_USBDEV_DISCONNECT_MS
#  define MUSBDEV_DISCONNECT_MS CONFIG_MT3351_USBDEV_DISCONNECT_MS
#else
#  define MUSBDEV_DISCONNECT_MS 100
#endif

#ifdef CONFIG_MT3351_USBDEV_FLATREGS
#  define MUSBDEV_FLATREGS    1
#endif

#ifdef CONFIG_MT3351_USBDEV_ENUMWDT
#  define MUSBDEV_ENUMWDT     1
#endif

#define musbdev_fbdbg         mt3351_fbdbg

#endif /* __ARCH_ARM_SRC_MT3351_MUSBDEV_PORT_H */
