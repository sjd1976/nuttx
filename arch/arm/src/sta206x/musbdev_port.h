/****************************************************************************
 * arch/arm/src/sta206x/musbdev_port.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * What common/musbdev.c needs to know about this chip.
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_STA206X_MUSBDEV_PORT_H
#define __ARCH_ARM_SRC_STA206X_MUSBDEV_PORT_H

#define USB_BASE              STA_USB_BASE
#define MUSBDEV_IRQ           STA206X_IRQ_USB

/* Free-running timer, counting up */

#define MUSBDEV_NOW()         (0u - getreg32(STA_FREERUN))
#define MUSBDEV_NOW_HZ        STA_MTU_HZ

/* EP0 + EP1..3 (the Garmin loader uses EP1 OUT, EP2 IN, EP3 IN).  FIXED
 * FIFOs (CONFIGDATA 0x02): EP1 rx 512 / tx 128, EP2 and EP3 16 bytes.
 */

#define MUSBDEV_NEPNUM        4
#define MUSBDEV_FIFO_MAX(ep)  ((ep) == 1 ? 64 : 16)

#define MUSBDEV_LOGADDR       CONFIG_STA206X_USBDEV_LOGADDR
#define MUSBDEV_LOGSIZE       CONFIG_STA206X_USBDEV_LOGSIZE

#ifdef CONFIG_STA206X_USBDEV_DISCONNECT_MS
#  define MUSBDEV_DISCONNECT_MS CONFIG_STA206X_USBDEV_DISCONNECT_MS
#else
#  define MUSBDEV_DISCONNECT_MS 100
#endif

#ifdef CONFIG_STA206X_USBDEV_FLATREGS
#  define MUSBDEV_FLATREGS    1
#endif

#ifdef CONFIG_STA206X_USBDEV_ENUMWDT
#  define MUSBDEV_ENUMWDT     1
#endif

/* The polled console keeps the controller until a class driver registers */

#ifdef CONFIG_STA206X_USBDEV_ONDEMAND
#  define MUSBDEV_ONDEMAND    1
#  define musbdev_usbcon_resume sta206x_usbcon_resume
#endif

/* Debug progress squares: 8x8 at the top of the framebuffer */

static void musbdev_fbdbg(int step, unsigned int rgb565)
{
  volatile uint16_t *fb = (volatile uint16_t *)getreg32(0x10120010);

  if ((uintptr_t)fb < 0x03e00000u || (uintptr_t)fb >= 0x04000000u)
    {
      return;
    }

  for (int y = 0; y < 8; y++)
    {
      for (int x = 0; x < 8; x++)
        {
          fb[y * 480 + step * 10 + x] = rgb565;
        }
    }
}

#endif /* __ARCH_ARM_SRC_STA206X_MUSBDEV_PORT_H */
