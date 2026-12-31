/****************************************************************************
 * boards/arm/omap16xx/nuvi350/include/board.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Garmin nuvi 350 board definitions.
 ****************************************************************************/

#ifndef __BOARDS_ARM_OMAP16XX_NUVI350_INCLUDE_BOARD_H
#define __BOARDS_ARM_OMAP16XX_NUVI350_INCLUDE_BOARD_H

#include <nuttx/fs/ioctl.h>

/* /dev/fwupdate ioctls (CONFIG_OMAP16XX_FWUPDATE, omap16xx_nand.c):
 * stages a Slot A payload (64-byte header + LZ4-HC nuttx.bin)
 * in OMAP_FWU_BUF (0x11c00000, 2 MiB) and writes ONLY Slot A.
 */

#define FWU200IOC_RESET    _BIOC(0x90)
#define FWU200IOC_LOADRAM  _BIOC(0x91)
#define FWU200IOC_CHECK    _BIOC(0x92)
#define FWU200IOC_INSTALL  _BIOC(0x93)

#endif /* __BOARDS_ARM_OMAP16XX_NUVI350_INCLUDE_BOARD_H */
