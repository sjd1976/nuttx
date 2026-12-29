/****************************************************************************
 * boards/arm/omap16xx/nuvi200/include/board.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Garmin nuvi 200 board definitions.
 ****************************************************************************/

#ifndef __BOARDS_ARM_OMAP16XX_NUVI200_INCLUDE_BOARD_H
#define __BOARDS_ARM_OMAP16XX_NUVI200_INCLUDE_BOARD_H

#include <nuttx/fs/ioctl.h>

/* /dev/fwupdate ioctls (CONFIG_OMAP16XX_FWUPDATE, omap16xx_nand.c):
 * stages an NV20NUTX Slot A payload (64-byte header + LZ4-HC nuttx.bin)
 * in OMAP_FWU_BUF (0x11c00000, 2 MiB) and writes ONLY phys 0x18..0x26.
 */

#define FWU200IOC_RESET    _BIOC(0x90)
#define FWU200IOC_LOADRAM  _BIOC(0x91)
#define FWU200IOC_CHECK    _BIOC(0x92)
#define FWU200IOC_INSTALL  _BIOC(0x93)

#endif /* __BOARDS_ARM_OMAP16XX_NUVI200_INCLUDE_BOARD_H */
