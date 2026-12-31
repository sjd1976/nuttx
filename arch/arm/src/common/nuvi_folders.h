/****************************************************************************
 * arch/arm/src/common/nuvi_folders.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_COMMON_NUVI_FOLDERS_H
#define __ARCH_ARM_SRC_COMMON_NUVI_FOLDERS_H

#include <nuttx/compiler.h>

/* Board bring-up: link /mnt/cfg to 'settings' and /mnt/media to 'media',
 * both mount points.  NULL = the board mounted a volume there itself.
 */

void nuvi_folders(FAR const char *settings, FAR const char *media);

#endif
