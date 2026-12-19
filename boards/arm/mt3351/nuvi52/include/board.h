/* boards/arm/mt3351/nuvi52/include/board.h */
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

#ifndef __BOARDS_ARM_MT3351_NUVI52_INCLUDE_BOARD_H
#define __BOARDS_ARM_MT3351_NUVI52_INCLUDE_BOARD_H

/* Clocks (measured): 13 MHz crystal, CPU 468 MHz, bus 117 MHz. */

#define BOARD_CPU_FREQUENCY   468000000
#define BOARD_BUS_FREQUENCY   117000000

#ifndef __ASSEMBLY__
#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/* /dev/fwupdate (CONFIG_MT3351_FWUPDATE): self-update of region 0x0e.
 * write() appends an update file (.nvu) to a RAM buffer; read() returns a
 * one-line status text.  Update file = struct nvu_header_s + payload (the
 * region 0x0e image, e.g. baremetal/nuvi52/monitor/usbdebug.bin); all
 * little-endian, CRC32 = zlib/IEEE.
 */

#define FWUIOC_RESET    _BOARDIOC(0x40)  /* empty the buffer */
#define FWUIOC_CHECK    _BOARDIOC(0x41)  /* validate the buffered file */
#define FWUIOC_INSTALL  _BOARDIOC(0x42)  /* arg: FWU_REAL or FWU_TEST */

#define FWU_REAL        0                /* write region 0x0e (13824..) */
#define FWU_TEST        1                /* write the copy to 73824.., an
                                          * unused part of region 0x0e */

#define NVU_MAGIC       "NUVIUPD1"
#define NVU_HWID        1613

struct nvu_header_s
{
  char     magic[8];                     /* NVU_MAGIC */
  uint32_t header_size;                  /* 64 */
  uint32_t hwid;                         /* NVU_HWID */
  uint32_t payload_size;
  uint32_t payload_crc;
  char     version[32];                  /* NUL-terminated */
  uint32_t flags;                        /* 0 */
  uint32_t header_crc;                   /* over bytes 0..59 */
};
#endif /* __ASSEMBLY__ */

#endif /* __BOARDS_ARM_MT3351_NUVI52_INCLUDE_BOARD_H */
