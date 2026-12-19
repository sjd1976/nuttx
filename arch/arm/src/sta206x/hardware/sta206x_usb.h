/****************************************************************************
 * arch/arm/src/sta206x/hardware/sta206x_usb.h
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

#ifndef __ARCH_ARM_SRC_STA206X_HARDWARE_STA206X_USB_H
#define __ARCH_ARM_SRC_STA206X_HARDWARE_STA206X_USB_H

/* Mentor Graphics MUSBHDRC device controller at 0x10200000 (STA_USB_BASE).
 * The common register block 0x00-0x7f has the standard MUSB layout
 * (identical to arch/risc-v/src/mpfs/hardware/mpfs_usb.h).  Vendor extras
 * beyond the standard block (if any) are NOT used.
 */

#include "chip.h"

/* Common registers (offsets) ***********************************************/

#define MUSB_FADDR          0x00   /* u8  function address */
#define MUSB_POWER          0x01   /* u8  */
#define MUSB_INTRTX         0x02   /* u16 TX/EP0 interrupt flags (read-to-clear) */
#define MUSB_INTRRX         0x04   /* u16 RX interrupt flags (read-to-clear) */
#define MUSB_INTRTXE        0x06   /* u16 */
#define MUSB_INTRRXE        0x08   /* u16 */
#define MUSB_INTRUSB        0x0a   /* u8  bus interrupt flags (read-to-clear) */
#define MUSB_INTRUSBE       0x0b   /* u8  */
#define MUSB_FRAME          0x0c   /* u16 */
#define MUSB_INDEX          0x0e   /* u8  selects the indexed CSR window */
#define MUSB_TESTMODE       0x0f   /* u8  */

/* Indexed endpoint CSR window (selected by MUSB_INDEX), +0x10..+0x1f.  The
 * same layout is repeated per endpoint in the optional "flat" window at
 * +0x100 + 0x10 * ep (not known to exist on the STA206X).
 */

#define MUSB_INDEXED_BASE   0x10
#define MUSB_FLAT_BASE      0x100
#define MUSB_FLAT_STRIDE    0x10

#define MUSB_EP_TXMAXP      0x00   /* u16 */
#define MUSB_EP_CSR0        0x02   /* u16 (EP0) */
#define MUSB_EP_TXCSR       0x02   /* u16 (EP1..) */
#define MUSB_EP_RXMAXP      0x04   /* u16 */
#define MUSB_EP_RXCSR       0x06   /* u16 */
#define MUSB_EP_COUNT0      0x08   /* u16 (EP0) */
#define MUSB_EP_RXCOUNT     0x08   /* u16 (EP1..) */

#define MUSB_FIFO(ep)       (0x20 + 4 * (ep))

#define MUSB_DEVCTL         0x60   /* u8  */
#define MUSB_TXFIFOSZ       0x62   /* u8  indexed */
#define MUSB_RXFIFOSZ       0x63   /* u8  indexed */
#define MUSB_TXFIFOADD      0x64   /* u16 indexed, units of 8 bytes */
#define MUSB_RXFIFOADD      0x66   /* u16 indexed, units of 8 bytes */
#define MUSB_HWVERS         0x6c   /* u16 */
#define MUSB_EPINFO         0x78   /* u8  7:4 RX eps, 3:0 TX eps */
#define MUSB_RAMINFO        0x79   /* u8  3:0 RAM address bits */

/* POWER */

#define MUSB_POWER_ENSUSPEND   0x01
#define MUSB_POWER_SUSPENDM    0x02
#define MUSB_POWER_RESUME      0x04
#define MUSB_POWER_RESET       0x08
#define MUSB_POWER_HSMODE      0x10
#define MUSB_POWER_HSENAB      0x20
#define MUSB_POWER_SOFTCONN    0x40
#define MUSB_POWER_ISOUPDATE   0x80

/* INTRUSB / INTRUSBE */

#define MUSB_INTR_SUSPEND      0x01
#define MUSB_INTR_RESUME       0x02
#define MUSB_INTR_RESET        0x04
#define MUSB_INTR_SOF          0x08
#define MUSB_INTR_CONNECT      0x10
#define MUSB_INTR_DISCONNECT   0x20
#define MUSB_INTR_SESSREQ      0x40
#define MUSB_INTR_VBUSERROR    0x80

/* CSR0 (peripheral mode) */

#define MUSB_CSR0_RXPKTRDY     0x0001
#define MUSB_CSR0_TXPKTRDY     0x0002
#define MUSB_CSR0_SENTSTALL    0x0004
#define MUSB_CSR0_DATAEND      0x0008
#define MUSB_CSR0_SETUPEND     0x0010
#define MUSB_CSR0_SENDSTALL    0x0020
#define MUSB_CSR0_SVDRXPKTRDY  0x0040
#define MUSB_CSR0_SVDSETUPEND  0x0080
#define MUSB_CSR0_FLUSHFIFO    0x0100

/* TXCSR (peripheral mode) */

#define MUSB_TXCSR_TXPKTRDY    0x0001
#define MUSB_TXCSR_FIFONOTEMPTY 0x0002
#define MUSB_TXCSR_UNDERRUN    0x0004
#define MUSB_TXCSR_FLUSHFIFO   0x0008
#define MUSB_TXCSR_SENDSTALL   0x0010
#define MUSB_TXCSR_SENTSTALL   0x0020
#define MUSB_TXCSR_CLRDATATOG  0x0040
#define MUSB_TXCSR_INCOMPTX    0x0080
#define MUSB_TXCSR_DMAMODE     0x0400
#define MUSB_TXCSR_FRCDATATOG  0x0800
#define MUSB_TXCSR_DMAENAB     0x1000
#define MUSB_TXCSR_MODE        0x2000
#define MUSB_TXCSR_ISO         0x4000
#define MUSB_TXCSR_AUTOSET     0x8000

/* Bits that are cleared by writing 0: always write them as 1 in a
 * read-modify-write unless they are meant to be cleared (as Linux musb).
 */

#define MUSB_TXCSR_WZC_BITS    (MUSB_TXCSR_INCOMPTX | MUSB_TXCSR_SENTSTALL | \
                                MUSB_TXCSR_UNDERRUN | MUSB_TXCSR_FIFONOTEMPTY)

/* RXCSR (peripheral mode) */

#define MUSB_RXCSR_RXPKTRDY    0x0001
#define MUSB_RXCSR_FIFOFULL    0x0002
#define MUSB_RXCSR_OVERRUN     0x0004
#define MUSB_RXCSR_DATAERROR   0x0008
#define MUSB_RXCSR_FLUSHFIFO   0x0010
#define MUSB_RXCSR_SENDSTALL   0x0020
#define MUSB_RXCSR_SENTSTALL   0x0040
#define MUSB_RXCSR_CLRDATATOG  0x0080
#define MUSB_RXCSR_INCOMPRX    0x0100
#define MUSB_RXCSR_DMAMODE     0x0800
#define MUSB_RXCSR_DISNYET     0x1000
#define MUSB_RXCSR_DMAENAB     0x2000
#define MUSB_RXCSR_ISO         0x4000
#define MUSB_RXCSR_AUTOCLEAR   0x8000

#define MUSB_RXCSR_WZC_BITS    (MUSB_RXCSR_SENTSTALL | MUSB_RXCSR_OVERRUN | \
                                MUSB_RXCSR_RXPKTRDY | MUSB_RXCSR_INCOMPRX)

/* TXFIFOSZ / RXFIFOSZ */

#define MUSB_FIFOSZ_DPB        0x10   /* double packet buffering (unused) */
#define MUSB_FIFOSZ_SZ(n)      ((n) & 0x0f)  /* size = 8 << n */

#endif /* __ARCH_ARM_SRC_STA206X_HARDWARE_STA206X_USB_H */
