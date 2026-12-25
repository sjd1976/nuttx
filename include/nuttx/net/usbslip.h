/****************************************************************************
 * include/nuttx/net/usbslip.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_NET_USBSLIP_H
#define __INCLUDE_NUTTX_NET_USBSLIP_H

#include <stdbool.h>
#include <stdint.h>

#define USBNET_HOST_MAGIC 0xf5     /* never valid in UTF-8 text */

bool usbslip_rx(FAR const uint8_t *p, int n);
int  usbslip_tx(FAR uint8_t *p);
void usbslip_poll(void);
int  usbslip_initialize(void);

#endif
