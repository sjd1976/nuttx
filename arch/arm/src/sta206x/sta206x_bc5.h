/****************************************************************************
 * arch/arm/src/sta206x/sta206x_bc5.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_STA206X_STA206X_BC5_H
#define __ARCH_ARM_SRC_STA206X_STA206X_BC5_H

#include <stdbool.h>
#include <stdint.h>

int  sta206x_bc5_initialize(void);
bool sta206x_bc5_ready(void);
int  sta206x_bc5_bccmd(uint16_t type, uint16_t varid, uint16_t *w, int nw);
int  sta206x_bc5_ps_get(uint16_t key, uint16_t *val);
int  sta206x_bc5_vm(const uint8_t *m, int len, uint16_t want);

#endif
