/* arch/arm/src/mt3351/mt3351_fbdbg.c */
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

#include <nuttx/config.h>
#include <stdint.h>
#include "arm_internal.h"
#include "chip.h"

/* Paint square 'step' (0..15) along the top edge of layer 0. Works without any
 * driver: the boot block already set up the LCD to scan out MT3351_FB_BASE.
 */

void mt3351_fbdbg(int step, unsigned int rgb565)
{
#ifdef CONFIG_MT3351_FBDBG
  /* Also record every step in RAM that survives a watchdog reset
   * (0x11f01080: u16 colour per step 0..31; 0x11f010c0: u32 sequence of
   * the last 16 steps as (counter << 8 | step)).
   */

  volatile uint16_t *rec = (volatile uint16_t *)0x11f01080;
  volatile uint32_t *seq = (volatile uint32_t *)0x11f010c0;
  static uint32_t nseq;

  if (step != 8 && step != 12 && step != 13)    /* skip the periodic ones */
    {
      if (step < 32)
        {
          rec[step] = (uint16_t)rgb565;
        }

      seq[nseq & 15] = (nseq << 8) | (uint32_t)step;
      nseq++;
    }

  if (step >= 32)
    {
      return;                                    /* checkpoint only */
    }

  volatile uint16_t *fb = (volatile uint16_t *)MT3351_FB_BASE;
  int x0 = 4 + (step & 15) * 29;
  int y0 = 4 + (step >> 4) * 24;               /* steps 16..31: 2nd row */
  int x;
  int y;

  for (y = y0; y < y0 + 20; y++)
    {
      for (x = x0; x < x0 + 24; x++)
        {
          fb[y * MT3351_FB_WIDTH + x] = (uint16_t)rgb565;
        }
    }
#endif
}
