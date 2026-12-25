/* arch/arm/include/mt3351/irq.h */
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

#ifndef __ARCH_ARM_INCLUDE_MT3351_IRQ_H
#define __ARCH_ARM_INCLUDE_MT3351_IRQ_H

/* MediaTek MT3351 CIRQ interrupt numbers (as used by the Garmin loader). */

#define MT3351_IRQ_LCDCLK     1   /* near LCD/clock code in the loader (unconfirmed) */
#define MT3351_IRQ_UART1      3   /* GPS UART (bring-up notes) */
#define MT3351_IRQ_USB        8   /* Mentor MUSB @0x80100000 */
#define MT3351_IRQ_RTC       10   /* probably RTC */
#define MT3351_IRQ_GPT       39   /* GPT timer (ch1 = system tick) */
#define MT3351_IRQ_TOUCH     47   /* probably touch/AUXADC */

#define NR_IRQS              64

#endif /* __ARCH_ARM_INCLUDE_MT3351_IRQ_H */
