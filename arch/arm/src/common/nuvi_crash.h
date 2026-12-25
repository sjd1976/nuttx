/****************************************************************************
 * arch/arm/src/common/nuvi_crash.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_COMMON_NUVI_CRASH_H
#define __ARCH_ARM_SRC_COMMON_NUVI_CRASH_H

#include <nuttx/config.h>
#include <stddef.h>
#include <stdint.h>

/* chip.h: NUVI_CRASH_BASE, NUVI_CRASH_SIZE and, if a runaway thread is
 * caught by the watchdog, NUVI_CRASH_TASKHANG.
 */

typedef CODE size_t (*nuvi_logtail_t)(FAR char *dst, size_t max);

/* Provided by the chip: the last bytes of the console output (any context),
 * what to stop before a crash record is written, and the restart after it
 * (any context, no return).
 */

size_t nuvi_log_tail(FAR char *dst, size_t max);
void nuvi_crash_prepare(void);
void nuvi_crash_restart(void) noreturn_function;

void nuvi_crash_save(FAR const char *head, nuvi_logtail_t tail,
                     uint32_t uptime_s);
void nuvi_crash_record(FAR const char *head);
int nuvi_crash_initialize(void);

#endif /* __ARCH_ARM_SRC_COMMON_NUVI_CRASH_H */
