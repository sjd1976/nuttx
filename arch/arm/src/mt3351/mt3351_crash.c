/****************************************************************************
 * arch/arm/src/mt3351/mt3351_crash.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Crash log of the nuvi 52 (record and /dev/crash: common/nuvi_crash.c).
 *
 * Crash: an assert/panic saves its record and resets the chip
 * (BOARD_RESET_ON_ASSERT=2); the monitor starts NuttX again.
 *
 * Hang: with interrupts off for 10 s the hardware watchdog resets the chip
 * (MT3351_WDT_KEEPALIVE) and nothing can be written before that.  But the
 * console log and the profiler's ring of sampled PCs survive the reset, so
 * the NEXT boot makes the record: a marker in uncached RAM says that NuttX
 * was running, and every regular reset removes it (up_systemreset()).  A
 * reset started from the PC through the monitor protocol looks the same.
 * A thread that spins with interrupts on is not caught here.
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/arch.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_crash.h"

#define RUN_MARK     ((volatile uint32_t *)0x11ef0500)  /* survives a reset */
#define RUN_MAGIC    0x534e5552u                        /* "RUNS" */

/* Console log once the USB class driver runs (common/musbdev.c) */

#define ULOG_HDR     ((volatile uint32_t *)CONFIG_MT3351_USBDEV_LOGADDR)
#define ULOG_TEXT    ((volatile char *)(CONFIG_MT3351_USBDEV_LOGADDR + 0x1100))
#define ULOG_SIZE    CONFIG_MT3351_USBDEV_LOGSIZE

/* Profiler ring (mt3351_timerisr.c): one (pc, pid) pair per tick */

#define PROF_HDR     ((volatile uint32_t *)0x11e00000)
#define PROF_ENT     ((volatile uint32_t *)0x11e00010)
#define PROF_MAGIC   0x464f5250u
#define PROF_N       65536u
#define PROF_SHOW    6

size_t nuvi_log_tail(FAR char *dst, size_t max)
{
  uint32_t head = ULOG_HDR[1];
  uint32_t n = head < max ? head : max;

  n = n > ULOG_SIZE ? ULOG_SIZE : n;
  for (uint32_t i = 0; i < n; i++)
    {
      dst[i] = ULOG_TEXT[(head - n + i) % ULOG_SIZE];
    }

  return n;
}

void nuvi_crash_prepare(void)
{
  /* The hardware watchdog stays on: if the record hangs, it resets us. */

  putreg32(0x1971, 0x80003008);                  /* a full 10 s from here */
}

void nuvi_crash_restart(void)
{
  up_systemreset();
  for (; ; );
}

/* A regular reset or a recorded crash follows. */

void mt3351_crash_clean(void)
{
  RUN_MARK[0] = 0;
}

/* First thing at boot, before the logs of the previous run are reset (MMU
 * and D-cache still off).
 */

void mt3351_crash_early(void)
{
  char head[400];
  uint32_t up = 0;
  int n;

  if (RUN_MARK[0] != RUN_MAGIC || RUN_MARK[1] != ~RUN_MAGIC)
    {
      return;
    }

  RUN_MARK[0] = 0;
  n = snprintf(head, sizeof(head),
               "restart without a shutdown: hang (watchdog) or reset from "
               "the PC");
  if (PROF_HDR[0] == PROF_MAGIC && PROF_HDR[1] == PROF_N)
    {
      uint32_t idx = PROF_HDR[2];

      up = idx / TICK_PER_SEC;
      n += snprintf(head + n, sizeof(head) - n, "; last ticks (pc/pid):");
      for (uint32_t i = idx < PROF_SHOW ? idx : PROF_SHOW; i > 0; i--)
        {
          uint32_t k = ((idx - i) & (PROF_N - 1)) * 2;

          n += snprintf(head + n, sizeof(head) - n, " %08lx/%lu",
                        (unsigned long)PROF_ENT[k],
                        (unsigned long)PROF_ENT[k + 1]);
        }
    }

  nuvi_crash_save(head, nuvi_log_tail, up);
}

/* Board late init, after /mnt/garmin is mounted and the USB log runs. */

int mt3351_crash_initialize(void)
{
  int ret = nuvi_crash_initialize();

  RUN_MARK[1] = ~RUN_MAGIC;
  RUN_MARK[0] = RUN_MAGIC;
  return ret;
}
