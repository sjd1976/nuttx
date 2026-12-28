/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_crash.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Crash log of the nuvi 350 and 200 (record and /dev/crash:
 * common/nuvi_crash.c).  An assert or panic saves its record and resets the
 * unit (BOARD_RESET_ON_ASSERT=2).  A hang ends in a watchdog reset, and the
 * next boot makes the record from the state noted at the last tick; a
 * regular reset or power-off leaves a cause there (chip.h).
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <nuttx/arch.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_crash.h"

#define LAST       ((volatile uint32_t *)OMAP_LASTTICK)
#define RUN_MARK   (LAST + 16)
#define RUN_MAGIC  0x534e5552u                   /* "RUNS" */

/* Console ring of omap16xx_usbcon.c */

#define LOG_HDR    ((volatile uint32_t *)OMAP_LOG_BASE)
#define LOG_TEXT   ((volatile char *)(OMAP_LOG_BASE + 0x100))
#define LOG_MAGIC  0x474f4c4eu
#define LOG_SIZE   0x40000u

size_t nuvi_log_tail(FAR char *dst, size_t max)
{
  uint32_t head = LOG_HDR[2];
  uint32_t n = head < max ? head : max;

  if (LOG_HDR[0] != LOG_MAGIC)
    {
      return 0;
    }

  n = n > LOG_SIZE ? LOG_SIZE : n;
  for (uint32_t i = 0; i < n; i++)
    {
      dst[i] = LOG_TEXT[(head - n + i) & (LOG_SIZE - 1)];
    }

  return n;
}

void nuvi_crash_prepare(void)
{
  omap16xx_wdog_start(10000);                    /* if the record hangs */
}

void nuvi_crash_restart(void)
{
  up_systemreset();
  for (; ; );
}

/* First thing at boot, before the console ring is reset */

void omap16xx_crash_early(void)
{
  char head[200];
  char name[9];

  if (RUN_MARK[0] != RUN_MAGIC || RUN_MARK[1] != ~RUN_MAGIC)
    {
      return;
    }

  RUN_MARK[0] = 0;
  if (LAST[5] != 0)
    {
      return;                                    /* on purpose, or recorded */
    }

  for (int i = 0; i < 8; i++)
    {
      char c = ((volatile char *)&LAST[6])[i];

      name[i] = c >= ' ' && c <= '~' ? c : '\0';
    }

  name[8] = '\0';
  snprintf(head, sizeof(head),
           "restart without a shutdown: hang (watchdog) or power; last tick "
           "in '%s' (pid %lu), pc %08lx lr %08lx sp %08lx",
           name, (unsigned long)LAST[4], (unsigned long)LAST[1],
           (unsigned long)LAST[2], (unsigned long)LAST[3]);
  nuvi_crash_save(head, nuvi_log_tail, LAST[0] / TICK_PER_SEC);
}

/* Board late init, after the card is mounted */

int omap16xx_crash_initialize(void)
{
  int ret = nuvi_crash_initialize();

  RUN_MARK[1] = ~RUN_MAGIC;
  RUN_MARK[0] = RUN_MAGIC;
  return ret;
}
