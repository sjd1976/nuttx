/****************************************************************************
 * arch/arm/src/sta206x/sta206x_crash.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Automatic recovery from crashes and hangs (2026-12-18).
 *
 * Crash: an assert/panic (BOARD_RESET_ON_ASSERT=2, so also asserts in
 * application threads) prints its dump to the console ring as usual;
 * board_crashdump() then copies the tail of that ring into a crash record at
 * STA_CRASH_BASE (common/nuvi_crash.c), and the reset
 * path (board_reset(10) -> sta206x_panic_boot) boots the installed region
 * 0x0e image from flash like "reboot 9" - polled, without locks.  If that
 * fails it falls back to the warm restart into m5.
 *
 * Hang: the SP805 in INTERRUPT-ONLY mode (never RESEN: a hardware reset ends
 * in the loader's sleep path), routed to FIQ.  A high-priority kthread
 * clears it every second; after WDOG_SECS without that (IRQs off for good,
 * a runaway high-priority thread or interrupt storm) the FIQ handler writes
 * a "watchdog" record and does the same flash boot.  Threads run with FIQ
 * unmasked (chip.h ARM_THREADS_FIQ_ENABLED; IDLE clears F itself).
 *
 * Next boot: sta206x_crash_initialize() (board late init, after /mnt/garmin
 * is mounted) appends a new record to /mnt/garmin/crash.txt once and
 * registers /dev/crash: read = the last record, write "assert" / "hang" /
 * "taskhang" = test triggers, "clear" = forget the record.
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/board.h>
#include <nuttx/kthread.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/fs/fs.h>
#include <nuttx/notifier.h>
#include <nuttx/panic_notifier.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_crash.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define WDOG_SECS       8
#define WDOG_HZ         32768u
#define WDOG_PRIO       250

/****************************************************************************
 * Private Data
 ****************************************************************************/

static int g_wdt_line = -1;
static volatile bool g_wdt_on;
static volatile bool g_wdt_hold;
uint32_t g_fiq_stack[512] aligned_data(8) used_data;  /* FIQ handler stack */

static void hex32(char *d, uint32_t v)
{
  for (int i = 0; i < 8; i++)
    {
      d[i] = "0123456789abcdef"[(v >> (28 - 4 * i)) & 15];
    }
}

/****************************************************************************
 * Flash boot from panic / FIQ context
 ****************************************************************************/

void sta206x_panic_boot(void)
{
#ifdef CONFIG_STA206X_FWUPDATE
  int sta206x_mnand_readboot_panic(FAR uint32_t **image);
  void sta206x_boot_image(FAR const uint32_t *img, uint32_t len);
  FAR uint32_t *img;
  int len;
#endif

  up_irq_save();
  sta206x_wdog_disable();
  up_puts("\n[crash] restarting from flash\n");

#ifdef CONFIG_STA206X_FWUPDATE
  len = sta206x_mnand_readboot_panic(&img);
  if (len > 0)
    {
      sta206x_boot_image(img, (uint32_t)len);
    }

  up_puts("[crash] flash image not usable: warm restart into m5\n");
#endif

  up_systemreset();
  for (; ; );
}

/****************************************************************************
 * Hang watchdog (SP805 -> FIQ)
 ****************************************************************************/

static void wdt_write(uint32_t reg, uint32_t val)
{
  putreg32(STA_WDT_UNLOCK_KEY, STA_WDT_LOCK);
  putreg32(val, reg);
  putreg32(0, STA_WDT_LOCK);
}

void sta206x_wdog_disable(void)
{
  g_wdt_on = false;
  wdt_write(STA_WDT_CTRL, 0);
  wdt_write(STA_WDT_INTCLR, 0);
}

void nuvi_crash_prepare(void)
{
  sta206x_wdog_disable();
}

void nuvi_crash_restart(void)
{
  sta206x_panic_boot();
}

static void wdt_kick(void)
{
  if (g_wdt_on && !g_wdt_hold)
    {
      wdt_write(STA_WDT_INTCLR, 0);              /* clear + reload */
    }
}

/* hold = true: stop the count (long, legitimate IRQ-off work). */

void sta206x_wdog_hold(bool hold)
{
  if (!g_wdt_on)
    {
      return;
    }

  g_wdt_hold = hold;
  wdt_write(STA_WDT_INTCLR, 0);
  wdt_write(STA_WDT_CTRL, hold ? 0 : 1);
}

/* Called by the FIQ entry below: FIQ mode, IRQ+FIQ masked.  No return. */

void sta206x_wdog_fiq(uint32_t pc, uint32_t spsr) noreturn_function;
void sta206x_wdog_fiq(uint32_t pc, uint32_t spsr)
{
  static const char p1[] = "watchdog: system hung (no kick for 8 s), pc ";
  static const char p2[] = " cpsr ";
  static const char p3[] = ", task ";
  char buf[160];
  FAR struct tcb_s *rtcb = nxsched_self();
  size_t n = 0;

  sta206x_wdog_disable();
  memcpy(buf + n, p1, sizeof(p1) - 1);
  n += sizeof(p1) - 1;
  hex32(buf + n, pc);
  n += 8;
  memcpy(buf + n, p2, sizeof(p2) - 1);
  n += sizeof(p2) - 1;
  hex32(buf + n, spsr);
  n += 8;
  memcpy(buf + n, p3, sizeof(p3) - 1);
  n += sizeof(p3) - 1;
#if CONFIG_TASK_NAME_SIZE > 0
  if (rtcb != NULL)
    {
      size_t m = strnlen(rtcb->name, 30);
      memcpy(buf + n, rtcb->name, m);
      n += m;
    }
#endif

  buf[n] = '\0';
  up_puts("\n");
  up_puts(buf);
  nuvi_crash_record(buf);
  sta206x_panic_boot();
}

/* FIQ vector target (patched into the vector table's FIQ literal). */

void sta206x_wdog_fiqvec(void) naked_function;
void sta206x_wdog_fiqvec(void)
{
  __asm__ __volatile__(
    "sub   r0, lr, #4\n\t"                       /* interrupted pc */
    "mrs   r1, spsr\n\t"
    "ldr   sp, 1f\n\t"
    "bl    sta206x_wdog_fiq\n\t"
    "2: b  2b\n\t"
    "1: .word g_fiq_stack + 2048\n\t");
}

static int wdog_thread(int argc, FAR char *argv[])
{
  for (; ; )
    {
      wdt_kick();
      nxsig_usleep(1000 * 1000);
    }

  return 0;
}

/* Which VIC line is the SP805?  Fire it once (INTEN only, tiny load) and
 * see which raw VIC input follows it.
 */

static int wdog_find_line(void)
{
  uint32_t b0[2];
  uint32_t b1[2];
  uint32_t b2[2];
  uint32_t t0;
  irqstate_t flags = up_irq_save();
  int line = -1;

  sta206x_wdog_disable();
  for (int b = 0; b < 2; b++)
    {
      b0[b] = getreg32(STA_VIC_RAWINTR(b));
    }

  wdt_write(STA_WDT_LOAD, 4);
  wdt_write(STA_WDT_INTCLR, 0);
  wdt_write(STA_WDT_CTRL, 1);
  t0 = getreg32(STA_FREERUN);
  while ((getreg32(STA_WDT_RIS) & 1) == 0 &&
         t0 - getreg32(STA_FREERUN) < STA_MTU_HZ / 100)
    {
    }

  for (int b = 0; b < 2; b++)
    {
      b1[b] = getreg32(STA_VIC_RAWINTR(b));
    }

  sta206x_wdog_disable();
  for (int b = 0; b < 2; b++)
    {
      b2[b] = getreg32(STA_VIC_RAWINTR(b));
    }

  up_irq_restore(flags);

  for (int b = 0; b < 2 && line < 0; b++)
    {
      uint32_t m = b1[b] & ~b0[b] & ~b2[b];

      for (int i = 0; i < 32; i++)
        {
          if (m & (1u << i))
            {
              line = 32 * b + i;
              break;
            }
        }
    }

  syslog(LOG_INFO, "wdog: SP805 -> VIC line %d (raw %08lx/%08lx -> "
         "%08lx/%08lx -> %08lx/%08lx)\n", line,
         (unsigned long)b0[0], (unsigned long)b0[1],
         (unsigned long)b1[0], (unsigned long)b1[1],
         (unsigned long)b2[0], (unsigned long)b2[1]);
  return line;
}

static int wdog_panic_cb(FAR struct notifier_block *nb, unsigned long action,
                         FAR void *data)
{
  sta206x_wdog_disable();                        /* the dump may take time */
  return 0;
}

static struct notifier_block g_wdog_panic_nb =
{
  .notifier_call = wdog_panic_cb,
};

static int wdog_start(void)
{
  extern uint32_t _vector_start[];
  extern uint32_t _vector_end[];
  extern void arm_vectorfiq(void);
  volatile uint32_t *v = (volatile uint32_t *)0;
  uint32_t nw = _vector_end - _vector_start;
  uint32_t zero = 0;
  bool patched = false;
  irqstate_t flags;
  int b;

  g_wdt_line = wdog_find_line();
  if (g_wdt_line < 0)
    {
      return -ENODEV;
    }

  /* Point the FIQ literal of the vector table at 0 to our entry. */

  __asm__ __volatile__("" : "+r"(zero));
  v = (volatile uint32_t *)zero;
  for (uint32_t i = 8; i < nw; i++)
    {
      if (v[i] == (uint32_t)(uintptr_t)arm_vectorfiq)
        {
          v[i] = (uint32_t)(uintptr_t)sta206x_wdog_fiqvec;
          patched = true;
          break;
        }
    }

  if (!patched)
    {
      syslog(LOG_ERR, "wdog: FIQ vector literal not found\n");
      return -ENOENT;
    }

  up_flush_dcache_all();
  up_invalidate_icache_all();

  panic_notifier_chain_register(&g_wdog_panic_nb);

  flags = up_irq_save();
  b = g_wdt_line / 32;
  modifyreg32(STA_VIC_INTSELECT(b), 0, 1u << (g_wdt_line & 31));  /* FIQ */
  putreg32(1u << (g_wdt_line & 31), STA_VIC_INTENABLE(b));
  wdt_write(STA_WDT_LOAD, WDOG_SECS * WDOG_HZ);
  wdt_write(STA_WDT_INTCLR, 0);
  wdt_write(STA_WDT_CTRL, 1);                     /* INTEN only, no RESEN */
  g_wdt_on = true;
  up_irq_restore(flags);

  /* This thread too (FIQ unmasked from here on in this context). */

  __asm__ __volatile__("mrs r0, cpsr\n\tbic r0, r0, #0x40\n\t"
                       "msr cpsr_c, r0" ::: "r0");

  kthread_create("wdog", WDOG_PRIO, 1024, wdog_thread, NULL);
  syslog(LOG_INFO, "wdog: armed, %d s, FIQ line %d\n", WDOG_SECS,
         g_wdt_line);
  return OK;
}

/* Board late init, after /mnt/garmin is mounted. */

int sta206x_crash_initialize(void)
{
  nuvi_crash_initialize();
  return wdog_start();
}
