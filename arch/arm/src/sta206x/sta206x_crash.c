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
 * STA_CRASH_BASE (uncached RAM that survives the restart), and the reset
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

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CRASH_MAGIC     0x48535243u              /* "CRSH" */
#define CRASH_LOGGED    0x00000001u              /* already in crash.txt */
#define CRASH_FILE      "/mnt/garmin/crash.txt"

#define WDOG_SECS       8
#define WDOG_HZ         32768u
#define WDOG_PRIO       250

struct crash_hdr_s
{
  uint32_t magic;
  uint32_t len;                                  /* text bytes */
  uint32_t crc;                                  /* of text */
  uint32_t seq;
  uint32_t flags;
  uint32_t uptime_s;                             /* at the crash */
  uint32_t resv[2];
};

#define CRASH_HDR       ((volatile struct crash_hdr_s *)STA_CRASH_BASE)
#define CRASH_TEXT      ((char *)(STA_CRASH_BASE + sizeof(struct crash_hdr_s)))
#define CRASH_TEXTMAX   (STA_CRASH_SIZE - sizeof(struct crash_hdr_s) - 1)
#define CRASH_HEADMAX   512

/****************************************************************************
 * Private Data
 ****************************************************************************/

static int g_wdt_line = -1;
static volatile bool g_wdt_on;
static volatile bool g_wdt_hold;
uint32_t g_fiq_stack[512] aligned_data(8) used_data;  /* FIQ handler stack */
static bool g_recorded;                          /* crash text saved */

/****************************************************************************
 * Crash record
 ****************************************************************************/

static uint32_t crc32_buf(const char *p, size_t n)
{
  uint32_t c = 0xffffffffu;

  while (n--)
    {
      c ^= (uint8_t)*p++;
      for (int k = 0; k < 8; k++)
        {
          c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
        }
    }

  return ~c;
}

static bool crash_valid(void)
{
  volatile struct crash_hdr_s *h = CRASH_HDR;

  return h->magic == CRASH_MAGIC && h->len <= CRASH_TEXTMAX &&
         h->crc == crc32_buf(CRASH_TEXT, h->len);
}

/* Save head + the tail of the console ring (which already holds the
 * assert dump).  Callable from panic and FIQ context.
 */

void sta206x_crash_record(const char *head)
{
  volatile struct crash_hdr_s *h = CRASH_HDR;
  uint32_t seq = crash_valid() ? h->seq + 1 : 1;
  size_t n = strnlen(head, CRASH_HEADMAX);
  size_t t;

  if (g_recorded)
    {
      return;                                    /* keep the first one */
    }

  g_recorded = true;
  h->magic = 0;
  memcpy(CRASH_TEXT, head, n);
  memcpy(CRASH_TEXT + n, "\n--- console before it ---\n", 27);
  n += 27;
  t = sta206x_log_tail(CRASH_TEXT + n, CRASH_TEXTMAX - n);
  n += t;
  CRASH_TEXT[n] = '\0';

  h->len      = n;
  h->crc      = crc32_buf(CRASH_TEXT, n);
  h->seq      = seq;
  h->flags    = 0;
  h->uptime_s = (uint32_t)(TICK2MSEC(clock_systime_ticks()) / 1000);
  h->magic    = CRASH_MAGIC;
}

static void hex32(char *d, uint32_t v)
{
  for (int i = 0; i < 8; i++)
    {
      d[i] = "0123456789abcdef"[(v >> (28 - 4 * i)) & 15];
    }
}

#ifdef CONFIG_BOARD_CRASHDUMP_CUSTOM
void board_crashdump(uintptr_t sp, FAR struct tcb_s *tcb,
                     FAR const char *filename, int lineno,
                     FAR const char *msg, FAR void *regs)
{
  char head[CRASH_HEADMAX];
  FAR uint32_t *r = regs;

  sta206x_wdog_disable();
  snprintf(head, sizeof(head),
           "crash: %s at %s:%d, task '%s' (pid %d), pc %08lx lr %08lx "
           "sp %08lx cpsr %08lx",
           msg ? msg : "assert", filename ? filename : "?", lineno,
#if CONFIG_TASK_NAME_SIZE > 0
           tcb ? tcb->name : "?",
#else
           "?",
#endif
           tcb ? tcb->pid : -1,
           r ? (unsigned long)r[REG_PC] : 0ul,
           r ? (unsigned long)r[REG_LR] : 0ul,
           r ? (unsigned long)r[REG_SP] : (unsigned long)sp,
           r ? (unsigned long)r[REG_CPSR] : 0ul);
  sta206x_crash_record(head);
}
#endif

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
  sta206x_crash_record(buf);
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

/****************************************************************************
 * /dev/crash
 ****************************************************************************/

static ssize_t crash_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  volatile struct crash_hdr_s *h = CRASH_HDR;
  off_t pos = filep->f_pos;
  char line[96];
  size_t hl;
  size_t n;

  if (!crash_valid())
    {
      static const char none[] = "no crash recorded\n";
      if (pos >= (off_t)sizeof(none) - 1)
        {
          return 0;
        }

      n = MIN(len, sizeof(none) - 1 - pos);
      memcpy(buf, none + pos, n);
      filep->f_pos += n;
      return n;
    }

  hl = snprintf(line, sizeof(line), "crash #%lu, %lu s after boot:\n",
                (unsigned long)h->seq, (unsigned long)h->uptime_s);
  if (pos < (off_t)hl)
    {
      n = MIN(len, hl - pos);
      memcpy(buf, line + pos, n);
      filep->f_pos += n;
      return n;
    }

  pos -= hl;
  if (pos >= (off_t)h->len)
    {
      return 0;
    }

  n = MIN(len, h->len - pos);
  memcpy(buf, CRASH_TEXT + pos, n);
  filep->f_pos += n;
  return n;
}

static void taskhang(void)
{
  for (; ; )
    {
    }
}

static ssize_t crash_write(FAR struct file *filep, FAR const char *buf,
                           size_t len)
{
  if (len >= 5 && strncmp(buf, "clear", 5) == 0)
    {
      CRASH_HDR->magic = 0;
      return len;
    }

  if (len >= 6 && strncmp(buf, "assert", 6) == 0)
    {
      PANIC();                                   /* test: crash */
    }

  if (len >= 8 && strncmp(buf, "taskhang", 8) == 0)
    {
      /* test: a thread above the kicker spins with IRQs on */

      struct sched_param sp;
      sp.sched_priority = 255;
      nxsched_set_param(0, &sp);
      taskhang();
    }

  if (len >= 4 && strncmp(buf, "hang", 4) == 0)
    {
      up_irq_save();                             /* test: IRQ-off hang */
      taskhang();
    }

  return -EINVAL;
}

static const struct file_operations g_crash_fops =
{
  .read  = crash_read,
  .write = crash_write,
};

/* Board late init, after /mnt/garmin is mounted. */

int sta206x_crash_initialize(void)
{
  volatile struct crash_hdr_s *h = CRASH_HDR;

  if (crash_valid() && !(h->flags & CRASH_LOGGED))
    {
      int fd = open(CRASH_FILE, O_WRONLY | O_CREAT | O_APPEND, 0666);

      syslog(LOG_WARNING, "crash #%lu found from the previous run "
             "(see /dev/crash)\n", (unsigned long)h->seq);
      if (fd >= 0)
        {
          char line[128];
          struct timespec ts;
          int n;

          clock_gettime(CLOCK_REALTIME, &ts);
          n = snprintf(line, sizeof(line),
                       "\n=== crash #%lu, %lu s after boot; logged at "
                       "boot, clock %lld%s ===\n",
                       (unsigned long)h->seq, (unsigned long)h->uptime_s,
                       (long long)ts.tv_sec,
                       ts.tv_sec < 1577836800 ? " (not set)" : " (unix)");
          write(fd, line, n);
          write(fd, CRASH_TEXT, h->len);
          write(fd, "\n", 1);
          fsync(fd);
          close(fd);
          h->flags |= CRASH_LOGGED;
          h->crc = crc32_buf(CRASH_TEXT, h->len);  /* text unchanged */
        }
    }

  register_driver("/dev/crash", &g_crash_fops, 0666, NULL);
  return wdog_start();
}
