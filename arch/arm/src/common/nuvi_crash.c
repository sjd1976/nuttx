/****************************************************************************
 * arch/arm/src/common/nuvi_crash.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Crash record, shared by the nuvi 52 and the nuvi 1390.
 *
 * An assert/panic prints its dump to the console log as usual;
 * board_crashdump() then copies the tail of that log into a record at
 * NUVI_CRASH_BASE: uncached RAM that survives the restart.  The next boot
 * (nuvi_crash_initialize(), after /mnt/garmin is mounted) appends a new
 * record to /mnt/garmin/crash.txt once and registers /dev/crash: read = the
 * last record, write "assert" / "hang" (and "taskhang" where the watchdog
 * catches it) = test triggers, "clear" = forget the record.
 *
 * "alive N": the calling task promises to write this again within N s (0 =
 * promise over).  If it does not, although it still exists, it is stuck: a
 * record with its state is written and the unit restarts.  The launcher
 * uses it; the hang watchdogs only see a stuck system, not a stuck task.
 *
 * How the unit restarts and how hangs are caught is up to the chip:
 * sta206x_crash.c, mt3351_crash.c.
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/wdog.h>
#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_crash.h"

/* The record is written from the init thread.  Opening a file takes about
 * 2.3 KB of stack with long names; an overflow here restarts the unit at
 * every boot.
 */

#if defined(CONFIG_FAT_LFN) && CONFIG_FAT_MAXFNAME > 64 && \
    (CONFIG_BOARD_INITTHREAD_STACKSIZE < 4096 || \
     CONFIG_DEFAULT_TASK_STACKSIZE < 4096)
#  error "stacks too small for long file names (see launcher.config)"
#endif

#define CRASH_MAGIC     0x48535243u              /* "CRSH" */
#define CRASH_LOGGED    0x00000001u              /* already in crash.txt */
#ifdef NUVI_CRASH_FILE
#  define CRASH_FILE    NUVI_CRASH_FILE
#else
#  define CRASH_FILE    "/mnt/garmin/crash.txt"
#endif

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

#define CRASH_HDR       ((volatile struct crash_hdr_s *)NUVI_CRASH_BASE)
#define CRASH_TEXT      ((char *)(NUVI_CRASH_BASE + sizeof(struct crash_hdr_s)))
#define CRASH_TEXTMAX   (NUVI_CRASH_SIZE - sizeof(struct crash_hdr_s) - 1)
#define CRASH_HEADMAX   512

static bool g_recorded;                          /* crash text saved */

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

/* Write head + the tail of the previous console output as a new record. */

void nuvi_crash_save(FAR const char *head, nuvi_logtail_t tail,
                     uint32_t uptime_s)
{
  volatile struct crash_hdr_s *h = CRASH_HDR;
  uint32_t seq = crash_valid() ? h->seq + 1 : 1;
  size_t n = strnlen(head, CRASH_HEADMAX);

  h->magic = 0;
  memcpy(CRASH_TEXT, head, n);
  memcpy(CRASH_TEXT + n, "\n--- console before it ---\n", 27);
  n += 27;
  n += tail(CRASH_TEXT + n, CRASH_TEXTMAX - n);
  CRASH_TEXT[n] = '\0';

  h->len      = n;
  h->crc      = crc32_buf(CRASH_TEXT, n);
  h->seq      = seq;
  h->flags    = 0;
  h->uptime_s = uptime_s;
  h->magic    = CRASH_MAGIC;
}

/* From an assert/panic or the hang watchdog (the console ring already holds
 * the dump).  Callable from panic and FIQ context.
 */

void nuvi_crash_record(FAR const char *head)
{
  if (g_recorded)
    {
      return;                                    /* keep the first one */
    }

  g_recorded = true;
  nuvi_crash_save(head, nuvi_log_tail,
                  (uint32_t)(TICK2MSEC(clock_systime_ticks()) / 1000));
}

#ifdef CONFIG_BOARD_CRASHDUMP_CUSTOM
void board_crashdump(uintptr_t sp, FAR struct tcb_s *tcb,
                     FAR const char *filename, int lineno,
                     FAR const char *msg, FAR void *regs)
{
  char head[CRASH_HEADMAX];
  FAR uint32_t *r = regs;

  nuvi_crash_prepare();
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
  nuvi_crash_record(head);
}
#endif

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

/* The "alive" promise */

extern volatile bool g_nuvi_fwu_busy weak_data; /* nuvi_fwupdate.c */

#define ALIVE_MAX_S  3600

static struct wdog_s g_alive_wd;
static pid_t g_alive_pid;
static int g_alive_s;

static void alive_expired(wdparm_t arg)          /* tick interrupt */
{
  FAR struct tcb_s *tcb = nxsched_get_tcb(g_alive_pid);
  char head[CRASH_HEADMAX];
  size_t n;

  if (tcb == NULL)
    {
      return;                                    /* it ended: not stuck */
    }

  /* Never in the middle of a self-update: look again in a minute. */

  if (&g_nuvi_fwu_busy != NULL && g_nuvi_fwu_busy)
    {
      wd_start(&g_alive_wd, SEC2TICK(60), alive_expired, 0);
      return;
    }

  n = snprintf(head, sizeof(head),
               "stuck: task '%s' (pid %d) gave no sign of life for %d s, "
               "state %d, pc %08lx lr %08lx sp %08lx",
#if CONFIG_TASK_NAME_SIZE > 0
               tcb->name,
#else
               "?",
#endif
               (int)tcb->pid, g_alive_s, (int)tcb->task_state,
               tcb->xcp.regs ? (unsigned long)tcb->xcp.regs[REG_PC] : 0ul,
               tcb->xcp.regs ? (unsigned long)tcb->xcp.regs[REG_LR] : 0ul,
               tcb->xcp.regs ? (unsigned long)tcb->xcp.regs[REG_SP] : 0ul);

  if (tcb->task_state == TSTATE_WAIT_SEM && tcb->waitobj != NULL)
    {
      FAR sem_t *sem = tcb->waitobj;

      n += snprintf(head + n, sizeof(head) - n, ", waits for %s %08lx",
                    NXSEM_IS_MUTEX(sem) ? "mutex" : "semaphore",
                    (unsigned long)(uintptr_t)sem);
      if (NXSEM_IS_MUTEX(sem) && NXSEM_MACQUIRED(sem->val.mholder))
        {
          pid_t pid = sem->val.mholder & NXSEM_NO_MHOLDER;
          FAR struct tcb_s *h = nxsched_get_tcb(pid);

          snprintf(head + n, sizeof(head) - n, " held by '%s' (pid %d)",
#if CONFIG_TASK_NAME_SIZE > 0
                   h != NULL ? h->name : "?",
#else
                   "?",
#endif
                   (int)pid);
        }
    }

  nuvi_crash_prepare();
  up_puts("\n");
  up_puts(head);
  nuvi_crash_record(head);
  nuvi_crash_restart();
}

static int alive_set(int secs)
{
  if (secs < 0 || secs > ALIVE_MAX_S)
    {
      return -EINVAL;
    }

  wd_cancel(&g_alive_wd);
  g_alive_pid = nxsched_getpid();
  g_alive_s = secs;
  return secs > 0 ? wd_start(&g_alive_wd, SEC2TICK(secs), alive_expired, 0)
                  : OK;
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

  if (len >= 7 && len < 16 && strncmp(buf, "alive ", 6) == 0)
    {
      char num[16];
      int ret;

      memcpy(num, buf + 6, len - 6);
      num[len - 6] = '\0';
      ret = num[0] >= '0' && num[0] <= '9' ? alive_set(atoi(num)) : -EINVAL;
      return ret < 0 ? ret : (ssize_t)len;
    }

  if (len >= 6 && strncmp(buf, "assert", 6) == 0)
    {
      PANIC();                                   /* test: crash */
    }

#ifdef NUVI_CRASH_TASKHANG
  if (len >= 8 && strncmp(buf, "taskhang", 8) == 0)
    {
      /* test: a thread above the kicker spins with IRQs on */

      struct sched_param sp;
      sp.sched_priority = 255;
      nxsched_set_param(0, &sp);
      taskhang();
    }
#endif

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

int nuvi_crash_initialize(void)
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

  return register_driver("/dev/crash", &g_crash_fops, 0666, NULL);
}
