/* arch/arm/src/mt3351/mt3351_usbcon.c */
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

/* /dev/console over the Mentor MUSB device controller (polled).
 *
 * The usbdebug resident monitor has already powered up the USB PHY and
 * enumerated as 1209:0001 (vendor class, bulk IN 0x81 + bulk OUT 0x01) before
 * it started NuttX from RAM, so this driver just keeps using the configured
 * endpoints.  It also keeps servicing EP0, so a host bus reset re-enumerates.
 *
 *   output: 'o' 0 0 0 + up to 60 bytes per packet on EP1 IN (nuvimon format)
 *   input : raw bytes from any EP1 OUT packet
 *
 * mt3351_usbcon_poll() is called from the system tick ISR (no USB IRQ).
 */

#include <nuttx/config.h>

#define STRINGIFY_(x) #x
#define STRINGIFY(x) STRINGIFY_(x)
#include <stdio.h>

#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/fs/fs.h>
#include <nuttx/semaphore.h>

#include "arm_internal.h"
#include "chip.h"

#define U          MT3351_USB_BASE
#define R8(o)      (*(volatile uint8_t  *)(U + (o)))
#define R16(o)     (*(volatile uint16_t *)(U + (o)))
#define FADDR      R8(0x00)
#define POWER      R8(0x01)
#define INTRTX     R16(0x02)
#define INTRRX     R16(0x04)
#define INTRUSB    R8(0x0a)
#define INDEX      R8(0x0e)
#define TXMAXP     R16(0x10)
#define CSR0       R16(0x12)
#define TXCSR      R16(0x12)
#define RXMAXP     R16(0x14)
#define RXCSR      R16(0x16)
#define COUNT0     R16(0x18)
#define RXCOUNT    R16(0x18)
#define FIFO(n)    R8(0x20 + 4 * (n))
#define TXFIFOSZ   R8(0x62)
#define RXFIFOSZ   R8(0x63)
#define TXFIFOADD  R16(0x64)
#define RXFIFOADD  R16(0x66)

#define CSR0_RXPKTRDY    0x01
#define CSR0_TXPKTRDY    0x02
#define CSR0_SENTSTALL   0x04
#define CSR0_DATAEND     0x08
#define CSR0_SETUPEND    0x10
#define CSR0_SENDSTALL   0x20
#define CSR0_SVDRXPKTRDY 0x40
#define CSR0_SVDSETUPEND 0x80
#define TXCSR_TXPKTRDY   0x0001
#define TXCSR_FLUSHFIFO  0x0008
#define TXCSR_CLRDATATOG 0x0040
#define TXCSR_MODE       0x2000
#define RXCSR_RXPKTRDY   0x0001
#define RXCSR_FLUSHFIFO  0x0010
#define RXCSR_CLRDATATOG 0x0080

#define TX_TIMEOUT_TICKS (MT3351_GPT2_HZ / 20)   /* 50 ms */
#define RXBUF_SIZE       256

static const uint8_t g_devdesc[18] =
{
  18, 1, 0x00, 0x02, 0xff, 0x00, 0x00, 64,
  0x09, 0x12, 0x01, 0x00,                       /* 1209:0001 (pid.codes test) */
  0x00, 0x01, 0, 0, 0, 1
};

static const uint8_t g_cfgdesc[32] =
{
  9, 2, 32, 0, 1, 1, 0, 0x80, 50,
  9, 4, 0, 0, 2, 0xff, 0x00, 0x00, 0,
  7, 5, 0x81, 0x02, 64, 0, 0,                   /* EP1 IN  bulk 64 */
  7, 5, 0x01, 0x02, 64, 0, 0                    /* EP1 OUT bulk 64 */
};

/* API table of the usbdebug resident monitor (saved by arm_nommuhead.S).
 * Its print() is proven, interrupt-free USB output, so the console uses it
 * whenever it is available - from the very first instruction on.
 */

struct mon_api
{
  uint32_t version;
  void (*print)(const char *s, int n);
  uint32_t (*ticks)(void);
  uint32_t (*timer)(void);
  void (*poll)(void);
};

uint32_t g_mt3351_bootarg = 0xffffffff;          /* .data, not .bss */

static const struct mon_api *mon_api(void)
{
  uint32_t a = g_mt3351_bootarg;

  if (a >= 0x10000000 && a < 0x10800000 && (a & 3) == 0 &&
      ((const struct mon_api *)a)->version == 1)
    {
      return (const struct mon_api *)a;
    }

  return NULL;
}

static void hexput(const char *label, uint32_t v)
{
  static const char hx[] = "0123456789abcdef";
  char m[24];
  int n = 0;

  while (*label) m[n++] = *label++;
  for (int i = 0; i < 8; i++) m[n++] = hx[(v >> (28 - 4 * i)) & 15];
  m[n++] = ' ';
  const struct mon_api *a = mon_api();
  if (a) a->print(m, n);
}

/* Called from mt3351_earlyvec.S (IRQs off, own stack). */

void mt3351_earlyfault(uint32_t type, uint32_t lr, uint32_t spsr,
                       uint32_t dfar, uint32_t dfsr, uint32_t ifsr)
{
  static const char *const names[8] =
  {
    "reset", "UNDEF", "SWI", "PREFETCH-ABORT", "DATA-ABORT", "resv", "IRQ(early)", "FIQ"
  };
  const struct mon_api *a = mon_api();
  const char *nm = names[type & 7];
  int n = 0;

  while (nm[n]) n++;
  if (a)
    {
      a->print("\n*** EARLY EXCEPTION ", 21);
      a->print(nm, n);
      a->print(": ", 2);
    }

  hexput("lr=", lr);
  hexput("spsr=", spsr);
  hexput("dfar=", dfar);
  hexput("dfsr=", dfsr);
  hexput("ifsr=", ifsr);
  if (a) a->print("\n", 1);
  mt3351_fbdbg(14, 0xf800);
  for (; ; );
}

void mt3351_mark(const char *m)
{
  const struct mon_api *a = mon_api();
  int n = 0;

  while (m[n]) n++;
  if (a) { a->print("<", 1); a->print(m, n); a->print(">", 1); }
}

static const uint8_t *g_tx_ptr;
static int  g_tx_left;
static int  g_pending_addr = -1;
static int  g_configured;
static uint8_t  g_rxbuf[RXBUF_SIZE];
static volatile unsigned int g_rxhead;
static volatile unsigned int g_rxtail;
static volatile int g_rxwaiting;
static sem_t g_rxsem;

static void usbcon_ep1_setup(void)
{
  INDEX     = 1;
  TXFIFOSZ  = 3;                 /* 64 bytes */
  TXFIFOADD = 0x10;
  TXMAXP    = 64;
  TXCSR     = TXCSR_MODE | TXCSR_CLRDATATOG | TXCSR_FLUSHFIFO;
  RXFIFOSZ  = 3;
  RXFIFOADD = 0x18;
  RXMAXP    = 64;
  RXCSR     = RXCSR_CLRDATATOG | RXCSR_FLUSHFIFO;
  INDEX     = 0;
}

static void usbcon_ep0_send_chunk(void)
{
  int n = g_tx_left > 64 ? 64 : g_tx_left;
  int i;

  for (i = 0; i < n; i++)
    {
      FIFO(0) = g_tx_ptr[i];
    }

  g_tx_ptr  += n;
  g_tx_left -= n;
  CSR0 = CSR0_TXPKTRDY | (g_tx_left == 0 ? CSR0_DATAEND : 0);
}

static void usbcon_ep0_service(void)
{
  static const uint8_t zero2[2] = { 0, 0 };
  uint16_t csr;
  uint8_t s[8];
  int cnt;
  int i;

  INDEX = 0;
  csr = CSR0;
  if (csr & CSR0_SENTSTALL)
    {
      CSR0 = csr & ~CSR0_SENTSTALL;
      return;
    }

  if (csr & CSR0_SETUPEND)
    {
      CSR0 = CSR0_SVDSETUPEND;
      g_tx_left = 0;
    }

  if (g_pending_addr >= 0 && !(csr & CSR0_RXPKTRDY))
    {
      FADDR = (uint8_t)g_pending_addr;
      g_pending_addr = -1;
    }

  if (!(csr & CSR0_RXPKTRDY))
    {
      if (g_tx_left > 0 && !(csr & CSR0_TXPKTRDY))
        {
          usbcon_ep0_send_chunk();
        }

      return;
    }

  cnt = COUNT0 & 0x7f;
  for (i = 0; i < 8; i++)
    {
      s[i] = (i < cnt) ? FIFO(0) : 0;
    }

  {
    uint8_t  rt  = s[0];
    uint8_t  req = s[1];
    uint16_t val = s[2] | (s[3] << 8);
    uint16_t len = s[6] | (s[7] << 8);

    if (rt == 0x80 && req == 6)                 /* GET_DESCRIPTOR */
      {
        const uint8_t *d = NULL;
        int dl = 0;

        if ((val >> 8) == 1)
          {
            d = g_devdesc;
            dl = sizeof(g_devdesc);
          }
        else if ((val >> 8) == 2)
          {
            d = g_cfgdesc;
            dl = sizeof(g_cfgdesc);
          }

        if (d)
          {
            CSR0 = CSR0_SVDRXPKTRDY;
            g_tx_ptr  = d;
            g_tx_left = dl < len ? dl : len;
            usbcon_ep0_send_chunk();
            return;
          }
      }
    else if (rt == 0x00 && req == 5)            /* SET_ADDRESS */
      {
        g_pending_addr = val & 0x7f;
        CSR0 = CSR0_SVDRXPKTRDY | CSR0_DATAEND;
        return;
      }
    else if (rt == 0x00 && req == 9)            /* SET_CONFIGURATION */
      {
        g_configured = (val & 0xff) != 0;
        if (g_configured)
          {
            usbcon_ep1_setup();
          }

        CSR0 = CSR0_SVDRXPKTRDY | CSR0_DATAEND;
        return;
      }
    else if ((rt & 0x80) && req == 0)           /* GET_STATUS */
      {
        CSR0 = CSR0_SVDRXPKTRDY;
        g_tx_ptr  = zero2;
        g_tx_left = len < 2 ? len : 2;
        usbcon_ep0_send_chunk();
        return;
      }
  }

  CSR0 = CSR0_SVDRXPKTRDY | CSR0_SENDSTALL;      /* unsupported */
}

#ifdef CONFIG_MT3351_USBDEV
/* CONFIG_MT3351_USBDEV: musbdev.c owns the MUSB once
 * g_musbdev_owned is set (arm_usbinitialize).  From then on this
 * file never touches the controller: console output (up_putc, syslog)
 * goes to the driver's RAM log instead (musbdev_log()).
 */

extern volatile int g_musbdev_owned;
void musbdev_log(const char *buf, size_t len);
#endif

/* Console output ring (2026-11-22): every byte NuttX prints goes into a
 * 256 KB ring in non-cacheable RAM that survives a watchdog reset (dump it
 * with tools/nuvimon.py dump), and the tick ISR sends it to the host as 'o'
 * packets whenever EP1 IN is free.  Printing therefore NEVER waits for the
 * host: the old path (the monitor's print) waited up to 1 s per packet with
 * interrupts off whenever nobody was reading the USB -> seconds-long stalls.
 */

#define LOG_BASE   0x11c00000u                   /* non-cacheable (MMU map) */
#define LOG_DATA   (LOG_BASE + 0x100)
#define LOG_SIZE   0x40000u                      /* 256 KB, power of two */
#define LOG_MAGIC  0x474f4c4eu                   /* "NLOG" */

struct log_hdr_s
{
  uint32_t magic;
  uint32_t size;
  uint32_t head;                                 /* total bytes written */
  uint32_t sent;                                 /* total bytes sent */
  uint32_t dropped;                              /* never sent (ring full) */
};

#define LOGH       ((volatile struct log_hdr_s *)LOG_BASE)
#define LOGB       ((volatile uint8_t *)LOG_DATA)

static void log_init(void)
{
  LOGH->magic   = 0;
  LOGH->size    = LOG_SIZE;
  LOGH->head    = 0;
  LOGH->sent    = 0;
  LOGH->dropped = 0;
  LOGH->magic   = LOG_MAGIC;
}

static void log_put(const char *buf, size_t len)
{
  irqstate_t flags = up_irq_save();
  uint32_t head = LOGH->head;

  for (size_t i = 0; i < len; i++)
    {
      LOGB[(head + i) & (LOG_SIZE - 1)] = (uint8_t)buf[i];
    }

  head += len;
  LOGH->head = head;
  if (head - LOGH->sent > LOG_SIZE)              /* host too slow: drop */
    {
      LOGH->dropped += head - LOG_SIZE - LOGH->sent;
      LOGH->sent = head - LOG_SIZE;
    }

  up_irq_restore(flags);
}

/* Send at most one packet; never waits.  Interrupts must be off. */

static void log_pump(void)
{
  uint32_t sent = LOGH->sent;
  uint32_t n = LOGH->head - sent;

  if (n == 0 || !g_configured)
    {
      return;
    }

  INDEX = 1;
  if (!(TXCSR & TXCSR_TXPKTRDY))
    {
      if (n > 60)
        {
          n = 60;
        }

      FIFO(1) = 'o';
      FIFO(1) = 0;
      FIFO(1) = 0;
      FIFO(1) = 0;
      for (uint32_t i = 0; i < n; i++)
        {
          FIFO(1) = LOGB[(sent + i) & (LOG_SIZE - 1)];
        }

      TXCSR = TXCSR_MODE | TXCSR_TXPKTRDY;
      LOGH->sent = sent + n;
    }

  INDEX = 0;
}

/* Called from the tick ISR (interrupts disabled). */

void mt3351_usbcon_poll(void)
{
#ifdef CONFIG_MT3351_USBDEV
  if (g_musbdev_owned)
    {
      return;                                    /* INTR* are read-to-clear */
    }

#endif
  uint8_t usb = INTRUSB;                         /* read-to-clear */
  uint16_t tx = INTRTX;
  (void)INTRRX;

  if (usb & 0x04)                                /* bus reset */
    {
      up_puts("[usbcon] bus reset seen\n");
      FADDR = 0;
      g_pending_addr = -1;
      g_configured = 0;
      g_tx_left = 0;
    }

  if (tx & 1)
    {
      usbcon_ep0_service();
    }
  else
    {
      INDEX = 0;
      if (CSR0 & (CSR0_RXPKTRDY | CSR0_SETUPEND | CSR0_SENTSTALL))
        {
          usbcon_ep0_service();
        }
    }

  if (!g_configured)
    {
      return;
    }

  INDEX = 1;
  if (RXCSR & RXCSR_RXPKTRDY)
    {
      int n = RXCOUNT & 0x7f;
      int i;

      for (i = 0; i < n; i++)
        {
          uint8_t c = FIFO(1);
          unsigned int next = (g_rxhead + 1) % RXBUF_SIZE;

          if (next != g_rxtail)
            {
              g_rxbuf[g_rxhead] = c;
              g_rxhead = next;
            }
        }

      RXCSR = RXCSR & ~RXCSR_RXPKTRDY;
      if (g_rxwaiting)
        {
          g_rxwaiting = 0;
          nxsem_post(&g_rxsem);
        }
    }

  INDEX = 0;
  log_pump();
}

/* Send bytes as 'o' packets.  Drops output if the host is not reading. */

static void usbcon_write(const char *buf, size_t len)
{
  const struct mon_api *m = mon_api();

#ifdef CONFIG_MT3351_USBDEV
  if (g_musbdev_owned)
    {
      musbdev_log(buf, len);
      return;
    }

#endif

  if (m != NULL)
    {
      irqstate_t flags;

      log_put(buf, len);                         /* never blocks */
      flags = up_irq_save();
      log_pump();                                /* low latency if EP1 free */
      up_irq_restore(flags);
      return;
    }

  while (len > 0)
    {
      size_t k = len > 60 ? 60 : len;
      uint32_t t0 = getreg32(MT3351_GPT2_COUNT);

      for (; ; )
        {
          irqstate_t flags = enter_critical_section();
          int sent = 0;

          if (g_configured)
            {
              INDEX = 1;
              if (!(TXCSR & TXCSR_TXPKTRDY))
                {
                  size_t i;

                  FIFO(1) = 'o';
                  FIFO(1) = 0;
                  FIFO(1) = 0;
                  FIFO(1) = 0;
                  for (i = 0; i < k; i++)
                    {
                      FIFO(1) = (uint8_t)buf[i];
                    }

                  TXCSR = TXCSR_MODE | TXCSR_TXPKTRDY;
                  sent = 1;
                  {
                    static unsigned int n;
                    mt3351_fbdbg(12, (++n & 1) ? 0x07e0 : 0x001f);   /* packet sent */
                  }
                }

              INDEX = 0;
            }

          leave_critical_section(flags);
          if (sent)
            {
              break;
            }

          if (!g_configured ||
              getreg32(MT3351_GPT2_COUNT) - t0 > TX_TIMEOUT_TICKS)
            {
              static unsigned int d;
              mt3351_fbdbg(13, (++d & 1) ? 0xf800 : 0xffe0);         /* dropped */
              return;                            /* host not listening: drop */
            }
        }

      buf += k;
      len -= k;
    }
}

static ssize_t usbcon_read(FAR struct file *filep, FAR char *buffer,
                           size_t buflen)
{
  size_t n = 0;

  for (; ; )
    {
      irqstate_t flags = enter_critical_section();

      while (n < buflen && g_rxtail != g_rxhead)
        {
          buffer[n++] = (char)g_rxbuf[g_rxtail];
          g_rxtail = (g_rxtail + 1) % RXBUF_SIZE;
        }

      if (n == 0)
        {
          g_rxwaiting = 1;
        }

      leave_critical_section(flags);

      if (n > 0)
        {
          return (ssize_t)n;
        }

      if (filep->f_oflags & O_NONBLOCK)
        {
          return -EAGAIN;
        }

      {
        static int first = 1;
        if (first) { first = 0; up_puts("[usbcon] read: waiting for input\n"); }
      }
      int ret = nxsem_wait(&g_rxsem);
      if (ret < 0)
        {
          return ret;
        }
    }
}

static ssize_t usbcon_fwrite(FAR struct file *filep, FAR const char *buffer,
                             size_t buflen)
{
  usbcon_write(buffer, buflen);
  return (ssize_t)buflen;
}

static const struct file_operations g_usbcon_fops =
{
  .read  = usbcon_read,
  .write = usbcon_fwrite,
};

void arm_lowputc(char ch)
{
  usbcon_write(&ch, 1);
}

void up_putc(int ch)
{
  char c = (char)ch;

  usbcon_write(&c, 1);
}

/* Called from arm_nommuhead.S in every configuration (also without
 * CONFIG_DEV_CONSOLE, where NuttX itself would skip arm_earlyserialinit and
 * with it the MMU/D-cache and the debug watchdog).
 */

void arm_earlyserialinit(void)
{
}

void mt3351_earlyinit(void)
{
#ifdef CONFIG_MT3351_CRASHLOG
  mt3351_crash_early();                          /* reads the old logs */
#endif

  log_init();                                    /* before any output */

#ifdef CONFIG_MT3351_FBDBG
  for (int k = 0; k < 80; k++)                   /* 2nd-entry info, fbdbg record + sequence */
    {
      ((volatile uint16_t *)0x11f01060)[k] = 0;
    }
#endif

#ifdef CONFIG_MT3351_DCACHE
  mt3351_mmu_enable();                           /* first: flat map + D-cache */
#endif

  volatile uint16_t *fb = (volatile uint16_t *)MT3351_FB_BASE;
  int i;

  for (i = 0; i < MT3351_FB_WIDTH * 28; i++)     /* black strip for the squares */
    {
      fb[i] = 0;
    }

  {
    /* Install the early exception reporter at 0x0 (ITCM bank 0). */

    extern const uint32_t mt3351_earlyvec_start[], mt3351_earlyvec_end[];
    volatile uint32_t *dst;
    const uint32_t *src = mt3351_earlyvec_start;
    uintptr_t zero = 0;

    __asm__ __volatile__("" : "+r"(zero));
    dst = (volatile uint32_t *)zero;
    while (src < mt3351_earlyvec_end) *dst++ = *src++;
  }

#if CONFIG_MT3351_WDT_AUTORESET > 0 || defined(CONFIG_MT3351_WDT_KEEPALIVE)
  {
    /* Debug auto-reset (MediaTek WDT; layout confirmed live 2026-11-22). */

    uint32_t mode = getreg32(0x80003000) & 0xff;
    putreg32(0x2200 | (mode & ~0x09u), 0x80003000);              /* off */
#ifdef CONFIG_MT3351_WDT_KEEPALIVE
    putreg32(((10 * 64u) << 5) | 0x08, 0x80003004);               /* 10 s */
#else
    putreg32((((CONFIG_MT3351_WDT_AUTORESET > 10 ? 10 :
                CONFIG_MT3351_WDT_AUTORESET) * 64u) << 5) | 0x08,   /* 64 x 15.6 ms = 1 s */
             0x80003004);
#endif
    putreg32(0x1971, 0x80003008);                                 /* reload */
    putreg32(0x2200 | (mode & ~0x08u) | 0x01, 0x80003000);       /* on, reset mode */
#ifdef CONFIG_MT3351_WDT_KEEPALIVE
    up_puts("[mt3351] watchdog armed: 10 s, fed by the tick\n");
#else
    up_puts("[mt3351] watchdog armed: auto-reset in "
            STRINGIFY(CONFIG_MT3351_WDT_AUTORESET) " s\n");
#endif
    mt3351_fbdbg(15, 0x07e0);                    /* green: watchdog armed */
  }
#endif

  g_configured = (FADDR != 0);                   /* enumerated by the monitor? */
  mt3351_fbdbg(0, g_configured ? 0x07e0 : 0xf800);
  {
    char m[48] = "[usbcon] early: FADDR=0x.. configured=.\n";
    static const char hx[] = "0123456789abcdef";
    uint8_t fa = FADDR;
    m[24] = hx[fa >> 4]; m[25] = hx[fa & 15]; m[38] = '0' + g_configured;
    up_puts(m);
  }
  {
    /* CP15 c1 control register: bit22 U (ARMv6 unaligned), bit1 A (align fault), bit12 I */
    uint32_t c1;
    char m[40] = "[usbcon] cp15 c1=0x........\n";
    static const char hx[] = "0123456789abcdef";
    __asm__ __volatile__("mrc p15, 0, %0, c1, c0, 0" : "=r"(c1));
    for (int i = 0; i < 8; i++) m[19 + i] = hx[(c1 >> (28 - 4 * i)) & 15];
    up_puts(m);
  }
}

void arm_serialinit(void)
{
  mt3351_fbdbg(4, 0xf81f);                       /* magenta: serialinit entered */
  up_puts("[mt3351] arm_serialinit\n");
  nxsem_init(&g_rxsem, 0, 0);
#ifdef CONFIG_MT3351_USBDEV
  /* The CDC/ACM class driver registers /dev/console later (NSH's USB
   * console start-up connects it).
   */

  UNUSED(g_usbcon_fops);
  up_puts("[mt3351] MT3351_USBDEV: no monitor /dev/console\n");
  return;
#endif
  register_driver("/dev/console", &g_usbcon_fops, 0666, NULL);
  mt3351_fbdbg(7, 0xffff);                       /* white: /dev/console registered */
  up_puts("[mt3351] /dev/console registered\n");
}
