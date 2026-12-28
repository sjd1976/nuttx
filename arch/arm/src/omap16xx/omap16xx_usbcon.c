/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_usbcon.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * /dev/console on the USB link of the monitor (1209:0004, same framing):
 *   output: 'o' 0 0 0 + up to 60 bytes per packet on EP1 IN
 *   input : raw bytes from any EP1 OUT packet
 * Output goes into a ring in uncached RAM and is sent from the tick interrupt,
 * so printing never waits for the host.
 ****************************************************************************/

#include <nuttx/config.h>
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
#include "omap16xx_udc.h"
#ifdef CONFIG_OMAP16XX_USBNET
#  include <nuttx/net/usbslip.h>
#endif

#define RXBUF_SIZE 8192

/* In .data on purpose: the start code prints before it clears .bss */

static volatile int g_ready __attribute__((section(".data"))) = 0;

static uint8_t g_rxbuf[RXBUF_SIZE];
static volatile unsigned int g_rxhead;
static volatile unsigned int g_rxtail;
static volatile int g_rxwaiting;
static volatile int g_bulk;                      /* last packet was full */
static uint32_t g_rxtime;
static sem_t g_rxsem = SEM_INITIALIZER(0);

#define LOG_BASE   OMAP_LOG_BASE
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
  uint8_t p[64];

  if (n == 0 || !configured || !ep1_tx_idle())
    {
      return;
    }

  n = n > 60 ? 60 : n;
  p[0] = 'o';
  p[1] = p[2] = p[3] = 0;
  for (uint32_t i = 0; i < n; i++)
    {
      p[4 + i] = LOGB[(sent + i) & (LOG_SIZE - 1)];
    }

  ep1_send(p, 4 + n);
  LOGH->sent = sent + n;
}

#ifdef CONFIG_OMAP16XX_USBNET
/* Like log_pump() for /dev/usbnet.  Leaves every other packet to the console
 * so that neither can starve the other.
 */

static void net_pump(void)
{
  static bool turn;
  uint8_t p[64];
  int n;

  if (!configured || !ep1_tx_idle())
    {
      return;
    }

  turn = !turn || LOGH->head == LOGH->sent;
  n = turn ? usbslip_tx(p) : 0;
  if (n > 0)
    {
      ep1_send(p, n);
    }
}
#endif

/* Take one packet (interrupts off).  While the buffer has no room the
 * packet stays in the controller and the PC waits; after 5 s without a
 * reader it is dropped, so that a reset request still gets through.
 */

static void rx_poll(void)
{
  uint8_t p[64];
  uint32_t used = (g_rxhead - g_rxtail) % RXBUF_SIZE;
  int n;

  if (RXBUF_SIZE - used <= 64 && ticks() - g_rxtime < 5 * OMAP_SYNC32K_HZ)
    {
      return;
    }

  n = ep1_recv(p);
  if (n > 0)
    {
      /* The monitor's 12-byte 'R' packet (nuvimon reboot) restarts the unit
       * even if no task reads the console.
       */

      if (n == 12 && p[0] == 'R' && p[1] == 0 &&
          (p[4] | p[5] | p[6] | p[7] | p[8] | p[9] | p[10] | p[11]) == 0)
        {
          up_systemreset();
        }

#ifdef CONFIG_OMAP16XX_USBNET
      if (usbslip_rx(p, n))
        {
          return;
        }
#endif

      g_bulk = n == 64;
      g_rxtime = ticks();
      for (int i = 0; i < n; i++)
        {
          unsigned int next = (g_rxhead + 1) % RXBUF_SIZE;

          if (next != g_rxtail)
            {
              g_rxbuf[g_rxhead] = p[i];
              g_rxhead = next;
            }
        }

      if (g_rxwaiting)
        {
          g_rxwaiting = 0;
          nxsem_post(&g_rxsem);
        }
    }
}

/* Called from the tick interrupt (interrupts disabled) */

void omap16xx_usbcon_poll(void)
{
  ep0_poll();
  udc_watch();
  rx_poll();
#ifdef CONFIG_OMAP16XX_USBNET
  net_pump();
  usbslip_poll();
#endif
  log_pump();
}

static void usbcon_write(const char *buf, size_t len)
{
  irqstate_t flags;

  if (!g_ready)
    {
      return;
    }

  log_put(buf, len);
  flags = up_irq_save();
  log_pump();                                    /* low latency if EP1 free */
  up_irq_restore(flags);
}

/* Serve the USB link without interrupts, for the last words of a crash */

static void usbcon_flush(uint32_t ms)
{
  uint32_t t0 = ticks();

  while (LOGH->sent != LOGH->head && ticks() - t0 < ms * 33)
    {
      ep0_poll();
      log_pump();
    }
}

static ssize_t usbcon_read(FAR struct file *filep, FAR char *buffer,
                           size_t buflen)
{
  size_t n = 0;
  int ret;

  for (; ; )
    {
      irqstate_t flags = enter_critical_section();

      while (n < buflen && g_rxtail != g_rxhead)
        {
          buffer[n++] = (char)g_rxbuf[g_rxtail];
          g_rxtail = (g_rxtail + 1) % RXBUF_SIZE;
        }

      /* In the middle of a file: do not wait for the next tick */

      if (n == 0 && g_bulk && ticks() - g_rxtime < OMAP_SYNC32K_HZ / 300)
        {
          rx_poll();
          leave_critical_section(flags);
          continue;
        }

      if (n == 0 && (filep->f_oflags & O_NONBLOCK) == 0)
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

      ret = nxsem_wait(&g_rxsem);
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

static void hexput(const char *label, uint32_t v)
{
  char m[9];

  for (int i = 0; i < 8; i++)
    {
      m[i] = "0123456789abcdef"[(v >> (28 - 4 * i)) & 15];
    }

  m[8] = ' ';
  usbcon_write(label, strlen(label));
  usbcon_write(m, sizeof(m));
}

/* From omap16xx_earlyvec.S: report, then let the watchdog restart the unit */

void omap16xx_earlyfault(uint32_t type, uint32_t lr, uint32_t spsr,
                         uint32_t dfar, uint32_t dfsr, uint32_t ifsr)
{
  hexput("\n*** EARLY EXCEPTION (1 undef 3 pabt 4 dabt) ", type);
  hexput("lr=", lr);
  hexput("spsr=", spsr);
  hexput("dfar=", dfar);
  hexput("dfsr=", dfsr);
  hexput("ifsr=", ifsr);
  usbcon_write("\n", 1);
  usbcon_flush(2000);
  for (; ; )
    {
    }
}

void omap16xx_usbcon_init(void)
{
  log_init();

  /* Continue on the monitor's connection.  Its last packet (the reply to
   * the start command) is still on its way: wait for that transmit flag.
   */

  configured = (DEVSTAT & DEV_CFG) != 0;
  tx_busy    = 1;
  g_ready    = 1;
}

void arm_serialinit(void)
{
  register_driver("/dev/console", &g_usbcon_fops, 0666, NULL);
}
