/****************************************************************************
 * arch/arm/src/mt3351/mt3351_gps.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Raw byte channel to the on-chip GPS core (MT3328-like) on UART1
 * (0x80026000), power via GPIO 60.  /dev/gps0:
 *
 *   read()   bytes received from the core; blocks up to 100 ms, then returns
 *            0 (so a reader can run timers).  O_NONBLOCK -> -EAGAIN.
 *   write()  bytes to the core (polled TX FIFO).
 *   ioctl    GPSIOC_POWER  0 = off, 1 = on (100 ms reset pulse first)
 *            GPSIOC_BAUD   0 = 38400, 1 = 115200 (GarminOS divisors for the
 *                          58.5 MHz UART clock), flushes the RX ring
 *            GPSIOC_STATS  -> struct gps_uart_stats_s; shown by "gps"
 *
 * The protocol (DSP download, clock handshake, epochs) lives in user space
 * (apps/examples/nuvigps).  The 16-byte RX FIFO is drained by the UART
 * interrupt, with the 1 kHz tick (mt3351_gps_poll) as a safety net.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/semaphore.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>

#include "arm_internal.h"
#include "chip.h"

#ifdef CONFIG_MT3351_GPS

#define UA          0x80026000
#define UA_RBR      (UA + 0x00)
#define UA_THR      (UA + 0x00)
#define UA_DLL      (UA + 0x00)
#define UA_IER      (UA + 0x04)
#define UA_DLM      (UA + 0x04)
#define UA_FCR      (UA + 0x08)
#define UA_EFR      (UA + 0x08)                  /* with LCR = 0xbf */
#define UA_LCR      (UA + 0x0c)
#define UA_MCR      (UA + 0x10)
#define UA_LSR      (UA + 0x14)
#define UA_HSPEED   (UA + 0x24)
#define UA_SCOUNT   (UA + 0x28)
#define UA_SPOINT   (UA + 0x2c)

#define IER_RX      0x01                         /* data or RX timeout */
#define FCR_ON      0x47                         /* FIFO on + cleared, RX IRQ at 4 bytes */

#define LSR_DR      0x01
#define LSR_OE      0x02
#define LSR_THRE    0x20
#define LSR_TEMT    0x40

#define GPIO_DIR1   0x80002010
#define GPIO_DOUT1  0x80002310
#define GPS_EN      (1u << 28)                   /* GPIO 60 */

#define CLK_STA     0x80001300
#define CLK_ON      0x80001340
#define CLK_UART1   (1u << 6)

#define GPSIOC_POWER  _BOARDIOC(0x60)
#define GPSIOC_BAUD   _BOARDIOC(0x61)
#define GPSIOC_STATS  _BOARDIOC(0x62)

struct gps_uart_stats_s
{
  uint32_t rxbytes;
  uint32_t overruns;          /* UART FIFO overruns seen in LSR */
  uint32_t dropped;           /* ring full */
  uint32_t irqs;              /* UART interrupts taken, 0 = tick only */
};

#define RING_SIZE   16384                        /* power of 2 */

static uint8_t g_ring[RING_SIZE];
static volatile uint32_t g_head;                 /* written by the tick */
static volatile uint32_t g_tail;                 /* read() side */
static volatile bool g_active;                   /* UART set up, drain on */
static volatile bool g_waiting;
static sem_t g_rxsem = SEM_INITIALIZER(0);
static mutex_t g_lock = NXMUTEX_INITIALIZER;
static struct gps_uart_stats_s g_stats;

/* RX is drained by the UART's own interrupt and, as a safety net, by the
 * 1 kHz tick.  At 115200 baud ~11.5 bytes arrive per ms and the FIFO holds
 * 16: with the tick alone it overflows when a tick is ~0.4 ms late; with an
 * interrupt at 4 bytes there is ~1 ms.  Interrupts do not nest here, so both
 * callers can share the ring head without a lock.
 */

static bool gps_drain(void)
{
  uint32_t lsr;
  bool any = false;
  bool got = false;

  if (!g_active)
    {
      return false;
    }

  while ((lsr = getreg32(UA_LSR)) & LSR_DR)
    {
      uint8_t c = (uint8_t)getreg32(UA_RBR);

      any = true;
      if (lsr & LSR_OE)
        {
          g_stats.overruns++;
        }

      if (g_head - g_tail < RING_SIZE)
        {
          g_ring[g_head & (RING_SIZE - 1)] = c;
          g_head++;
          g_stats.rxbytes++;
          got = true;
        }
      else
        {
          g_stats.dropped++;
        }
    }

  if (got && g_waiting)
    {
      g_waiting = false;
      nxsem_post(&g_rxsem);
    }

  return any;
}

/* Called from the 1 kHz tick interrupt */

void mt3351_gps_poll(void)
{
  gps_drain();
}

/* An interrupt line that stays active with nothing to read would stop the
 * whole system, so give up after IRQ_EMPTY_MAX in a row; the tick goes on.
 */

#define IRQ_EMPTY_MAX  64

static int gps_interrupt(int irq, FAR void *context, FAR void *arg)
{
  static int empty;

  g_stats.irqs++;
  if (gps_drain())
    {
      empty = 0;
    }
  else if (++empty >= IRQ_EMPTY_MAX)
    {
      putreg32(0, UA_IER);
      up_disable_irq(MT3351_IRQ_UART1);
      empty = 0;
      g_stats.irqs = 0;
    }

  return OK;
}

static void gps_baud(int fast)
{
  irqstate_t flags;
  int n = 0;

  while (!(getreg32(UA_LSR) & LSR_TEMT) && n++ < 100000)
    {
    }

  flags = enter_critical_section();
  g_active = false;
  putreg32(0x03, UA_LCR);
  putreg32(0x97, UA_FCR);
  putreg32(0xbf, UA_LCR);
  putreg32(getreg32(UA_EFR) & ~0xc0u, UA_EFR);   /* no auto RTS/CTS */
  putreg32(0x03, UA_LCR);
  putreg32(0, UA_MCR);
  if (fast)
    {
      putreg32(3, UA_HSPEED);
      putreg32(0x83, UA_LCR);
      putreg32(0xfd, UA_SCOUNT);
      putreg32(0x7e, UA_SPOINT);
      putreg32(2, UA_DLL);
      putreg32(0, UA_DLM);
    }
  else
    {
      putreg32(2, UA_HSPEED);
      putreg32(0x83, UA_LCR);
      putreg32(0x7d, UA_DLL);
      putreg32(0x01, UA_DLM);
    }

  putreg32(0x03, UA_LCR);
  putreg32(0, UA_IER);
  putreg32(FCR_ON, UA_FCR);
  g_tail = g_head;
  g_active = true;
  putreg32(IER_RX, UA_IER);
  up_enable_irq(MT3351_IRQ_UART1);
  leave_critical_section(flags);
}

static void gps_power(int on)
{
  if (on)
    {
      if (getreg32(CLK_STA) & CLK_UART1)
        {
          putreg32(CLK_UART1, CLK_ON);
          up_udelay(1000);
        }

      gps_baud(0);
      modifyreg32(GPIO_DIR1, 0, GPS_EN);
      modifyreg32(GPIO_DOUT1, GPS_EN, 0);
      nxsched_usleep(100000);
      modifyreg32(GPIO_DOUT1, 0, GPS_EN);
      nxsched_usleep(20000);
    }
  else
    {
      up_disable_irq(MT3351_IRQ_UART1);
      modifyreg32(GPIO_DOUT1, GPS_EN, 0);
      g_active = false;
    }
}

static ssize_t gps_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  size_t n = 0;

  while (g_head == g_tail)
    {
      if (filep->f_oflags & O_NONBLOCK)
        {
          return -EAGAIN;
        }

      irqstate_t flags = enter_critical_section();
      if (g_head == g_tail)
        {
          g_waiting = true;
          leave_critical_section(flags);
          if (nxsem_tickwait(&g_rxsem, MSEC2TICK(100)) == -ETIMEDOUT)
            {
              g_waiting = false;
              if (g_head == g_tail)
                {
                  return 0;
                }
            }
        }
      else
        {
          leave_critical_section(flags);
        }
    }

  while (n < len && g_tail != g_head)
    {
      buf[n++] = g_ring[g_tail & (RING_SIZE - 1)];
      g_tail++;
    }

  return n;
}

static ssize_t gps_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  size_t i = 0;

  nxmutex_lock(&g_lock);
  while (i < len)
    {
      int k;

      while (!(getreg32(UA_LSR) & LSR_THRE))
        {
        }

      for (k = 0; k < 16 && i < len; k++)          /* THRE = FIFO empty */
        {
          putreg32((uint8_t)buf[i++], UA_THR);
        }
    }

  nxmutex_unlock(&g_lock);
  return len;
}

static int gps_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  switch (cmd)
    {
      case GPSIOC_POWER:
        gps_power((int)arg);
        return OK;

      case GPSIOC_BAUD:
        gps_baud((int)arg);
        return OK;

      case GPSIOC_STATS:
        memcpy((FAR void *)arg, &g_stats, sizeof(g_stats));
        return OK;

      default:
        return -ENOTTY;
    }
}

static const struct file_operations g_gps_fops =
{
  .read  = gps_read,
  .write = gps_write,
  .ioctl = gps_ioctl,
};

int mt3351_gps_initialize(void)
{
  irq_attach(MT3351_IRQ_UART1, gps_interrupt, NULL);
  return register_driver("/dev/gps0", &g_gps_fops, 0666, NULL);
}

#endif /* CONFIG_MT3351_GPS */
