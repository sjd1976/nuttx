/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_gps.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * /dev/gps0: byte stream to and from the SiRF receiver of the nuvi 350.
 * It sits on UART1 (57600 baud); GPIO1.12 = 0 switches it on.  Opening the device
 * powers the receiver up, closing it powers it down.  The nuvi 200 has an ST
 * receiver there (same speed, Garmin packets) with its reset on GPIO2.1.  read() waits up to
 * 100 ms and may return 0.  ioctl(GPSIOC_BAUD, rate) sets the line speed.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>

#include <nuttx/arch.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>

#include "arm_internal.h"
#include "chip.h"

#define GPSIOC_BAUD  _SIOC(0x70)

#define G1           0xfffbe400
#define PIN_OFF      (1u << 12)
#define G2           0xfffbec00                  /* nuvi 200 */
#define PIN_RUN      (1u << 1)                   /* 0 = reset */
#define PIN_BOOT     (1u << 2)                   /* 0 = its own software */

#define CLKEN        0xfffe1080
#define CLK_UART1    (1u << 29)

#define U_RHR        0x00                        /* also THR, DLL */
#define U_IER        0x04                        /* also DLH */
#define U_FCR        0x08                        /* also IIR, EFR */
#define U_LCR        0x0c
#define U_MCR        0x10
#define U_LSR        0x14
#define U_MDR1       0x20
#define U_SYSC       0x54
#define U_SYSS       0x58
#define LSR_DR       0x01
#define LSR_THRE     0x20

#define RXSIZE       4096

#define U1           0xfffb0000

static uint8_t g_rx[RXSIZE];
static volatile uint32_t g_in;
static uint32_t g_out;
static int g_opens;
static mutex_t g_lock = NXMUTEX_INITIALIZER;

static uint8_t rd(int o)
{
  return getreg8(U1 + o);
}

static void wr(int o, uint8_t v)
{
  putreg8(v, U1 + o);
}

static void uart_baud(int baud)
{
  int div = (48000000 / 16 + baud / 2) / baud;

  wr(U_MDR1, 7);
  wr(U_LCR, 0x83);
  wr(U_RHR, div & 0xff);
  wr(U_IER, div >> 8);
  wr(U_LCR, 0x03);                               /* 8N1 */
  wr(U_MDR1, 0);
}

static int uart_isr(int irq, FAR void *context, FAR void *arg)
{
  if ((rd(U_LSR) & LSR_DR) == 0)
    {
      rd(U_RHR);           /* a timeout without data is only cleared so */
      return OK;
    }

  for (int i = 0; i < 128 && (rd(U_LSR) & LSR_DR) != 0; i++)
    {
      uint8_t c = rd(U_RHR);

      if (g_in - g_out < RXSIZE)
        {
          g_rx[g_in % RXSIZE] = c;
          g_in++;
        }
    }

  return OK;
}

static void uart_init(void)
{
  putreg32(getreg32(CLKEN) | CLK_UART1, CLKEN);
  up_udelay(100);
  wr(U_SYSC, 2);                                 /* soft reset */
  for (int i = 0; i < 1000 && (rd(U_SYSS) & 1) == 0; i++)
    {
      up_udelay(1);
    }

  uart_baud(57600);
  wr(U_FCR, 0x07);                               /* FIFOs on, trigger 8 */
  wr(U_MCR, 0x03);
  g_in = 0;
  g_out = 0;
  wr(U_IER, 0x05);
  up_enable_irq(OMAP_IRQ_UART1);
}

static void gps_power(bool on)
{
#ifdef CONFIG_ARCH_BOARD_NUVI200
  putreg32(PIN_BOOT, G2 + OMAP_GPIO_CLR);
  putreg32(PIN_RUN, G2 + OMAP_GPIO_CLR);
  if (on)
    {
      nxsig_usleep(100000);
      putreg32(PIN_RUN, G2 + OMAP_GPIO_SET);
    }
#else
  putreg32(PIN_OFF, G1 + (on ? OMAP_GPIO_CLR : OMAP_GPIO_SET));
#endif
}

static int gps_open(FAR struct file *filep)
{
  nxmutex_lock(&g_lock);
  if (g_opens++ == 0)
    {
      uart_init();
      gps_power(true);
    }

  nxmutex_unlock(&g_lock);
  return OK;
}

static int gps_close(FAR struct file *filep)
{
  nxmutex_lock(&g_lock);
  if (--g_opens == 0)
    {
      up_disable_irq(OMAP_IRQ_UART1);
      wr(U_IER, 0);
      gps_power(false);
    }

  nxmutex_unlock(&g_lock);
  return OK;
}

static ssize_t gps_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  size_t n = 0;

  for (int i = 0; i < 5 && g_in == g_out; i++)
    {
      nxsig_usleep(20000);
    }

  nxmutex_lock(&g_lock);
  while (n < len && g_out != g_in)
    {
      buf[n++] = g_rx[g_out % RXSIZE];
      g_out++;
    }

  nxmutex_unlock(&g_lock);
  return n;
}

static ssize_t gps_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  nxmutex_lock(&g_lock);
  for (size_t i = 0; i < len; i++)
    {
      for (int k = 0; k < 2000 && (rd(U_LSR) & LSR_THRE) == 0; k++)
        {
          up_udelay(1);
        }

      wr(U_RHR, buf[i]);
    }

  nxmutex_unlock(&g_lock);
  return len;
}

static int gps_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  if (cmd != GPSIOC_BAUD || arg < 300 || arg > 921600)
    {
      return -EINVAL;
    }

  nxmutex_lock(&g_lock);
  up_disable_irq(OMAP_IRQ_UART1);
  uart_baud(arg);
  wr(U_IER, 0x05);
  up_enable_irq(OMAP_IRQ_UART1);
  nxmutex_unlock(&g_lock);
  return OK;
}

static const struct file_operations g_gps_fops =
{
  .open  = gps_open,
  .close = gps_close,
  .read  = gps_read,
  .write = gps_write,
  .ioctl = gps_ioctl,
};

int omap16xx_gps_initialize(void)
{
#ifdef CONFIG_ARCH_BOARD_NUVI200
  /* Both pins must be outputs, as the stock software leaves them */

  if ((getreg32(G2 + OMAP_GPIO_DIR) & (PIN_RUN | PIN_BOOT)) != 0)
    {
      return -ENODEV;
    }

#endif
  irq_attach(OMAP_IRQ_UART1, uart_isr, NULL);
  return register_driver("/dev/gps0", &g_gps_fops, 0666, NULL);
}
