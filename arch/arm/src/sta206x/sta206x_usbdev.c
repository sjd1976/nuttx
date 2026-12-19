/****************************************************************************
 * arch/arm/src/sta206x/sta206x_usbdev.c
 *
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

/* USB device controller driver for the Mentor MUSB (0x10200000, IRQ 60) on
 * the ST STA206X (Garmin nuvi 1390); a port of the nuvi 52's
 * mt3351_usbdev.c.
 *
 * Structure follows arch/risc-v/src/mpfs/mpfs_usb.c (same NuttX usbdev
 * interface, request queues, EP0 standard request handling), but the
 * register handling was rewritten for the plain MUSB programming model
 * (as Linux drivers/usb/musb does it):
 *
 *  - PIO only, full speed only, single-buffered FIFOs, no DMA,
 *  - EP0 state machine with a deferred ServicedRxPktRdy ("ackpend"), so a
 *    class driver's EP0 response or a STALL can still be attached to the
 *    SETUP's acknowledge,
 *  - endpoint CSR access through sta206x_ep_getreg16() & co, which use the
 *    INDEX register + indexed window (default) or the flat per-endpoint
 *    window (CONFIG_STA206X_USBDEV_FLATREGS), always with IRQs off so the
 *    ISR cannot change INDEX in the middle of an access,
 *  - write-zero-to-clear CSR bits are written as 1 in every
 *    read-modify-write unless they are meant to be cleared.
 *
 * Take-over from the m5 monitor: the monitor has powered the PHY and
 * enumerated as 1209:0002.  arm_usbinitialize() soft-disconnects
 * (POWER.SOFTCONN = 0), resets all endpoint/FIFO state and marks the
 * controller as owned (sta206x_usbcon.c then stops touching it).  The class
 * driver's DEV_CONNECT (pullup) sets SOFTCONN again, at least
 * CONFIG_STA206X_USBDEV_DISCONNECT_MS after the disconnect, and the host
 * re-enumerates the device with the NuttX class driver's descriptors.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <syslog.h>
#include <nuttx/wqueue.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/usbdev_trace.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/sta206x_usb.h"

/* 3.25 MHz MTU free-running counter counts DOWN: negate to count up */

#define STA206X_NOW_HZ        STA_MTU_HZ

/* Debug progress squares: 8x8 at the top of the 1390 framebuffer */

static void sta206x_fbdbg(int step, unsigned int rgb565)
{
  volatile uint16_t *fb = (volatile uint16_t *)getreg32(0x10120010);

  if ((uintptr_t)fb < 0x03e00000u || (uintptr_t)fb >= 0x04000000u)
    {
      return;
    }

  for (int y = 0; y < 8; y++)
    {
      for (int x = 0; x < 8; x++)
        {
          fb[y * 480 + step * 10 + x] = rgb565;
        }
    }
}

#ifdef CONFIG_STA206X_USBDEV

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_STA206X_USBDEV_DISCONNECT_MS
#  define CONFIG_STA206X_USBDEV_DISCONNECT_MS 100
#endif

#ifdef CONFIG_USBDEV_DUALSPEED
#  warning "STA206X USB: only full speed is implemented"
#endif

#define USB_BASE              STA_USB_BASE

/* Endpoint numbers 1..STA206X_NEPNUM-1 are usable in each direction.  The
 * Garmin loader uses EP1 OUT, EP2 IN, EP3 IN, so at least 1..3 exist.
 */

#define STA206X_NEPNUM         4                      /* EP0 + EP1..3 */
#define STA206X_NEPLIST        (1 + 2 * (STA206X_NEPNUM - 1))
#define EP0                   0
#define EP0_MAXPACKET         64

/* eplist[] index: 0 = EP0, 1..4 = OUT 1..4, 5..8 = IN 1..4 */

#define EPIDX_OUT(n)          (n)
#define EPIDX_IN(n)           ((STA206X_NEPNUM - 1) + (n))
#define EPIDX(eplog)          (USB_EPNO(eplog) == 0 ? 0 : \
                               (USB_ISEPIN(eplog) ? EPIDX_IN(USB_EPNO(eplog)) : \
                                EPIDX_OUT(USB_EPNO(eplog))))

/* FIFO RAM: EP0 owns 64 bytes at 0.  Each further endpoint/direction has a
 * fixed 64-byte slot: OUT n at 64 + 128 (n-1), IN n at that + 64.  Total
 * 64 + 4 * 128 = 576 bytes (the FIFO RAM size of this instance is unknown,
 * but the loader/monitor already use 0..255).
 */

#define FIFO_SLOT             64

/* nuvi1390: FIXED FIFOs (CONFIGDATA 0x02): EP1 rx 512 / tx 128, EP2/EP3
 * 16/16.  No FIFOSZ/FIFOADD writes; max packet limited per endpoint.
 */

#define FIFO_MAX(ep)          ((ep) == 1 ? 64 : 16)
#define FIFO_ADDR_OUT(n)      (64 + 128 * ((n) - 1))
#define FIFO_ADDR_IN(n)       (64 + 128 * ((n) - 1) + 64)

/* Trace error codes */

#define STA206X_TRACEERR_ALLOCFAIL         0x0001
#define STA206X_TRACEERR_BADCLEARFEATURE   0x0002
#define STA206X_TRACEERR_BADEPGETSTATUS    0x0003
#define STA206X_TRACEERR_BADEPNO           0x0004
#define STA206X_TRACEERR_BADEPTYPE         0x0005
#define STA206X_TRACEERR_BADSETADDRESS     0x0006
#define STA206X_TRACEERR_BADSETFEATURE     0x0007
#define STA206X_TRACEERR_BINDFAILED        0x0008
#define STA206X_TRACEERR_DISPATCHSTALL     0x0009
#define STA206X_TRACEERR_EP0SETUPSTALLED   0x000a
#define STA206X_TRACEERR_INVALIDCTRLREQ    0x000b
#define STA206X_TRACEERR_IRQREGISTRATION   0x000c
#define STA206X_TRACEERR_EP0BADSTATE       0x000d
#define STA206X_TRACEERR_EP0OUTSIZE        0x000e
#define STA206X_TRACEERR_EP0BADSETUP       0x000f
#define STA206X_TRACEERR_RXOVERFLOW        0x0010
#define STA206X_TRACEERR_BADMAXPACKET      0x0011

/* Trace interrupt codes */

#define STA206X_TRACEINTID_INTERRUPT       0x0001
#define STA206X_TRACEINTID_RESET           0x0002
#define STA206X_TRACEINTID_SUSPEND         0x0003
#define STA206X_TRACEINTID_RESUME          0x0004
#define STA206X_TRACEINTID_DISCONNECT      0x0005
#define STA206X_TRACEINTID_EP0             0x0006
#define STA206X_TRACEINTID_EPTX            0x0007
#define STA206X_TRACEINTID_EPRX            0x0008
#define STA206X_TRACEINTID_SETUP           0x0009
#define STA206X_TRACEINTID_SETADDRESS      0x000a
#define STA206X_TRACEINTID_DISPATCH        0x000b
#define STA206X_TRACEINTID_SETUPEND        0x000c
#define STA206X_TRACEINTID_SENTSTALL       0x000d

#ifdef CONFIG_ENDIAN_BIG
#  define LSB 1
#  define MSB 0
#else
#  define LSB 0
#  define MSB 1
#endif

#define sta206x_rqempty(q)     ((q)->head == NULL)
#define sta206x_rqpeek(q)      ((q)->head)

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum sta206x_ep0state_e
{
  EP0STATE_IDLE = 0,     /* Waiting for SETUP */
  EP0STATE_OUTDATA,      /* Receiving the OUT data stage */
  EP0STATE_WAITREQ,      /* SETUP dispatched, waiting for the class reply */
  EP0STATE_INDATA,       /* Sending the IN data stage */
  EP0STATE_STATUS,       /* DataEnd given, waiting for status completion */
  EP0STATE_STALLED       /* SendStall given */
};

enum sta206x_epstate_e
{
  EPSTATE_DISABLED = 0,
  EPSTATE_IDLE,
  EPSTATE_SENDING,       /* IN: a packet is in the FIFO */
  EPSTATE_STALLED
};

enum sta206x_devstate_e
{
  DEVSTATE_SUSPENDED = 0,
  DEVSTATE_POWERED,
  DEVSTATE_DEFAULT,
  DEVSTATE_ADDRESSED,
  DEVSTATE_CONFIGURED
};

struct sta206x_req_s
{
  struct usbdev_req_s req;           /* Standard USB request (must be first) */
  struct sta206x_req_s *flink;
  uint16_t inflight;                 /* IN: bytes in the FIFO now */
};

struct sta206x_rqhead_s
{
  struct sta206x_req_s *head;
  struct sta206x_req_s *tail;
};

struct sta206x_ep_s
{
  struct usbdev_ep_s ep;             /* Standard endpoint (must be first) */
  struct sta206x_usbdev_s *dev;
  struct sta206x_rqhead_s reqq;
  uint8_t epno;                      /* Physical endpoint number */
  uint8_t in:1;                      /* IN (TX) direction */
  uint8_t stalled:1;
  uint8_t pending:1;                 /* IN: stall after the queue drains */
  uint8_t txbusy:1;                  /* IN: inside a completion callback */
  uint8_t zlpsent:1;
  uint8_t rxwait:1;                  /* OUT: packet waits in FIFO, no request */
  volatile uint8_t epstate;
};

struct sta206x_usbdev_s
{
  struct usbdev_s usbdev;            /* Must be first */
  struct usbdevclass_driver_s *driver;

  struct usb_ctrlreq_s ctrl;         /* Last SETUP */
  uint8_t  ep0state;
  uint16_t ep0ackpend;               /* CSR0 bits still owed for the last RX */
  uint16_t ep0outlen;                /* OUT data stage: bytes received */
  uint8_t  devstate;
  uint8_t  prevstate;
  uint8_t  devaddr;
  uint8_t  setaddr:1;                /* FADDR to be written after status */
  uint8_t  selfpowered:1;
  uint8_t  softconn:1;
  uint16_t epavail;                  /* Bit set of free eplist[] entries */
  uint32_t disc_t0;                  /* free-run count when soft-disconnected */

  struct sta206x_ep_s eplist[STA206X_NEPLIST];

  uint8_t ep0out[EP0_MAXPACKET];     /* EP0 OUT data stage buffer */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  sta206x_ep_configure(struct usbdev_ep_s *ep,
                                const struct usb_epdesc_s *desc, bool last);
static int  sta206x_ep_disable(struct usbdev_ep_s *ep);
static struct usbdev_req_s *sta206x_ep_allocreq(struct usbdev_ep_s *ep);
static void sta206x_ep_freereq(struct usbdev_ep_s *ep,
                              struct usbdev_req_s *req);
#ifdef CONFIG_USBDEV_DMA
static void *sta206x_ep_allocbuffer(struct usbdev_ep_s *ep, uint16_t nbytes);
static void sta206x_ep_freebuffer(struct usbdev_ep_s *ep, void *buf);
#endif
static int  sta206x_ep_submit(struct usbdev_ep_s *ep,
                             struct usbdev_req_s *req);
static int  sta206x_ep_cancel(struct usbdev_ep_s *ep,
                             struct usbdev_req_s *req);
static int  sta206x_ep_stallresume(struct usbdev_ep_s *ep, bool resume);

static struct usbdev_ep_s *sta206x_allocep(struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype);
static void sta206x_freeep(struct usbdev_s *dev, struct usbdev_ep_s *ep);
static int  sta206x_getframe(struct usbdev_s *dev);
static int  sta206x_wakeup(struct usbdev_s *dev);
static int  sta206x_selfpowered(struct usbdev_s *dev, bool selfpowered);
static int  sta206x_pullup(struct usbdev_s *dev, bool enable);

static void sta206x_ep0_send(struct sta206x_usbdev_s *priv);
static void sta206x_ep_txstart(struct sta206x_ep_s *privep);
static void sta206x_ep_rxpoll(struct sta206x_ep_s *privep);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct sta206x_usbdev_s g_usbdev;

static const struct usbdev_epops_s g_epops =
{
  .configure   = sta206x_ep_configure,
  .disable     = sta206x_ep_disable,
  .allocreq    = sta206x_ep_allocreq,
  .freereq     = sta206x_ep_freereq,
#ifdef CONFIG_USBDEV_DMA
  .allocbuffer = sta206x_ep_allocbuffer,
  .freebuffer  = sta206x_ep_freebuffer,
#endif
  .submit      = sta206x_ep_submit,
  .cancel      = sta206x_ep_cancel,
  .stall       = sta206x_ep_stallresume,
};

static const struct usbdev_ops_s g_devops =
{
  .allocep     = sta206x_allocep,
  .freeep      = sta206x_freeep,
  .getframe    = sta206x_getframe,
  .wakeup      = sta206x_wakeup,
  .selfpowered = sta206x_selfpowered,
  .pullup      = sta206x_pullup,
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Set once this driver owns the MUSB: sta206x_usbcon.c then never touches
 * the controller again (its output goes to a RAM log instead).
 */

volatile int g_sta206x_usbdev_owned;

#ifdef CONFIG_STA206X_USBDEV_ONDEMAND
/* usbcon's interrupt enables at the take-over, restored at the hand-back */

static uint8_t  g_usbcon_intrusbe;
static uint16_t g_usbcon_intrtxe;
static uint16_t g_usbcon_intrrxe;

void sta206x_usbcon_resume(uint8_t intrusbe, uint16_t intrtxe,
                           uint16_t intrrxe);
#endif

/****************************************************************************
 * Debug log / event trace (uncached RAM at CONFIG_STA206X_USBDEV_LOGADDR)
 ****************************************************************************/

#define LOG_MAGIC         0x474f4c55            /* 'ULOG' */
#define LOG_HDR           ((volatile uint32_t *)CONFIG_STA206X_USBDEV_LOGADDR)
#define LOG_NEVT          512
#define LOG_EVT           ((volatile uint32_t *)(CONFIG_STA206X_USBDEV_LOGADDR + 0x20))
#define LOG_TEXT          ((volatile char *)(CONFIG_STA206X_USBDEV_LOGADDR + 0x1100))

/* Event codes (code << 24 | 24 bits of data) */

#define EVT_TAKEOVER      0x01   /* epinfo << 8 | raminfo */
#define EVT_REGISTER      0x02
#define EVT_PULLUP        0x03   /* enable */
#define EVT_IRQ           0x10   /* intrusb << 16 | intrtx & 0xff << 8 | intrrx & 0xff */
#define EVT_RESET         0x11
#define EVT_SUSPEND       0x12
#define EVT_RESUME        0x13
#define EVT_DISCONNECT    0x14
#define EVT_STORM         0x15   /* USB IRQ disabled by the storm guard */
#define EVT_EP0           0x20   /* ep0state << 16 | csr0 */
#define EVT_SETUP         0x21   /* type << 16 | req << 8 | value & 0xff */
#define EVT_SETUPLEN      0x22   /* (value >> 8) << 16 | wLength */
#define EVT_EP0STALL      0x23
#define EVT_EP0SUBMIT     0x24   /* req len */
#define EVT_CONFIGURE     0x30   /* in << 20 | epno << 16 | maxpacket */
#define EVT_TX            0x31   /* epno << 16 | txcsr */
#define EVT_RX            0x32   /* epno << 16 | count */
#define EVT_EPSTALL       0x33   /* in << 4 | epno */

static void sta206x_log_init(void)
{
  LOG_HDR[1] = 0;
  LOG_HDR[2] = CONFIG_STA206X_USBDEV_LOGSIZE;
  LOG_HDR[3] = 0;
  LOG_HDR[0] = LOG_MAGIC;
}

static void sta206x_evt(uint8_t code, uint32_t data)
{
  irqstate_t flags = up_irq_save();
  uint32_t n = LOG_HDR[3];

  LOG_EVT[2 * (n % LOG_NEVT)]     = 0u - getreg32(STA_FREERUN);
  LOG_EVT[2 * (n % LOG_NEVT) + 1] = ((uint32_t)code << 24) |
                                    (data & 0xffffff);
  LOG_HDR[3] = n + 1;
  up_irq_restore(flags);
}

/* Console text after the take-over (called by sta206x_usbcon.c). */

void sta206x_usbdev_log(const char *buf, size_t len)
{
  irqstate_t flags = up_irq_save();
  uint32_t head = LOG_HDR[1];

  while (len-- > 0)
    {
      LOG_TEXT[head % CONFIG_STA206X_USBDEV_LOGSIZE] = *buf++;
      head++;
    }

  LOG_HDR[1] = head;
  up_irq_restore(flags);
}

/****************************************************************************
 * Register access
 ****************************************************************************/

static inline uint8_t usb_getreg8(unsigned int off)
{
  return getreg8(USB_BASE + off);
}

static inline void usb_putreg8(uint8_t val, unsigned int off)
{
  putreg8(val, USB_BASE + off);
}

static inline uint16_t usb_getreg16(unsigned int off)
{
  return getreg16(USB_BASE + off);
}

static inline void usb_putreg16(uint16_t val, unsigned int off)
{
  putreg16(val, USB_BASE + off);
}

/* Endpoint CSRs (offsets MUSB_EP_* in the per-endpoint window).
 *
 * Indexed mode (default): INDEX = ep, then the window at +0x10.  Every
 * helper runs with IRQs disabled, so the ISR (which also writes INDEX)
 * cannot interleave; single core.  A sequence of helper calls does not
 * need to be atomic as each call selects INDEX itself.
 *
 * Flat mode (CONFIG_STA206X_USBDEV_FLATREGS): +0x100 + 0x10 * ep.
 */

#ifdef CONFIG_STA206X_USBDEV_FLATREGS
static inline uint16_t sta206x_ep_getreg16(uint8_t epno, unsigned int off)
{
  return getreg16(USB_BASE + MUSB_FLAT_BASE + MUSB_FLAT_STRIDE * epno + off);
}

static inline void sta206x_ep_putreg16(uint8_t epno, unsigned int off,
                                      uint16_t val)
{
  putreg16(val, USB_BASE + MUSB_FLAT_BASE + MUSB_FLAT_STRIDE * epno + off);
}
#else
static inline uint16_t sta206x_ep_getreg16(uint8_t epno, unsigned int off)
{
  irqstate_t flags = up_irq_save();
  uint16_t val;

  putreg8(epno, USB_BASE + MUSB_INDEX);
  val = getreg16(USB_BASE + MUSB_INDEXED_BASE + off);
  up_irq_restore(flags);
  return val;
}

static inline void sta206x_ep_putreg16(uint8_t epno, unsigned int off,
                                      uint16_t val)
{
  irqstate_t flags = up_irq_save();

  putreg8(epno, USB_BASE + MUSB_INDEX);
  putreg16(val, USB_BASE + MUSB_INDEXED_BASE + off);
  up_irq_restore(flags);
}
#endif

/* Atomic read-modify-write of an endpoint CSR.  wzc = bits of that
 * register that are cleared by writing 0; they are written as 1 unless
 * listed in 'clr'.
 */

static void sta206x_ep_modreg16(uint8_t epno, unsigned int off,
                               uint16_t wzc, uint16_t clr, uint16_t set)
{
  irqstate_t flags = up_irq_save();
  uint16_t val;

  val = sta206x_ep_getreg16(epno, off);
  val = ((val | wzc) & ~clr) | set;
  sta206x_ep_putreg16(epno, off, val);
  up_irq_restore(flags);
}

#define txcsr_get(ep)          sta206x_ep_getreg16(ep, MUSB_EP_TXCSR)
#define rxcsr_get(ep)          sta206x_ep_getreg16(ep, MUSB_EP_RXCSR)
#define txcsr_mod(ep, c, s)    sta206x_ep_modreg16(ep, MUSB_EP_TXCSR, \
                                                  MUSB_TXCSR_WZC_BITS, c, s)
#define rxcsr_mod(ep, c, s)    sta206x_ep_modreg16(ep, MUSB_EP_RXCSR, \
                                                  MUSB_RXCSR_WZC_BITS, c, s)
#define csr0_get()             sta206x_ep_getreg16(EP0, MUSB_EP_CSR0)
#define csr0_put(v)            sta206x_ep_putreg16(EP0, MUSB_EP_CSR0, v)

/* FIFO size/address registers are always indexed. */

static void __attribute__((unused))
sta206x_ep_fifoconfig(uint8_t epno, bool in, uint16_t addr,
                                 uint16_t size)
{
  irqstate_t flags = up_irq_save();
  uint8_t sz = 0;

  while ((8u << sz) < size)
    {
      sz++;
    }

  putreg8(epno, USB_BASE + MUSB_INDEX);
  if (in)
    {
      putreg8(MUSB_FIFOSZ_SZ(sz), USB_BASE + MUSB_TXFIFOSZ);
      putreg16(addr >> 3, USB_BASE + MUSB_TXFIFOADD);
    }
  else
    {
      putreg8(MUSB_FIFOSZ_SZ(sz), USB_BASE + MUSB_RXFIFOSZ);
      putreg16(addr >> 3, USB_BASE + MUSB_RXFIFOADD);
    }

  up_irq_restore(flags);
}

static void sta206x_fifo_write(uint8_t epno, const uint8_t *buf, size_t n)
{
  uintptr_t fifo = USB_BASE + MUSB_FIFO(epno);

  while (n-- > 0)
    {
      putreg8(*buf++, fifo);
    }
}

static void sta206x_fifo_read(uint8_t epno, uint8_t *buf, size_t n)
{
  uintptr_t fifo = USB_BASE + MUSB_FIFO(epno);

  while (n-- > 0)
    {
      *buf++ = getreg8(fifo);
    }
}

static void sta206x_fifo_drain(uint8_t epno, size_t n)
{
  uintptr_t fifo = USB_BASE + MUSB_FIFO(epno);

  while (n-- > 0)
    {
      (void)getreg8(fifo);
    }
}

static inline uint32_t sta206x_now(void)
{
  return 0u - getreg32(STA_FREERUN);      /* 3.25 MHz, made up-counting */
}

static void sta206x_wait_since(uint32_t t0, uint32_t ms)
{
  uint32_t ticks = (uint32_t)(((uint64_t)STA206X_NOW_HZ * ms) / 1000);

  while ((uint32_t)(sta206x_now() - t0) < ticks)
    {
    }
}

/****************************************************************************
 * Request queue helpers (callers hold IRQs off)
 ****************************************************************************/

static struct sta206x_req_s *sta206x_req_dequeue(struct sta206x_rqhead_s *q)
{
  struct sta206x_req_s *ret = q->head;

  if (ret != NULL)
    {
      q->head = ret->flink;
      if (q->head == NULL)
        {
          q->tail = NULL;
        }

      ret->flink = NULL;
    }

  return ret;
}

static void sta206x_req_enqueue(struct sta206x_rqhead_s *q,
                               struct sta206x_req_s *req)
{
  req->flink = NULL;
  if (q->head == NULL)
    {
      q->head = req;
      q->tail = req;
    }
  else
    {
      q->tail->flink = req;
      q->tail = req;
    }
}

static void sta206x_req_complete(struct sta206x_ep_s *privep, int16_t result)
{
  struct sta206x_req_s *privreq = sta206x_req_dequeue(&privep->reqq);

  if (privreq != NULL)
    {
      privreq->req.result = result;
      privreq->inflight   = 0;
      privep->zlpsent     = false;
      if (privep->epstate == EPSTATE_SENDING)
        {
          privep->epstate = EPSTATE_IDLE;
        }

      privreq->req.callback(&privep->ep, &privreq->req);
    }
}

static void sta206x_req_cancel(struct sta206x_ep_s *privep, int16_t result)
{
  while (!sta206x_rqempty(&privep->reqq))
    {
      usbtrace(TRACE_COMPLETE(privep->epno),
               sta206x_rqpeek(&privep->reqq)->req.xfrd);
      sta206x_req_complete(privep, result);
    }
}

/****************************************************************************
 * EP0
 ****************************************************************************/

/* Write the owed ServicedRxPktRdy (if any) together with 'bits'. */

static void sta206x_ep0_ack(struct sta206x_usbdev_s *priv, uint16_t bits)
{
  uint16_t v = priv->ep0ackpend | bits;

  priv->ep0ackpend = 0;
  if (v != 0)
    {
      csr0_put(v);
    }
}

static void sta206x_ep0_stall(struct sta206x_usbdev_s *priv)
{
  struct sta206x_ep_s *ep0 = &priv->eplist[EP0];

  usbtrace(TRACE_EPSTALL, EP0);
  sta206x_evt(EVT_EP0STALL, priv->ctrl.req);
  sta206x_req_cancel(ep0, -EPERM);
  sta206x_ep0_ack(priv, MUSB_CSR0_SENDSTALL);
  priv->ep0state = EP0STATE_STALLED;
}

/* Status-only response (no data stage, or after an OUT data stage). */

static void sta206x_ep0_status(struct sta206x_usbdev_s *priv)
{
  sta206x_ep0_ack(priv, MUSB_CSR0_DATAEND);
  priv->ep0state = EP0STATE_STATUS;
}

/* Send a short IN response generated by this driver (GET_STATUS). */

static void sta206x_ep0_respond(struct sta206x_usbdev_s *priv,
                               const uint8_t *buf, size_t len)
{
  sta206x_ep0_ack(priv, 0);                       /* ServicedRxPktRdy */
  sta206x_fifo_write(EP0, buf, len);
  csr0_put(MUSB_CSR0_TXPKTRDY | MUSB_CSR0_DATAEND);
  priv->ep0state = EP0STATE_STATUS;
}

/* Load the next IN data stage packet from the head EP0 request. */

static void sta206x_ep0_send(struct sta206x_usbdev_s *priv)
{
  struct sta206x_ep_s *ep0 = &priv->eplist[EP0];
  struct sta206x_req_s *privreq = sta206x_rqpeek(&ep0->reqq);
  uint16_t wlength = GETUINT16(priv->ctrl.len);
  size_t remaining;
  size_t n;
  bool last;

  if (privreq == NULL)
    {
      return;
    }

  remaining = privreq->req.len - privreq->req.xfrd;
  n = remaining > EP0_MAXPACKET ? EP0_MAXPACKET : remaining;

  sta206x_fifo_write(EP0, privreq->req.buf + privreq->req.xfrd, n);
  privreq->req.xfrd += n;

  /* A full packet that ends the request needs a ZLP after it only if the
   * host asked for more and the class wants short-packet termination.
   */

  last = n < EP0_MAXPACKET ||
         (privreq->req.xfrd == privreq->req.len &&
          !((privreq->req.flags & USBDEV_REQFLAGS_NULLPKT) != 0 &&
            privreq->req.len < wlength));

  if (last)
    {
      csr0_put(MUSB_CSR0_TXPKTRDY | MUSB_CSR0_DATAEND);
      priv->ep0state = EP0STATE_STATUS;
      usbtrace(TRACE_COMPLETE(EP0), privreq->req.xfrd);
      sta206x_req_complete(ep0, OK);
    }
  else
    {
      csr0_put(MUSB_CSR0_TXPKTRDY);
      priv->ep0state = EP0STATE_INDATA;
    }
}

static void sta206x_ep0_dispatch(struct sta206x_usbdev_s *priv)
{
  uint8_t *dataout = NULL;
  size_t outlen = 0;
  int ret;

  usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_DISPATCH), priv->ctrl.req);

  if (priv->driver == NULL)
    {
      sta206x_ep0_stall(priv);
      return;
    }

  if (USB_REQ_ISOUT(priv->ctrl.type) && GETUINT16(priv->ctrl.len) > 0)
    {
      dataout = priv->ep0out;
      outlen  = priv->ep0outlen;
    }

  /* The class driver normally answers synchronously with EP_SUBMIT on
   * EP0 (sta206x_ep_submit then gives the ack).  A later submit from
   * another context also works, as the ack stays owed in ep0ackpend.
   */

  priv->ep0state = EP0STATE_WAITREQ;
  ret = CLASS_SETUP(priv->driver, &priv->usbdev, &priv->ctrl,
                    dataout, outlen);
  if (ret < 0)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_DISPATCHSTALL), -ret);
      sta206x_ep0_stall(priv);
    }
}

static struct sta206x_ep_s *sta206x_ep_byaddr(struct sta206x_usbdev_s *priv,
                                            uint8_t addr)
{
  uint8_t epno = USB_EPNO(addr);

  if (epno >= STA206X_NEPNUM)
    {
      return NULL;
    }

  return &priv->eplist[EPIDX(addr)];
}

static int sta206x_ep_stall(struct sta206x_ep_s *privep);
static int sta206x_ep_resume(struct sta206x_ep_s *privep);

/* Handle a SETUP packet (priv->ctrl, and for OUT requests priv->ep0out). */

static void sta206x_ep0_setup(struct sta206x_usbdev_s *priv)
{
  struct sta206x_ep_s *privep;
  uint16_t value = GETUINT16(priv->ctrl.value);
  uint16_t index = GETUINT16(priv->ctrl.index);
  uint16_t len   = GETUINT16(priv->ctrl.len);
  uint8_t  recip = priv->ctrl.type & USB_REQ_RECIPIENT_MASK;
  uint8_t  resp[2];

  usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_SETUP), priv->ctrl.req);
  sta206x_evt(EVT_SETUP, ((uint32_t)priv->ctrl.type << 16) |
             ((uint32_t)priv->ctrl.req << 8) | (value & 0xff));
  sta206x_evt(EVT_SETUPLEN, ((uint32_t)(value >> 8) << 16) | len);
  uinfo("SETUP %02x %02x v=%04x i=%04x l=%u\n", priv->ctrl.type,
        priv->ctrl.req, value, index, len);

  if ((priv->ctrl.type & USB_REQ_TYPE_MASK) != USB_REQ_TYPE_STANDARD)
    {
      sta206x_ep0_dispatch(priv);
      return;
    }

  switch (priv->ctrl.req)
    {
      case USB_REQ_GETSTATUS:
        if (len != 2 || (priv->ctrl.type & USB_REQ_DIR_IN) == 0 ||
            value != 0)
          {
            usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADEPGETSTATUS), 0);
            sta206x_ep0_stall(priv);
            break;
          }

        resp[0] = 0;
        resp[1] = 0;
        if (recip == USB_REQ_RECIPIENT_ENDPOINT)
          {
            privep = sta206x_ep_byaddr(priv, index & 0xff);
            if (privep == NULL)
              {
                sta206x_ep0_stall(priv);
                break;
              }

            resp[0] = privep->stalled ? 1 : 0;
          }
        else if (recip == USB_REQ_RECIPIENT_DEVICE)
          {
            resp[0] = priv->selfpowered << USB_FEATURE_SELFPOWERED;
          }

        sta206x_ep0_respond(priv, resp, 2);
        break;

      case USB_REQ_CLEARFEATURE:
      case USB_REQ_SETFEATURE:
        if (recip != USB_REQ_RECIPIENT_ENDPOINT)
          {
            if (priv->ctrl.req == USB_REQ_SETFEATURE &&
                recip == USB_REQ_RECIPIENT_DEVICE &&
                value == USB_FEATURE_TESTMODE)
              {
                sta206x_ep0_status(priv);         /* accept, ignore */
              }
            else
              {
                sta206x_ep0_dispatch(priv);
              }

            break;
          }

        privep = sta206x_ep_byaddr(priv, index & 0xff);
        if (privep == NULL || value != USB_FEATURE_ENDPOINTHALT ||
            len != 0)
          {
            usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADCLEARFEATURE), 0);
            sta206x_ep0_stall(priv);
            break;
          }

        if (USB_EPNO(index) != EP0)
          {
            if (priv->ctrl.req == USB_REQ_SETFEATURE)
              {
                sta206x_ep_stall(privep);
              }
            else
              {
                sta206x_ep_resume(privep);
              }
          }

        sta206x_ep0_status(priv);
        break;

      case USB_REQ_SETADDRESS:
        if (recip != USB_REQ_RECIPIENT_DEVICE || index != 0 ||
            len != 0 || value > 127)
          {
            usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADSETADDRESS), 0);
            sta206x_ep0_stall(priv);
            break;
          }

        /* FADDR is written after the status stage completed. */

        usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_SETADDRESS), value);
        sta206x_fbdbg(25, 0x07ff);                /* cyan: SET_ADDRESS */
        priv->devaddr = value;
        priv->setaddr = true;
        sta206x_ep0_status(priv);
        break;

      case USB_REQ_SYNCHFRAME:
        sta206x_ep0_stall(priv);
        break;

      case USB_REQ_GETDESCRIPTOR:
      case USB_REQ_SETDESCRIPTOR:
      case USB_REQ_GETCONFIGURATION:
      case USB_REQ_SETCONFIGURATION:
      case USB_REQ_GETINTERFACE:
      case USB_REQ_SETINTERFACE:
        sta206x_ep0_dispatch(priv);
        break;

      default:
        usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_INVALIDCTRLREQ),
                 priv->ctrl.req);
        sta206x_ep0_stall(priv);
        break;
    }
}

/* EP0 interrupt (INTRTX bit 0). */

static void sta206x_ep0_interrupt(struct sta206x_usbdev_s *priv)
{
  struct sta206x_ep_s *ep0 = &priv->eplist[EP0];
  uint16_t csr = csr0_get();
  uint16_t count;

  usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_EP0), csr);
  sta206x_evt(EVT_EP0, ((uint32_t)priv->ep0state << 16) | csr);

  if (csr & MUSB_CSR0_SENTSTALL)
    {
      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_SENTSTALL), csr);
      csr0_put(0);                               /* clears SentStall */
      priv->ep0state   = EP0STATE_IDLE;
      priv->ep0ackpend = 0;
      csr = csr0_get();
    }

  if (csr & MUSB_CSR0_SETUPEND)
    {
      /* Host ended the control transfer early (or started a new one). */

      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_SETUPEND), csr);
      csr0_put(MUSB_CSR0_SVDSETUPEND);
      sta206x_req_cancel(ep0, -EPROTO);
      priv->ep0state   = EP0STATE_IDLE;
      priv->ep0ackpend = 0;
      csr = csr0_get();
    }

  switch (priv->ep0state)
    {
      case EP0STATE_INDATA:

        /* TxPktRdy cleared: next data packet. */

        if ((csr & MUSB_CSR0_TXPKTRDY) == 0)
          {
            sta206x_ep0_send(priv);
          }

        return;

      case EP0STATE_STATUS:

        /* Status stage complete. */

        if (priv->setaddr)
          {
            priv->setaddr = false;
            usb_putreg8(priv->devaddr, MUSB_FADDR);
            priv->devstate = priv->devaddr != 0 ? DEVSTATE_ADDRESSED :
                                                  DEVSTATE_DEFAULT;
          }

        priv->ep0state = EP0STATE_IDLE;
        break;                                   /* maybe a new SETUP too */

      case EP0STATE_OUTDATA:
        if (csr & MUSB_CSR0_RXPKTRDY)
          {
            uint16_t wlength = GETUINT16(priv->ctrl.len);

            count = sta206x_ep_getreg16(EP0, MUSB_EP_COUNT0) & 0x7f;
            if (priv->ep0outlen + count > wlength)
              {
                usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_EP0OUTSIZE), count);
                sta206x_fifo_drain(EP0, count);
                priv->ep0ackpend = MUSB_CSR0_SVDRXPKTRDY;
                sta206x_ep0_stall(priv);
                return;
              }

            sta206x_fifo_read(EP0, priv->ep0out + priv->ep0outlen, count);
            priv->ep0outlen += count;

            if (priv->ep0outlen >= wlength || count < EP0_MAXPACKET)
              {
                /* Complete: the class decides; ack goes with its reply. */

                priv->ep0ackpend = MUSB_CSR0_SVDRXPKTRDY;
                sta206x_ep0_setup(priv);
              }
            else
              {
                csr0_put(MUSB_CSR0_SVDRXPKTRDY);
              }
          }

        return;

      case EP0STATE_WAITREQ:

        /* Should not get here: the reply was not given yet. */

        usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_EP0BADSTATE), csr);
        return;

      case EP0STATE_STALLED:
      case EP0STATE_IDLE:
      default:
        priv->ep0state = EP0STATE_IDLE;
        break;
    }

  /* IDLE: a new SETUP? */

  if ((csr & MUSB_CSR0_RXPKTRDY) == 0)
    {
      return;
    }

  count = sta206x_ep_getreg16(EP0, MUSB_EP_COUNT0) & 0x7f;
  if (count != USB_SIZEOF_CTRLREQ)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_EP0BADSETUP), count);
      sta206x_fifo_drain(EP0, count);
      priv->ep0ackpend = MUSB_CSR0_SVDRXPKTRDY;
      sta206x_ep0_stall(priv);
      return;
    }

  sta206x_fifo_read(EP0, (uint8_t *)&priv->ctrl, USB_SIZEOF_CTRLREQ);

  /* A new SETUP aborts whatever EP0 was doing. */

  sta206x_req_cancel(ep0, -EPROTO);
  ep0->stalled     = false;
  priv->ep0outlen  = 0;
  priv->ep0ackpend = MUSB_CSR0_SVDRXPKTRDY;

  if (USB_REQ_ISOUT(priv->ctrl.type) && GETUINT16(priv->ctrl.len) > 0)
    {
      if (GETUINT16(priv->ctrl.len) > sizeof(priv->ep0out))
        {
          usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_EP0OUTSIZE),
                   GETUINT16(priv->ctrl.len));
          sta206x_ep0_stall(priv);
          return;
        }

      /* Receive the data stage first, then handle the request. */

      sta206x_ep0_ack(priv, 0);
      priv->ep0state = EP0STATE_OUTDATA;
      return;
    }

  sta206x_ep0_setup(priv);
}

/****************************************************************************
 * Data endpoints
 ****************************************************************************/

/* IN: start (or continue) the request at the head of the queue.  Called
 * with IRQs off and only when no packet is in the FIFO.
 */

static void sta206x_ep_txstart(struct sta206x_ep_s *privep)
{
  struct sta206x_req_s *privreq;
  uint8_t epno = privep->epno;
  size_t remaining;
  size_t n;

  while (privep->epstate == EPSTATE_IDLE && !privep->txbusy)
    {
      privreq = sta206x_rqpeek(&privep->reqq);
      if (privreq == NULL)
        {
          if (privep->pending)
            {
              sta206x_ep_stall(privep);
            }

          return;
        }

      remaining = privreq->req.len - privreq->req.xfrd;
      if (remaining == 0)
        {
          /* Done, unless a terminating ZLP is still owed: a zero-length
           * request, or a NULLPKT request ending on a full packet.
           */

          bool zlp = !privep->zlpsent &&
                     (privreq->req.len == 0 ||
                      ((privreq->req.flags & USBDEV_REQFLAGS_NULLPKT) != 0 &&
                       (privreq->req.len % privep->ep.maxpacket) == 0));

          if (!zlp)
            {
              usbtrace(TRACE_COMPLETE(epno), privreq->req.xfrd);
              privep->txbusy = true;
              sta206x_req_complete(privep, OK);
              privep->txbusy = false;
              continue;
            }

          privep->zlpsent = true;
          n = 0;
        }
      else
        {
          n = remaining > privep->ep.maxpacket ? privep->ep.maxpacket :
                                                 remaining;
          sta206x_fifo_write(epno, privreq->req.buf + privreq->req.xfrd, n);
        }

      usbtrace(TRACE_WRITE(epno), n);
      privreq->inflight = n;
      privep->epstate   = EPSTATE_SENDING;
      txcsr_mod(epno, MUSB_TXCSR_UNDERRUN, MUSB_TXCSR_TXPKTRDY);
    }
}

static void sta206x_ep_tx_interrupt(struct sta206x_usbdev_s *priv, int epno)
{
  struct sta206x_ep_s *privep = &priv->eplist[EPIDX_IN(epno)];
  struct sta206x_req_s *privreq;
  uint16_t csr = txcsr_get(epno);

  usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_EPTX), csr);
  sta206x_evt(EVT_TX, ((uint32_t)epno << 16) | csr);

  if (csr & (MUSB_TXCSR_SENTSTALL | MUSB_TXCSR_UNDERRUN))
    {
      txcsr_mod(epno, MUSB_TXCSR_SENTSTALL | MUSB_TXCSR_UNDERRUN, 0);
    }

  if (privep->epstate != EPSTATE_SENDING ||
      (csr & MUSB_TXCSR_TXPKTRDY) != 0)
    {
      return;
    }

  privreq = sta206x_rqpeek(&privep->reqq);
  if (privreq != NULL)
    {
      privreq->req.xfrd += privreq->inflight;
      privreq->inflight  = 0;
    }

  privep->epstate = EPSTATE_IDLE;
  sta206x_ep_txstart(privep);
}

/* OUT: move a waiting packet into the head request.  IRQs off. */

static void sta206x_ep_rxpoll(struct sta206x_ep_s *privep)
{
  struct sta206x_req_s *privreq;
  uint8_t epno = privep->epno;
  uint16_t csr;
  size_t room;
  size_t count;
  size_t n;

  for (; ; )
    {
      if (privep->epstate != EPSTATE_IDLE)
        {
          return;
        }

      csr = rxcsr_get(epno);
      if ((csr & MUSB_RXCSR_RXPKTRDY) == 0)
        {
          privep->rxwait = false;
          return;
        }

      privreq = sta206x_rqpeek(&privep->reqq);
      if (privreq == NULL)
        {
          /* Leave the packet in the FIFO; the host is NAKed until a read
           * request is submitted.
           */

          privep->rxwait = true;
          return;
        }

      privep->rxwait = false;
      count = sta206x_ep_getreg16(epno, MUSB_EP_RXCOUNT) & 0x1fff;
      room  = privreq->req.len - privreq->req.xfrd;
      n     = count > room ? room : count;

      usbtrace(TRACE_READ(epno), count);
      sta206x_evt(EVT_RX, ((uint32_t)epno << 16) | count);
      sta206x_fifo_read(epno, privreq->req.buf + privreq->req.xfrd, n);
      if (n < count)
        {
          usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_RXOVERFLOW), count - n);
          sta206x_fifo_drain(epno, count - n);
        }

      privreq->req.xfrd += n;

      /* Release the FIFO for the next packet. */

      rxcsr_mod(epno, MUSB_RXCSR_RXPKTRDY | MUSB_RXCSR_OVERRUN, 0);

      /* Complete on a short packet or when the next full packet would
       * not fit any more.
       */

      if (count < privep->ep.maxpacket ||
          privreq->req.len - privreq->req.xfrd < privep->ep.maxpacket)
        {
          usbtrace(TRACE_COMPLETE(epno), privreq->req.xfrd);
          sta206x_req_complete(privep, n < count ? -EOVERFLOW : OK);
        }
    }
}

static void sta206x_ep_rx_interrupt(struct sta206x_usbdev_s *priv, int epno)
{
  struct sta206x_ep_s *privep = &priv->eplist[EPIDX_OUT(epno)];
  uint16_t csr = rxcsr_get(epno);

  usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_EPRX), csr);

  if (csr & MUSB_RXCSR_SENTSTALL)
    {
      rxcsr_mod(epno, MUSB_RXCSR_SENTSTALL, 0);
    }

  if (privep->epstate == EPSTATE_IDLE)
    {
      sta206x_ep_rxpoll(privep);
    }
}

/****************************************************************************
 * Endpoint operations
 ****************************************************************************/

static int sta206x_ep_stall(struct sta206x_ep_s *privep)
{
  irqstate_t flags = up_irq_save();
  uint8_t epno = privep->epno;

  if (epno == EP0)
    {
      sta206x_ep0_stall(privep->dev);
    }
  else if (privep->epstate != EPSTATE_DISABLED)
    {
      usbtrace(TRACE_EPSTALL, epno);
      sta206x_evt(EVT_EPSTALL, ((uint32_t)privep->in << 4) | epno);
      if (privep->in)
        {
          sta206x_req_cancel(privep, -EPERM);
          txcsr_mod(epno, 0, MUSB_TXCSR_SENDSTALL);
        }
      else
        {
          rxcsr_mod(epno, 0, MUSB_RXCSR_SENDSTALL);
        }

      privep->epstate = EPSTATE_STALLED;
      privep->stalled = true;
      privep->pending = false;
    }

  up_irq_restore(flags);
  return OK;
}

static int sta206x_ep_resume(struct sta206x_ep_s *privep)
{
  irqstate_t flags = up_irq_save();
  uint8_t epno = privep->epno;

  usbtrace(TRACE_EPRESUME, epno);

  if (epno != EP0 && privep->epstate != EPSTATE_DISABLED)
    {
      /* Clearing a halt always resets the data toggle. */

      if (privep->in)
        {
          txcsr_mod(epno, MUSB_TXCSR_SENDSTALL | MUSB_TXCSR_SENTSTALL,
                    MUSB_TXCSR_CLRDATATOG);
        }
      else
        {
          rxcsr_mod(epno, MUSB_RXCSR_SENDSTALL | MUSB_RXCSR_SENTSTALL,
                    MUSB_RXCSR_CLRDATATOG);
        }

      privep->stalled = false;
      privep->pending = false;
      if (privep->epstate == EPSTATE_STALLED)
        {
          privep->epstate = EPSTATE_IDLE;
        }

      if (privep->in)
        {
          sta206x_ep_txstart(privep);
        }
      else
        {
          sta206x_ep_rxpoll(privep);
        }
    }

  up_irq_restore(flags);
  return OK;
}

static int sta206x_ep_configure(struct usbdev_ep_s *ep,
                               const struct usb_epdesc_s *desc, bool last)
{
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  struct sta206x_usbdev_s *priv = privep->dev;
  uint16_t maxpacket = GETUINT16(desc->mxpacketsize);
  uint8_t  eptype = desc->attr & USB_EP_ATTR_XFERTYPE_MASK;
  uint8_t  epno = USB_EPNO(desc->addr);
  bool     in = USB_ISEPIN(desc->addr);
  irqstate_t flags;

  usbtrace(TRACE_EPCONFIGURE, epno);
  uinfo("EP%d %s type=%d maxpacket=%u\n", epno, in ? "IN" : "OUT",
        eptype, maxpacket);

  if (epno == EP0 || epno >= STA206X_NEPNUM || epno != privep->epno ||
      in != privep->in)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADEPNO), epno);
      return -EINVAL;
    }

  if (maxpacket == 0 || maxpacket > FIFO_MAX(epno))
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADMAXPACKET), maxpacket);
      return -EINVAL;
    }

  if (eptype == USB_EP_ATTR_XFER_CONTROL)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADEPTYPE), eptype);
      return -EINVAL;
    }

  sta206x_evt(EVT_CONFIGURE, ((uint32_t)in << 20) | ((uint32_t)epno << 16) |
             maxpacket);
  flags = up_irq_save();

  privep->ep.eplog     = desc->addr;
  privep->ep.maxpacket = maxpacket;
  privep->stalled      = false;
  privep->pending      = false;
  privep->zlpsent      = false;
  privep->txbusy       = false;
  privep->rxwait       = false;

  if (in)
    {
      uint16_t csr = MUSB_TXCSR_MODE | MUSB_TXCSR_CLRDATATOG;

      sta206x_ep_putreg16(epno, MUSB_EP_TXMAXP, maxpacket);
      if (txcsr_get(epno) & MUSB_TXCSR_FIFONOTEMPTY)
        {
          csr |= MUSB_TXCSR_FLUSHFIFO;
        }

      if (eptype == USB_EP_ATTR_XFER_ISOC)
        {
          csr |= MUSB_TXCSR_ISO;
        }

      sta206x_ep_putreg16(epno, MUSB_EP_TXCSR, csr);
      usb_putreg16(usb_getreg16(MUSB_INTRTXE) | (1 << epno), MUSB_INTRTXE);
    }
  else
    {
      uint16_t csr = MUSB_RXCSR_CLRDATATOG;

      sta206x_ep_putreg16(epno, MUSB_EP_RXMAXP, maxpacket);
      if (rxcsr_get(epno) & MUSB_RXCSR_RXPKTRDY)
        {
          csr |= MUSB_RXCSR_FLUSHFIFO;
        }

      if (eptype == USB_EP_ATTR_XFER_ISOC)
        {
          csr |= MUSB_RXCSR_ISO;
        }

      sta206x_ep_putreg16(epno, MUSB_EP_RXCSR, csr);
      usb_putreg16(usb_getreg16(MUSB_INTRRXE) | (1 << epno), MUSB_INTRRXE);
    }

  privep->epstate = EPSTATE_IDLE;

  if (last)
    {
      priv->devstate = DEVSTATE_CONFIGURED;
      sta206x_fbdbg(26, 0x07e0);                  /* green: configured */
    }

  up_irq_restore(flags);
  return OK;
}

static void sta206x_ep_reset(struct sta206x_ep_s *privep)
{
  uint8_t epno = privep->epno;

  if (epno != EP0)
    {
      if (privep->in)
        {
          usb_putreg16(usb_getreg16(MUSB_INTRTXE) & ~(1 << epno),
                       MUSB_INTRTXE);
          if (txcsr_get(epno) & MUSB_TXCSR_FIFONOTEMPTY)
            {
              sta206x_ep_putreg16(epno, MUSB_EP_TXCSR,
                                 MUSB_TXCSR_FLUSHFIFO);
            }

          sta206x_ep_putreg16(epno, MUSB_EP_TXCSR, 0);
        }
      else
        {
          usb_putreg16(usb_getreg16(MUSB_INTRRXE) & ~(1 << epno),
                       MUSB_INTRRXE);
          if (rxcsr_get(epno) & MUSB_RXCSR_RXPKTRDY)
            {
              sta206x_ep_putreg16(epno, MUSB_EP_RXCSR,
                                 MUSB_RXCSR_FLUSHFIFO);
            }

          sta206x_ep_putreg16(epno, MUSB_EP_RXCSR, 0);
        }

      privep->epstate = EPSTATE_DISABLED;
    }

  sta206x_req_cancel(privep, -ESHUTDOWN);

  privep->stalled = false;
  privep->pending = false;
  privep->zlpsent = false;
  privep->txbusy  = false;
  privep->rxwait  = false;
}

static int sta206x_ep_disable(struct usbdev_ep_s *ep)
{
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  irqstate_t flags;

  usbtrace(TRACE_EPDISABLE, privep->epno);

  flags = up_irq_save();
  sta206x_ep_reset(privep);
  up_irq_restore(flags);
  return OK;
}

static struct usbdev_req_s *sta206x_ep_allocreq(struct usbdev_ep_s *ep)
{
  struct sta206x_req_s *privreq;

  privreq = kmm_zalloc(sizeof(struct sta206x_req_s));
  if (privreq == NULL)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_ALLOCFAIL), 0);
      return NULL;
    }

  return &privreq->req;
}

static void sta206x_ep_freereq(struct usbdev_ep_s *ep,
                              struct usbdev_req_s *req)
{
  kmm_free(req);
}

#ifdef CONFIG_USBDEV_DMA
static void *sta206x_ep_allocbuffer(struct usbdev_ep_s *ep, uint16_t nbytes)
{
  return kmm_malloc(nbytes);
}

static void sta206x_ep_freebuffer(struct usbdev_ep_s *ep, void *buf)
{
  kmm_free(buf);
}
#endif

static int sta206x_ep_submit(struct usbdev_ep_s *ep,
                            struct usbdev_req_s *req)
{
  struct sta206x_req_s *privreq = (struct sta206x_req_s *)req;
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  struct sta206x_usbdev_s *priv = privep->dev;
  irqstate_t flags;
  int ret = OK;

  DEBUGASSERT(req != NULL && req->callback != NULL && req->buf != NULL);
  usbtrace(TRACE_EPSUBMIT, privep->epno);

  if (priv->driver == NULL)
    {
      return -ESHUTDOWN;
    }

  req->result       = -EINPROGRESS;
  req->xfrd         = 0;
  privreq->inflight = 0;

  flags = up_irq_save();

  if (privep->epno == EP0)
    {
      /* Reply to the SETUP being handled. */

      sta206x_evt(EVT_EP0SUBMIT, req->len);

      if (priv->ep0state != EP0STATE_WAITREQ)
        {
          usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_EP0BADSTATE),
                   priv->ep0state);
          ret = -EBUSY;
        }
      else if (USB_REQ_ISIN(priv->ctrl.type) &&
               GETUINT16(priv->ctrl.len) > 0)
        {
          if (req->len > GETUINT16(priv->ctrl.len))
            {
              req->len = GETUINT16(priv->ctrl.len);
            }

          sta206x_req_enqueue(&privep->reqq, privreq);
          usbtrace(TRACE_INREQQUEUED(EP0), req->len);
          sta206x_ep0_ack(priv, 0);               /* ServicedRxPktRdy */
          sta206x_ep0_send(priv);
        }
      else
        {
          /* OUT or no data stage: the request only acknowledges. */

          sta206x_ep0_status(priv);
          req->result = OK;
          req->callback(ep, req);
        }
    }
  else if (privep->epstate == EPSTATE_DISABLED)
    {
      ret = -ESHUTDOWN;
    }
  else if (privep->in)
    {
      sta206x_req_enqueue(&privep->reqq, privreq);
      usbtrace(TRACE_INREQQUEUED(privep->epno), req->len);
      if (privep->epstate == EPSTATE_IDLE && !privep->stalled &&
          !privep->pending)
        {
          sta206x_ep_txstart(privep);
        }
    }
  else
    {
      sta206x_req_enqueue(&privep->reqq, privreq);
      usbtrace(TRACE_OUTREQQUEUED(privep->epno), req->len);
      if (privep->epstate == EPSTATE_IDLE)
        {
          sta206x_ep_rxpoll(privep);
        }
    }

  up_irq_restore(flags);
  return ret;
}

static int sta206x_ep_cancel(struct usbdev_ep_s *ep, struct usbdev_req_s *req)
{
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  struct sta206x_req_s *privreq = (struct sta206x_req_s *)req;
  struct sta206x_req_s *prev = NULL;
  struct sta206x_req_s *cur;
  irqstate_t flags;

  usbtrace(TRACE_EPCANCEL, privep->epno);

  flags = up_irq_save();

  /* The head of an IN queue may have a packet in the FIFO; leave it, the
   * class driver will get its completion.  Remove any other match.
   */

  for (cur = privep->reqq.head; cur != NULL; prev = cur, cur = cur->flink)
    {
      if (cur == privreq)
        {
          if (prev == NULL && privep->in &&
              privep->epstate == EPSTATE_SENDING)
            {
              break;
            }

          if (prev == NULL)
            {
              privep->reqq.head = cur->flink;
            }
          else
            {
              prev->flink = cur->flink;
            }

          if (privep->reqq.tail == cur)
            {
              privep->reqq.tail = prev;
            }

          cur->flink = NULL;
          cur->req.result = -EAGAIN;
          cur->req.callback(ep, &cur->req);
          break;
        }
    }

  up_irq_restore(flags);
  return OK;
}

static int sta206x_ep_stallresume(struct usbdev_ep_s *ep, bool resume)
{
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  irqstate_t flags;

  if (resume)
    {
      return sta206x_ep_resume(privep);
    }

  /* An IN endpoint with queued data stalls after the queue drained. */

  flags = up_irq_save();
  if (privep->epno != EP0 && privep->in &&
      !sta206x_rqempty(&privep->reqq))
    {
      privep->pending = true;
      up_irq_restore(flags);
      return OK;
    }

  up_irq_restore(flags);
  return sta206x_ep_stall(privep);
}

/****************************************************************************
 * Device operations
 ****************************************************************************/

static struct usbdev_ep_s *sta206x_allocep(struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)dev;
  irqstate_t flags;
  int first;
  int last;
  int idx;

  epno = USB_EPNO(epno);
  if (epno >= STA206X_NEPNUM)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADEPNO), epno);
      return NULL;
    }

  if (epno > 0)
    {
      first = last = in ? EPIDX_IN(epno) : EPIDX_OUT(epno);
    }
  else
    {
      first = in ? EPIDX_IN(1) : EPIDX_OUT(1);
      last  = in ? EPIDX_IN(STA206X_NEPNUM - 1) :
                   EPIDX_OUT(STA206X_NEPNUM - 1);
    }

  flags = up_irq_save();
  for (idx = first; idx <= last; idx++)
    {
      if (priv->epavail & (1 << idx))
        {
          priv->epavail &= ~(1 << idx);
          up_irq_restore(flags);
          return &priv->eplist[idx].ep;
        }
    }

  up_irq_restore(flags);
  usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BADEPNO), epno);
  return NULL;
}

static void sta206x_freeep(struct usbdev_s *dev, struct usbdev_ep_s *ep)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)dev;
  struct sta206x_ep_s *privep = (struct sta206x_ep_s *)ep;
  int idx = privep - priv->eplist;
  irqstate_t flags;

  if (idx > 0 && idx < STA206X_NEPLIST)
    {
      flags = up_irq_save();
      priv->epavail |= 1 << idx;
      up_irq_restore(flags);
    }
}

static int sta206x_getframe(struct usbdev_s *dev)
{
  return usb_getreg16(MUSB_FRAME) & 0x7ff;
}

static int sta206x_wakeup(struct usbdev_s *dev)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)dev;
  irqstate_t flags = up_irq_save();
  uint8_t power;

  usbtrace(TRACE_DEVWAKEUP, 0);
  if (priv->devstate == DEVSTATE_SUSPENDED)
    {
      /* Remote wakeup: drive resume for ~10 ms. */

      power = usb_getreg8(MUSB_POWER);
      usb_putreg8(power | MUSB_POWER_RESUME, MUSB_POWER);
      up_irq_restore(flags);
      up_mdelay(10);
      flags = up_irq_save();
      usb_putreg8(usb_getreg8(MUSB_POWER) & ~MUSB_POWER_RESUME, MUSB_POWER);
    }

  up_irq_restore(flags);
  return OK;
}

static int sta206x_selfpowered(struct usbdev_s *dev, bool selfpowered)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)dev;

  usbtrace(TRACE_DEVSELFPOWERED, (uint16_t)selfpowered);
  priv->selfpowered = selfpowered;
  return OK;
}

static int sta206x_pullup(struct usbdev_s *dev, bool enable)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)dev;
  irqstate_t flags;
  uint8_t power;

  usbtrace(TRACE_DEVPULLUP, (uint16_t)enable);
  sta206x_evt(EVT_PULLUP, enable);

  if (enable)
    {
      if (priv->softconn)
        {
          return OK;                             /* already connected */
        }

      /* Keep the host-visible disconnect long enough for the host to
       * notice it (the monitor was connected before the take-over).
       */

      if (!up_interrupt_context())
        {
          sta206x_wait_since(priv->disc_t0,
                            CONFIG_STA206X_USBDEV_DISCONNECT_MS);
        }

      flags = up_irq_save();
      power = usb_getreg8(MUSB_POWER);
      power &= ~(MUSB_POWER_HSENAB | MUSB_POWER_RESUME |
                 MUSB_POWER_RESET | MUSB_POWER_ENSUSPEND);
      usb_putreg8(power | MUSB_POWER_SOFTCONN, MUSB_POWER);
      sta206x_fbdbg(23, 0x07e0);                  /* green: D+ pull-up on */
      priv->softconn = true;
      up_irq_restore(flags);
    }
  else
    {
      flags = up_irq_save();
      usb_putreg8(usb_getreg8(MUSB_POWER) & ~MUSB_POWER_SOFTCONN,
                  MUSB_POWER);
      priv->softconn = false;
      priv->disc_t0  = sta206x_now();
      up_irq_restore(flags);
    }

  return OK;
}

/****************************************************************************
 * Interrupt handling
 ****************************************************************************/

/* true if the host had addressed/configured us (also while suspended) */

static bool sta206x_wasattached(struct sta206x_usbdev_s *priv)
{
  return priv->devstate >= DEVSTATE_ADDRESSED ||
         (priv->devstate == DEVSTATE_SUSPENDED &&
          priv->prevstate >= DEVSTATE_ADDRESSED);
}

/* Bring all endpoints back to the post-reset state.  IRQs off. */

static void sta206x_usbreset(struct sta206x_usbdev_s *priv)
{
  int idx;

  /* Abort EP0 and all data endpoints */

  for (idx = 0; idx < STA206X_NEPLIST; idx++)
    {
      sta206x_ep_reset(&priv->eplist[idx]);
    }

  usb_putreg8(0, MUSB_FADDR);
  priv->devaddr    = 0;
  priv->setaddr    = false;
  priv->ep0state   = EP0STATE_IDLE;
  priv->ep0ackpend = 0;
  priv->ep0outlen  = 0;
  priv->devstate   = DEVSTATE_DEFAULT;

  priv->usbdev.speed     = USB_SPEED_FULL;
  priv->usbdev.dualspeed = 0;

  /* EP0 interrupt only; data endpoints are enabled when configured.  The
   * USB bus reset restores INTRUSBE defaults in some MUSB versions, so
   * write it again (keep SOF off: 1 kHz of useless interrupts).
   */

  usb_putreg16(1, MUSB_INTRTXE);
  usb_putreg16(0, MUSB_INTRRXE);
  usb_putreg8(MUSB_INTR_SUSPEND | MUSB_INTR_RESUME | MUSB_INTR_RESET |
              MUSB_INTR_DISCONNECT, MUSB_INTRUSBE);
}

static int sta206x_usb_interrupt(int irq, void *context, void *arg)
{
  struct sta206x_usbdev_s *priv = (struct sta206x_usbdev_s *)arg;
  uint8_t  usb;
  uint16_t tx;
  uint16_t rx;
  int epno;

  /* All three are read-to-clear and this MUSB raises the IRQ line for
   * endpoint events even when the enables are 0: always read all three.
   */

  usb = usb_getreg8(MUSB_INTRUSB);
  tx  = usb_getreg16(MUSB_INTRTX);
  rx  = usb_getreg16(MUSB_INTRRX);

  usbtrace(TRACE_INTENTRY(STA206X_TRACEINTID_INTERRUPT), usb);
  sta206x_evt(EVT_IRQ, ((uint32_t)usb << 16) | ((tx & 0xff) << 8) |
             (rx & 0xff));

  /* Storm guard: more than 20000 interrupts within one second means the
   * line is stuck (e.g. a source this driver does not clear): give up on
   * the USB interrupt rather than hanging the system.
   */

  {
    static uint32_t t0;
    static uint32_t n;
    uint32_t now = sta206x_now();

    if ((uint32_t)(now - t0) > STA206X_NOW_HZ)
      {
        t0 = now;
        n  = 0;
      }
    else if (++n > 20000)
      {
        up_disable_irq(STA206X_IRQ_USB);
        sta206x_evt(EVT_STORM, usb);
        return OK;
      }
  }

  if (usb & MUSB_INTR_RESET)
    {
      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_RESET), 0);
      sta206x_evt(EVT_RESET, usb_getreg8(MUSB_POWER));
      {
        static int nrst;
        sta206x_fbdbg(24, (++nrst & 1) ? 0xf81f : 0x001f); /* bus reset */
      }

      if (priv->driver != NULL && sta206x_wasattached(priv))
        {
          CLASS_DISCONNECT(priv->driver, &priv->usbdev);
        }

      sta206x_usbreset(priv);

      /* Everything else latched before the reset is stale. */

      usbtrace(TRACE_INTEXIT(STA206X_TRACEINTID_INTERRUPT), usb);
      return OK;
    }

  if (usb & MUSB_INTR_RESUME)
    {
      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_RESUME), 0);
      sta206x_evt(EVT_RESUME, priv->devstate);
      if (priv->devstate == DEVSTATE_SUSPENDED)
        {
          priv->devstate = priv->prevstate;
          if (priv->driver != NULL)
            {
              CLASS_RESUME(priv->driver, &priv->usbdev);
            }
        }
    }

  if (tx & 1)
    {
      sta206x_ep0_interrupt(priv);
    }

  for (epno = 1; epno < STA206X_NEPNUM; epno++)
    {
      if ((tx & (1 << epno)) &&
          priv->eplist[EPIDX_IN(epno)].epstate != EPSTATE_DISABLED)
        {
          sta206x_ep_tx_interrupt(priv, epno);
        }

      if ((rx & (1 << epno)) &&
          priv->eplist[EPIDX_OUT(epno)].epstate != EPSTATE_DISABLED)
        {
          sta206x_ep_rx_interrupt(priv, epno);
        }
    }

  if (usb & MUSB_INTR_SUSPEND)
    {
      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_SUSPEND), 0);
      sta206x_evt(EVT_SUSPEND, priv->devstate);
      if (priv->devstate != DEVSTATE_SUSPENDED &&
          priv->devstate >= DEVSTATE_DEFAULT)
        {
          priv->prevstate = priv->devstate;
          priv->devstate  = DEVSTATE_SUSPENDED;
          if (priv->driver != NULL)
            {
              CLASS_SUSPEND(priv->driver, &priv->usbdev);
            }
        }
    }

  if (usb & MUSB_INTR_DISCONNECT)
    {
      usbtrace(TRACE_INTDECODE(STA206X_TRACEINTID_DISCONNECT), 0);
      sta206x_evt(EVT_DISCONNECT, priv->devstate);
      if (priv->driver != NULL && sta206x_wasattached(priv))
        {
          CLASS_DISCONNECT(priv->driver, &priv->usbdev);
        }

      sta206x_usbreset(priv);
      priv->devstate = DEVSTATE_POWERED;
    }

  usbtrace(TRACE_INTEXIT(STA206X_TRACEINTID_INTERRUPT), usb);
  return OK;
}

/****************************************************************************
 * Initialization
 ****************************************************************************/

static void sta206x_sw_setup(struct sta206x_usbdev_s *priv)
{
  int idx;

  memset(priv, 0, sizeof(*priv));
  priv->usbdev.ops   = &g_devops;
  priv->usbdev.ep0   = &priv->eplist[EP0].ep;
  priv->usbdev.speed = USB_SPEED_UNKNOWN;
  priv->devstate     = DEVSTATE_POWERED;
  priv->prevstate    = DEVSTATE_POWERED;
  priv->epavail      = ((1 << STA206X_NEPLIST) - 1) & ~1;

  for (idx = 0; idx < STA206X_NEPLIST; idx++)
    {
      struct sta206x_ep_s *privep = &priv->eplist[idx];

      privep->ep.ops = &g_epops;
      privep->dev    = priv;
      if (idx == 0)
        {
          privep->epno = 0;
          privep->in   = false;
          privep->ep.maxpacket = EP0_MAXPACKET;
          privep->epstate = EPSTATE_IDLE;
        }
      else if (idx < EPIDX_IN(1))
        {
          privep->epno = idx;
          privep->in   = false;
          privep->ep.maxpacket = FIFO_MAX(privep->epno);
        }
      else
        {
          privep->epno = idx - (STA206X_NEPNUM - 1);
          privep->in   = true;
          privep->ep.maxpacket = FIFO_MAX(privep->epno);
        }

      privep->ep.eplog = privep->in ? (USB_DIR_IN | privep->epno) :
                                      privep->epno;
    }
}

/* Take the controller away from the m5 monitor: soft-disconnect and
 * put every endpoint/FIFO back into a clean state.  The USB IRQ stays disabled
 * until a class driver registers.
 */

static void sta206x_hw_takeover(struct sta206x_usbdev_s *priv)
{
  irqstate_t flags = up_irq_save();
  uint8_t epinfo;
  uint8_t raminfo;
  int epno;

#ifdef CONFIG_STA206X_USBDEV_ONDEMAND
  static bool logged;

  if (!logged)
    {
      sta206x_log_init();
      logged = true;
    }

  g_usbcon_intrusbe = usb_getreg8(MUSB_INTRUSBE);
  g_usbcon_intrtxe  = usb_getreg16(MUSB_INTRTXE);
  g_usbcon_intrrxe  = usb_getreg16(MUSB_INTRRXE);
#else
  sta206x_log_init();
#endif
  g_sta206x_usbdev_owned = 1;                     /* usbcon: hands off */

  up_disable_irq(STA206X_IRQ_USB);

  usb_putreg8(usb_getreg8(MUSB_POWER) &
              ~(MUSB_POWER_SOFTCONN | MUSB_POWER_HSENAB), MUSB_POWER);
  priv->softconn = false;
  priv->disc_t0  = sta206x_now();

  usb_putreg8(0, MUSB_INTRUSBE);
  usb_putreg16(0, MUSB_INTRTXE);
  usb_putreg16(0, MUSB_INTRRXE);
  usb_putreg8(0, MUSB_FADDR);

  /* EP0: drop anything half-done */

  if (csr0_get() & (MUSB_CSR0_RXPKTRDY | MUSB_CSR0_TXPKTRDY))
    {
      csr0_put(MUSB_CSR0_FLUSHFIFO);
    }

  for (epno = 1; epno < STA206X_NEPNUM; epno++)
    {
      if (txcsr_get(epno) & MUSB_TXCSR_FIFONOTEMPTY)
        {
          sta206x_ep_putreg16(epno, MUSB_EP_TXCSR, MUSB_TXCSR_FLUSHFIFO);
        }

      sta206x_ep_putreg16(epno, MUSB_EP_TXCSR, MUSB_TXCSR_CLRDATATOG);
      sta206x_ep_putreg16(epno, MUSB_EP_TXCSR, 0);

      if (rxcsr_get(epno) & MUSB_RXCSR_RXPKTRDY)
        {
          sta206x_ep_putreg16(epno, MUSB_EP_RXCSR, MUSB_RXCSR_FLUSHFIFO);
        }

      sta206x_ep_putreg16(epno, MUSB_EP_RXCSR, MUSB_RXCSR_CLRDATATOG);
      sta206x_ep_putreg16(epno, MUSB_EP_RXCSR, 0);
    }

  usb_putreg8(0, MUSB_INDEX);

  (void)usb_getreg8(MUSB_INTRUSB);               /* clear latched flags */
  (void)usb_getreg16(MUSB_INTRTX);
  (void)usb_getreg16(MUSB_INTRRX);

  epinfo  = usb_getreg8(MUSB_EPINFO);
  raminfo = usb_getreg8(MUSB_RAMINFO);

  sta206x_evt(EVT_TAKEOVER, ((uint32_t)epinfo << 8) | raminfo);
  up_irq_restore(flags);

  uinfo("MUSB take-over: hwvers=%04x epinfo=%02x raminfo=%02x\n",
        usb_getreg16(MUSB_HWVERS), epinfo, raminfo);
  UNUSED(epinfo);
  UNUSED(raminfo);
}

static void sta206x_hw_setup(struct sta206x_usbdev_s *priv)
{
  irqstate_t flags = up_irq_save();

  sta206x_usbreset(priv);
  priv->devstate = DEVSTATE_POWERED;

  (void)usb_getreg8(MUSB_INTRUSB);
  (void)usb_getreg16(MUSB_INTRTX);
  (void)usb_getreg16(MUSB_INTRRX);

  up_enable_irq(STA206X_IRQ_USB);
  up_irq_restore(flags);
}

static void sta206x_hw_shutdown(struct sta206x_usbdev_s *priv)
{
  irqstate_t flags;

  sta206x_pullup(&priv->usbdev, false);

  flags = up_irq_save();
  up_disable_irq(STA206X_IRQ_USB);
  usb_putreg8(0, MUSB_INTRUSBE);
  usb_putreg16(0, MUSB_INTRTXE);
  usb_putreg16(0, MUSB_INTRRXE);
  priv->usbdev.speed = USB_SPEED_UNKNOWN;
  up_irq_restore(flags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Enumeration watchdog: the USB link is our only way in.  If the host has
 * not configured the device 20 s after a class driver registered (bad
 * descriptors, endpoint trouble...), restart through the normal reset path
 * so the unit returns to the monitor; the event log at
 * CONFIG_STA206X_USBDEV_LOGADDR survives and tells what happened.
 */

#ifdef CONFIG_STA206X_USBDEV_ENUMWDT
static struct work_s g_enum_work;

static void sta206x_enum_check(FAR void *arg)
{
  if (g_usbdev.devstate != DEVSTATE_CONFIGURED)
    {
      sta206x_fbdbg(27, 0xf800);                  /* red: enum watchdog */
      syslog(LOG_ERR, "usbdev: not configured by the host after 20 s - "
             "restarting\n");
      up_mdelay(100);
      up_systemreset();
    }
}
#endif

int usbdev_register(struct usbdevclass_driver_s *driver)
{
  struct sta206x_usbdev_s *priv = &g_usbdev;
  int ret;

  usbtrace(TRACE_DEVREGISTER, 0);
  DEBUGASSERT(driver != NULL && driver->ops != NULL);

  if (priv->driver != NULL)
    {
      return -EBUSY;
    }

  /* Hook up the driver, then let it bind; the class driver's bind ends
   * with DEV_CONNECT -> sta206x_pullup(true).  The IRQ must be live by
   * then.
   */

#ifdef CONFIG_STA206X_USBDEV_ONDEMAND
  if (!g_sta206x_usbdev_owned)
    {
      sta206x_hw_takeover(priv);                  /* usbcon -> class driver */
    }
#endif

  priv->driver = driver;
  sta206x_fbdbg(21, 0xffe0);                      /* yellow: usbdev_register */
  sta206x_evt(EVT_REGISTER, 0);
#ifdef CONFIG_STA206X_USBDEV_ENUMWDT
  work_queue(HPWORK, &g_enum_work, sta206x_enum_check, NULL, SEC2TICK(20));
#endif
  sta206x_hw_setup(priv);

  ret = CLASS_BIND(driver, &priv->usbdev);
  sta206x_fbdbg(22, ret == OK ? 0x07e0 : 0xf800); /* bind ok / failed */
  if (ret != OK)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_BINDFAILED), (uint16_t)-ret);
      sta206x_hw_shutdown(priv);
      priv->driver = NULL;
    }

  return ret;
}

int usbdev_unregister(struct usbdevclass_driver_s *driver)
{
  struct sta206x_usbdev_s *priv = &g_usbdev;
  irqstate_t flags;
  int idx;

  usbtrace(TRACE_DEVUNREGISTER, 0);
  if (driver != priv->driver)
    {
      return -EINVAL;
    }

  sta206x_hw_shutdown(priv);

  flags = up_irq_save();
  for (idx = 0; idx < STA206X_NEPLIST; idx++)
    {
      sta206x_ep_reset(&priv->eplist[idx]);
    }

  up_irq_restore(flags);

  CLASS_UNBIND(driver, &priv->usbdev);

  flags = up_irq_save();
  priv->driver = NULL;
  up_irq_restore(flags);

#ifdef CONFIG_STA206X_USBDEV_ONDEMAND
  /* Give the controller back to usbcon: stay disconnected long enough for
   * the host to notice, then usbcon connects as 1209:0002 again.
   */

  if (!up_interrupt_context())
    {
      sta206x_wait_since(priv->disc_t0,
                         CONFIG_STA206X_USBDEV_DISCONNECT_MS < 300 ? 300 :
                         CONFIG_STA206X_USBDEV_DISCONNECT_MS);
    }

  flags = up_irq_save();
  up_disable_irq(STA206X_IRQ_USB);
  usb_putreg8(0, MUSB_INTRUSBE);
  usb_putreg16(0, MUSB_INTRTXE);
  usb_putreg16(0, MUSB_INTRRXE);
  sta206x_evt(EVT_TAKEOVER, 0xffff);              /* hand-back marker */
  g_sta206x_usbdev_owned = 0;
  sta206x_usbcon_resume(g_usbcon_intrusbe, g_usbcon_intrtxe,
                        g_usbcon_intrrxe);
  up_irq_restore(flags);
#endif

  return OK;
}

void arm_usbinitialize(void)
{
  struct sta206x_usbdev_s *priv = &g_usbdev;

  usbtrace(TRACE_DEVINIT, 0);
  sta206x_fbdbg(16, 0xffff);                      /* white: usb init */

  sta206x_sw_setup(priv);
#ifndef CONFIG_STA206X_USBDEV_ONDEMAND
  sta206x_hw_takeover(priv);                      /* else: at usbdev_register */
#endif

  if (irq_attach(STA206X_IRQ_USB, sta206x_usb_interrupt, priv) != 0)
    {
      usbtrace(TRACE_DEVERROR(STA206X_TRACEERR_IRQREGISTRATION),
               STA206X_IRQ_USB);
    }
}

void arm_usbuninitialize(void)
{
  struct sta206x_usbdev_s *priv = &g_usbdev;

  usbtrace(TRACE_DEVUNINIT, 0);

  if (priv->driver != NULL)
    {
      usbdev_unregister(priv->driver);
    }

  up_disable_irq(STA206X_IRQ_USB);
  irq_detach(STA206X_IRQ_USB);
}

#endif /* CONFIG_STA206X_USBDEV */
