/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_udc.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OMAP1 USB device controller, polled: EP0 + bulk EP1 OUT / EP1 IN.  Taken
 * from baremetal/nuvi350/monitor/udc.h (registers per TI SPRU761A); included
 * by omap16xx_usbcon.c only.  The monitor has already attached to the bus.
 ****************************************************************************/

#define UDC(o)        (*(volatile uint16_t *)(0xfffb4000u + (o)))
#define UDC_DATA8     (*(volatile uint8_t *)0xfffb4008u)
#define EP_NUM        UDC(0x04)
#define  SETUP_SEL    0x40
#define  EP_SEL       0x20
#define  EP_DIN       0x10
#define UDC_DATA      UDC(0x08)
#define UDC_CTRL      UDC(0x0c)
#define  C_CLR_HALT   0x80
#define  C_FIFO_EN    0x04
#define  C_CLR_EP     0x02
#define  C_RESET_EP   0x01
#define STAT_FLG      UDC(0x10)
#define  S_STALL      0x20
#define  S_ACK        0x08
#define  S_FIFO_EN    0x04
#define  S_EMPTY      0x02
#define  S_FULL       0x01
#define RXFSTAT       UDC(0x14)
#define SYSCON1       UDC(0x18)
#define  CFG_LOCK     0x100
#define  PULLUP       0x01
#define SYSCON2       UDC(0x1c)
#define  STALL_CMD    0x20
#define  DEV_CFG      0x08
#define  CLR_CFG      0x04
#define DEVSTAT       UDC(0x20)
#define  D_RESET      0x20
#define SOF           UDC(0x24)
#define IRQ_EN        UDC(0x28)
#define DMA_IRQ_EN    UDC(0x2c)
#define IRQ_SRC       UDC(0x30)
#define  I_EPN_RX     0x20
#define  I_EPN_TX     0x10
#define  I_DS_CHG     0x08
#define  I_SETUP      0x04
#define  I_EP0_RX     0x02
#define  I_EP0_TX     0x01
#define EPN_STAT      UDC(0x34)
#define EP_RXCFG(n)   UDC(0x80 + 4 * (n))
#define EP_TXCFG(n)   UDC(0xc0 + 4 * (n))
#define OTG_SYSCON1   (*(volatile uint32_t *)0xfffb0404u)
#define OTG_SYSCON2   (*(volatile uint32_t *)0xfffb0408u)
#define OTG_CTRL      (*(volatile uint32_t *)0xfffb040cu)

static const uint8_t dev_desc[18] = {
  18, 1, 0x10, 0x01, 0xff, 0, 0, 64, 0x09, 0x12, 0x04, 0x00, 0x00, 0x01, 0, 0, 0, 1 };  /* 1209:0004 */
static const uint8_t cfg_desc[32] = {
  9, 2, 32, 0, 1, 1, 0, 0x80, 50,
  9, 4, 0, 0, 2, 0xff, 0, 0, 0,
  7, 5, 0x81, 2, 64, 0, 0,
  7, 5, 0x01, 2, 64, 0, 0 };
static const uint8_t zeros[2] = {0, 0};

static uint32_t ticks(void) { return getreg32(OMAP_SYNC32K); }       /* counts up, 32768 Hz */

static int configured = 0, ep0_in = 0, tx_busy = 0;
static const uint8_t *tx_ptr = 0;
static unsigned tx_left = 0;
static unsigned n_attach = 0;

static void ep_settle(void) { (void)EPN_STAT; (void)EPN_STAT; }   /* EP_SEL needs 6 clocks before it is cleared */

static void fifo_put(const uint8_t *p, unsigned n)
{
  for (; n >= 2; n -= 2, p += 2) UDC_DATA = (uint16_t)(p[0] | p[1] << 8);
  if (n) UDC_DATA8 = *p;
}
static unsigned fifo_get(uint8_t *p)                          /* endpoint selected; returns the packet length */
{
  uint16_t st = STAT_FLG;
  unsigned n = st & S_EMPTY ? 0 : st & S_FULL ? 64 : RXFSTAT & 0x7f, i = 0;
  if (n > 64) n = 64;
  for (; i + 2 <= n; i += 2) { uint16_t v = UDC_DATA; p[i] = (uint8_t)v; p[i + 1] = (uint8_t)(v >> 8); }
  if (i < n) p[i] = UDC_DATA8;
  return n;
}

/* EP0: send the next data packet, or a zero-length status packet */
static void ep0_tx(void)
{
  unsigned n = tx_left > 64 ? 64 : tx_left;
  EP_NUM = EP_SEL | EP_DIN;
  UDC_CTRL = C_CLR_EP;
  fifo_put(tx_ptr, n);
  tx_ptr += n; tx_left -= n;
  UDC_CTRL = C_FIFO_EN;
  ep_settle();
  EP_NUM = EP_DIN;
}
static void ep0_reply(const uint8_t *d, unsigned len, unsigned want)
{ tx_ptr = d; tx_left = len < want ? len : want; ep0_tx(); }

static void ep1_init(void)
{
  EP_NUM = 1 | EP_SEL | EP_DIN; UDC_CTRL = C_RESET_EP; ep_settle(); EP_NUM = 1 | EP_DIN;
  EP_NUM = 1 | EP_SEL;          UDC_CTRL = C_RESET_EP; ep_settle(); EP_NUM = 1;
  UDC_CTRL = C_FIFO_EN;                                       /* ready for the first OUT packet */
  tx_busy = 0;
}

static void setup_packet(void)
{
  uint16_t w[4];
  unsigned tries = 0;
  do {
    EP_NUM = SETUP_SEL;
    for (unsigned i = 0; i < 4; i++) w[i] = UDC_DATA;
    EP_NUM = 0;
  } while ((IRQ_SRC & I_SETUP) && ++tries < 8);           /* never hang on a flag that sticks */
  ep0_in = (w[0] & 0x80) != 0;
  tx_left = 0;
  /* SET_ADDRESS is decoded by the controller itself and never gets here. */
  switch (w[0]) {
  case 0x0680:                                                /* GET_DESCRIPTOR */
    if (w[1] == 0x0100) { ep0_reply(dev_desc, sizeof dev_desc, w[3]); return; }
    if (w[1] == 0x0200) { ep0_reply(cfg_desc, sizeof cfg_desc, w[3]); return; }
    break;
  case 0x0900:                                                /* SET_CONFIGURATION */
    if (w[1] > 1) break;
    configured = w[1];
    SYSCON2 = configured ? DEV_CFG : CLR_CFG;
    if (configured) { ep1_init(); }
    ep0_reply(zeros, 0, 0);
    return;
  case 0x0880: { static const uint8_t c[2] = {0, 1}; ep0_reply(c + configured, 1, w[3]); return; }
  case 0x0080: case 0x0081: case 0x0082: ep0_reply(zeros, 2, w[3]); return;       /* GET_STATUS */
  case 0x0b01: if (w[1] == 0) { ep0_reply(zeros, 0, 0); return; } break;          /* SET_INTERFACE 0 */
  case 0x0102:                                                /* CLEAR_FEATURE(ENDPOINT_HALT) */
    if (w[1] == 0 && configured && (w[2] & 0x7f) == 1) ep1_init();
    ep0_reply(zeros, 0, 0);
    return;
  }
  SYSCON2 = STALL_CMD;
}

/* Reset + control endpoint. Bulk data is left alone, so it may be called from inside a transfer. */
static void ep0_poll(void)
{
  uint16_t src = IRQ_SRC;
  if (src & I_DS_CHG) {
    if (DEVSTAT & D_RESET) { configured = 0; tx_left = 0; tx_busy = 0; }
    IRQ_SRC = I_DS_CHG;
  }
  uint16_t done = src & (I_EP0_TX | I_EP0_RX);
  if (done) IRQ_SRC = done;                                   /* clear before the FIFO is enabled again */
  if (src & I_SETUP) { setup_packet(); return; }              /* a new SETUP cancels older stages */
  if (done & I_EP0_TX) {
    EP_NUM = EP_SEL | EP_DIN;
    uint16_t st = STAT_FLG;
    ep_settle();
    EP_NUM = EP_DIN;
    if (st & S_STALL) UDC_CTRL = C_CLR_HALT;
    else if ((st & S_ACK) && ep0_in) {
      if (tx_left) ep0_tx();
      else {                                                  /* data sent: accept the OUT status stage */
        EP_NUM = EP_SEL; UDC_CTRL = C_CLR_EP; UDC_CTRL = C_FIFO_EN; ep_settle(); EP_NUM = 0;
      }
    }
  }
  if (done & I_EP0_RX) {
    EP_NUM = EP_SEL;
    uint16_t st = STAT_FLG;
    ep_settle();
    EP_NUM = 0;
    if (st & S_STALL) UDC_CTRL = C_CLR_HALT;
  }
}

/* EP1 is only selected when its interrupt flag is up, or for a new IN packet while the endpoint is
 * idle. Selecting an armed endpoint to poll its status can clear an event the hardware is just
 * posting (SPRU761A 3.11); p2 did that and the controller stopped answering the bus. */
static int ep1_recv(uint8_t *p)                               /* returns the packet length, or -1 */
{
  if (!configured || !(IRQ_SRC & I_EPN_RX)) return -1;
  IRQ_SRC = I_EPN_RX;
  EP_NUM = 1 | EP_SEL;
  int n = -1;
  if (!(STAT_FLG & S_FIFO_EN)) n = (int)fifo_get(p);          /* off = a packet was accepted */
  ep_settle();
  EP_NUM = 1;                                                 /* clears ACK */
  if (n >= 0) UDC_CTRL = C_FIFO_EN;
  return n;
}

static int ep1_tx_idle(void)
{
  if (!tx_busy) return 1;
  if (!(IRQ_SRC & I_EPN_TX)) return 0;
  IRQ_SRC = I_EPN_TX;
  EP_NUM = 1 | EP_SEL | EP_DIN;
  uint16_t st = STAT_FLG;
  ep_settle();
  EP_NUM = 1 | EP_DIN;
  if (!(st & S_FIFO_EN)) tx_busy = 0;
  return !tx_busy;
}
static void ep1_send(const uint8_t *p, unsigned n)            /* only when ep1_tx_idle() */
{
  EP_NUM = 1 | EP_SEL | EP_DIN;
  fifo_put(p, n);
  UDC_CTRL = C_FIFO_EN;
  ep_settle();
  EP_NUM = 1 | EP_DIN;
  tx_busy = 1;
}

static void udc_setup(void)                                   /* set up from scratch, attach */
{
  IRQ_EN = 0; DMA_IRQ_EN = 0; UDC(0x40) = 0; UDC(0x44) = 0;   /* polled, no DMA */
  for (unsigned i = 1; i < 16; i++) { EP_RXCFG(i) = 0; EP_TXCFG(i) = 0; }
  EP_RXCFG(1) = 0x8000 | 0x3000 | (72 / 8);
  EP_TXCFG(1) = 0x8000 | 0x3000 | (136 / 8);
  IRQ_SRC = 0x7bf & ~I_SETUP;
  SYSCON2 = CLR_CFG;
  OTG_CTRL = OTG_CTRL | 0x00040000u;                          /* B session valid */
  configured = 0; tx_busy = 0; tx_left = 0;
  n_attach++;
  SYSCON1 = CFG_LOCK | PULLUP;
}

/* Reattach when a configured link has had no new USB frame for 2 s, or none was configured for 10 s. */
/* GPIO2.11: 1 = external power on the nuvi 350, 0 on the nuvi 200 */

#ifdef CONFIG_ARCH_BOARD_NUVI200
#  define USB_POWER (((*(volatile uint32_t *)0xfffbec2c >> 11) & 1) == 0)
#else
#  define USB_POWER (((*(volatile uint32_t *)0xfffbec2c >> 11) & 1) != 0)
#endif

/* From the tick interrupt, so it never waits: 250 ms detached between two
 * calls.  Without a cable there is nothing to repair.
 */

static void udc_watch(void)
{
  static uint32_t t_ok = 0;
  static uint32_t t_off = 0;
  static uint16_t frame = 0;
  static unsigned attach = 0;
  static int off = 0;
  static int nocable = 0;
  uint32_t now = ticks();
  uint16_t f = SOF & 0x7ff;
  if (off) {
    if (now - t_off < OMAP_SYNC32K_HZ / 4) return;
    off = 0; t_ok = now;
    udc_setup();
    return;
  }
  if (!USB_POWER) { nocable = 1; return; }
  if (attach != n_attach) { attach = n_attach; t_ok = now; }
  if (configured && f != frame) { frame = f; t_ok = now; }
  if (nocable || now - t_ok > (configured ? 2 : 10) * OMAP_SYNC32K_HZ) {
    nocable = 0; off = 1; t_off = now;
    configured = 0;
    SYSCON1 = 0;                                              /* detach */
  }
}
