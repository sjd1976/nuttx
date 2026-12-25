/****************************************************************************
 * arch/arm/src/sta206x/sta206x_bc5.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * CSR BlueCore5-Multimedia (Bluetooth + the speaker codec on this unit,
 * board audio type 3) on UART3 0x101fe000, BCSP 115200 8E1, no flow
 * control; reset = GPIO53 (bank 0x101e5000 bit 21), HIGH = held in reset.
 * Live-proven sequence; see docs/nuvi1390_bluetooth.md.
 *
 * A kernel thread owns the UART: BCSP link establishment (SYNC/CONF, and
 * again whenever the chip restarts), acks for the chip's reliable packets.
 * Reliable sends are stop-and-wait with retransmit.  On top:
 *   sta206x_bc5_bccmd()  BCCMD (channel 2), synchronous
 *   sta206x_bc5_vm()     RoadTunes VM messages (channel 13), synchronous
 *   /dev/btvm            raw VM messages for user space (phone app, "bt")
 *
 * Bring-up (thread, ~6 s after boot): reset pulse, link, Garmin's audio PS
 * keys into the RAM store ONLY (stores 0x0008: volatile, lost at the next
 * reset - this chip's flash holds different values), BCCMD warm reset,
 * re-link, 3 s settle, VM power-on.  Persistent PS stores are never
 * written.  /dev/bc5 (read) = one status line.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <syslog.h>
#include <stdint.h>
#include <stdbool.h>

#include <nuttx/arch.h>
#include <nuttx/kthread.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/semaphore.h>
#include <nuttx/irq.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <nuttx/fs/fs.h>
#include <nuttx/poll.h>
#ifdef CONFIG_CRYPTO_RANDOM_POOL
#  include <nuttx/random.h>
#endif

#include "arm_internal.h"
#include "chip.h"
#include "sta206x_bc5.h"

#define U          0x101fe000u
#define U_DR       (U + 0x00)
#define U_RSR      (U + 0x04)
#define U_FR       (U + 0x18)
#define U_IBRD     (U + 0x24)
#define U_FBRD     (U + 0x28)
#define U_LCRH     (U + 0x2c)
#define U_CR       (U + 0x30)
#define U_IFLS     (U + 0x34)
#define U_IMSC     (U + 0x38)
#define U_ICR      (U + 0x44)
#define DR_OE      (1u << 11)                    /* a byte before this one was lost */
#define INT_RX     0x50u                         /* RX level, RX timeout */
#define FR_RXFE    (1u << 4)
#define FR_TXFF    (1u << 5)

#define GPIO1      0x101e5000u
#define RST        (1u << 21)                    /* GPIO53 */

#define TICKS_MS   (STA_MTU_HZ / 1000)

/* Received VM (channel 13) messages for /dev/btvm, oldest dropped. */

#define VMQ_N      16
#define VMQ_SZ     128

static uint8_t  g_vmq[VMQ_N][VMQ_SZ];
static uint8_t  g_vmq_len[VMQ_N];
static uint32_t g_vmq_w;
static uint32_t g_vmq_r;
static uint32_t g_vmq_drop;

/* Received SPP (channel 13 sub-type 0x02) raw byte stream for /dev/btspp. */

#define SPP_RX_SZ   4096
#define SPP_TX_MAX  96
#define SPP_POLL_N  2

static uint8_t  g_spp_rx[SPP_RX_SZ];
static uint32_t g_spp_w;
static uint32_t g_spp_r;
static uint32_t g_spp_drop;
static uint32_t g_spp_rx_bytes;
static uint32_t g_spp_tx_bytes;
static sem_t    g_spp_sem = SEM_INITIALIZER(0);
static FAR struct pollfd_s *g_spp_fds[SPP_POLL_N];

/* Diagnostics: packets per BCSP channel, and the last few packets on
 * channels this driver does not consume (anything but 0/1/2/13), e.g.
 * HCI events on 5 if the chip expects a host stack.
 */

#define OTH_N        8
#define OTH_SZ       24
static uint32_t g_chrx[16];
static uint32_t g_oth_w;
static uint8_t  g_oth_ch[OTH_N];
static uint16_t g_oth_len[OTH_N];
static uint8_t  g_oth[OTH_N][OTH_SZ];
static char     g_psline[160];                /* last "ps" read, for cat */
static sem_t    g_vmq_sem = SEM_INITIALIZER(0);

static const uint8_t SYNC[4]  = { 0xda, 0xdc, 0xed, 0xed };
static const uint8_t SYNCR[4] = { 0xac, 0xaf, 0xef, 0xee };
static const uint8_t CONF[4]  = { 0xad, 0xef, 0xac, 0xed };
static const uint8_t CONFR[4] = { 0xde, 0xad, 0xd0, 0xd0 };

static struct
{
  mutex_t  txlock;                               /* UART TX */
  mutex_t  reqlock;                              /* one request at a time */
  volatile int state;                            /* 0 sync, 1 conf, 2 up */
  volatile uint32_t links;                       /* link-ups so far */
  uint8_t  txseq;                                /* our next reliable seq */
  uint8_t  rxack;                                /* next seq expected from the chip */
  volatile uint8_t peer_ack;                     /* chip's ack field */
  uint16_t bcseq;

  /* last BCCMD response */

  volatile uint16_t bc_seq;
  uint8_t  bc_resp[256];                       /* PS GETREQ: 10 + 2*(3+72) B */
  volatile int bc_len;

  /* last VM (ch13) message */

  volatile uint32_t vm_n;

  /* reply that sta206x_bc5_vm() waits for: caught in handle(), because an
   * event right behind it would overwrite vm_msg before the waiter looks
   */

  volatile uint16_t vm_want;                     /* 0 = none */
  volatile bool vm_got;
  uint16_t vm_status;
  uint8_t  vm_msg[VMQ_SZ];
  volatile int vm_len;

  volatile int phase;                            /* bring-up progress */
  volatile int err;
  uint32_t rx_frames;
  uint32_t rx_bad;
  uint32_t tx_retx;
} g_bc5 =
{
  .txlock  = NXMUTEX_INITIALIZER,
  .reqlock = NXMUTEX_INITIALIZER,
  .bcseq   = 1,
};

/* RX state (thread only) */

static uint8_t g_rb[300];
static int g_rn;
static bool g_esc;

/* UART bytes, moved out of the 16-byte FIFO by the interrupt (and by the RX
 * thread, which also takes over if the interrupt turns out not to work).
 */

#define RING_SZ        1024                    /* power of 2, ~90 ms */
#define IRQ_EMPTY_MAX  64

static uint8_t g_ring[RING_SZ];
static volatile uint32_t g_ring_w;
static volatile uint32_t g_ring_r;
static volatile uint32_t g_ring_drop;
static volatile uint32_t g_overrun;            /* UART FIFO overruns */
static volatile uint32_t g_irqs;
static volatile bool g_irq_off;
static volatile bool g_rx_wait;
static sem_t g_rx_sem = SEM_INITIALIZER(0);

static uint32_t elapsed(uint32_t t0)
{
  return t0 - getreg32(STA_FREERUN);
}

static void link_reset(void);
static void vmq_put(const uint8_t *p, int k);
static void spp_put(const uint8_t *p, int n);

static void tx(uint8_t c)
{
  while (getreg32(U_FR) & FR_TXFF);
  putreg32(c, U_DR);
}

static void txs(uint8_t c)
{
  if (c == 0xc0)
    {
      tx(0xdb);
      tx(0xdc);
    }
  else if (c == 0xdb)
    {
      tx(0xdb);
      tx(0xdd);
    }
  else
    {
      tx(c);
    }
}

/* Caller holds txlock.  rel: reliable with sequence 'seq'. */

static void send_raw(int chan, bool rel, uint8_t seq, const uint8_t *p,
                     int len)
{
  uint8_t h[4];

  h[0] = (rel ? (seq & 7) | 0x80 : 0) | ((g_bc5.rxack & 7) << 3);
  h[1] = chan | ((len & 15) << 4);
  h[2] = len >> 4;
  h[3] = ~(h[0] + h[1] + h[2]);
  tx(0xc0);
  for (int i = 0; i < 4; i++)
    {
      txs(h[i]);
    }

  for (int i = 0; i < len; i++)
    {
      txs(p[i]);
    }

  tx(0xc0);
}

static void send_unrel(int chan, const uint8_t *p, int len)
{
  nxmutex_lock(&g_bc5.txlock);
  send_raw(chan, false, 0, p, len);
  nxmutex_unlock(&g_bc5.txlock);
}

/* Reliable, stop-and-wait: retransmit every 250 ms until the chip's ack
 * field moves past our sequence number.
 */

static int send_rel(int chan, const uint8_t *p, int len)
{
  uint8_t seq;
  uint32_t links;

  nxmutex_lock(&g_bc5.txlock);
  links = g_bc5.links;
  if (g_bc5.state != 2)
    {
      nxmutex_unlock(&g_bc5.txlock);
      return -ENOTCONN;
    }

  seq = g_bc5.txseq++;
  send_raw(chan, true, seq, p, len);
  nxmutex_unlock(&g_bc5.txlock);

  for (int tries = 0; tries < 8; tries++)
    {
      for (int i = 0; i < 25; i++)
        {
          /* state: the chip restarted and the link is not up again yet;
           * our packet belongs to the old link, so stop sending it.
           */

          if (g_bc5.links != links || g_bc5.state != 2)
            {
              return -ECONNRESET;
            }

          if (g_bc5.peer_ack == ((seq + 1) & 7))
            {
              return OK;
            }

          nxsig_usleep(10000);
        }

      nxmutex_lock(&g_bc5.txlock);
      send_raw(chan, true, seq, p, len);
      nxmutex_unlock(&g_bc5.txlock);
      g_bc5.tx_retx++;
    }

  link_reset();                                  /* peer gone: re-sync */
  return -ETIMEDOUT;
}

static void link_reset(void)
{
  g_bc5.state = 0;
  g_bc5.txseq = 0;
  g_bc5.rxack = 0;
  g_bc5.peer_ack = 0;
}

static void handle(int n)
{
  uint8_t *h = g_rb;
  uint8_t *p = g_rb + 4;
  bool rel = h[0] >> 7;
  int seq = h[0] & 7;
  int chan = h[1] & 15;
  int len = (h[1] >> 4) | (h[2] << 4);

  if (((h[0] + h[1] + h[2] + h[3]) & 0xff) != 0xff || 4 + len > n)
    {
      g_bc5.rx_bad++;
      return;
    }

  g_bc5.rx_frames++;
#ifdef CONFIG_CRYPTO_RANDOM_POOL
  /* Radio-side packet arrival jitter, timed by the fast free-running
   * counter (the pool's own timestamps only have tick resolution).
   */

  up_rngaddint(RND_SRC_TIME, (int)(getreg32(STA_FREERUN) ^
                                   ((uint32_t)h[3] << 24) ^ (uint32_t)n));
#endif
  if (g_bc5.state == 2)
    {
      g_bc5.peer_ack = (h[0] >> 3) & 7;
    }

  if (chan == 1 && len == 4)
    {
      if (memcmp(p, SYNC, 4) == 0)
        {
          if (g_bc5.state == 2)
            {
              link_reset();                      /* chip restarted */
            }

          send_unrel(1, SYNCR, 4);
        }
      else if (memcmp(p, SYNCR, 4) == 0 && g_bc5.state == 0)
        {
          g_bc5.state = 1;
        }
      else if (memcmp(p, CONF, 4) == 0)
        {
          send_unrel(1, CONFR, 4);
        }
      else if (memcmp(p, CONFR, 4) == 0 && g_bc5.state == 1)
        {
          g_bc5.state = 2;
          g_bc5.links++;
        }

      return;
    }

  if (rel)
    {
      if (seq == (g_bc5.rxack & 7))
        {
          g_bc5.rxack++;
        }
      else
        {
          send_unrel(0, NULL, 0);                /* duplicate: re-ack */
          return;
        }

      send_unrel(0, NULL, 0);                    /* ack */
    }

  g_chrx[chan]++;
  if (chan != 0 && chan != 2 && chan != 13)
    {
      uint32_t i = g_oth_w++ % OTH_N;
      g_oth_ch[i] = chan;
      g_oth_len[i] = len;
      memcpy(g_oth[i], p, len < OTH_SZ ? len : OTH_SZ);
    }

  if (chan == 2 && len >= 10)
    {
      int k = len < (int)sizeof(g_bc5.bc_resp) ? len : (int)sizeof(g_bc5.bc_resp);
      memcpy(g_bc5.bc_resp, p, k);
      g_bc5.bc_len = k;
      g_bc5.bc_seq = p[4] | p[5] << 8;
    }
  else if (chan == 13)
    {
      if (len >= 4 && p[2] == 0x02)
        {
          uint16_t w0 = p[0] | (p[1] << 8);
          int nbytes = w0 > 2 ? (int)(w0 - 2) * 2 - (p[3] == 1 ? 1 : 0) : 0;

          if (nbytes > len - 4)
            {
              nbytes = len - 4;
            }

          if (nbytes > 0)
            {
              spp_put(p + 4, nbytes);
            }
        }
      else
        {
          int k = len < (int)sizeof(g_bc5.vm_msg) ? len : (int)sizeof(g_bc5.vm_msg);
          memcpy(g_bc5.vm_msg, p, k);
          g_bc5.vm_len = k;
          g_bc5.vm_n++;
          if (k >= 10 && g_bc5.vm_want != 0 && !g_bc5.vm_got &&
              (p[4] | p[5] << 8) == g_bc5.vm_want)
            {
              g_bc5.vm_status = p[8] | p[9] << 8;
              g_bc5.vm_got = true;
            }

          vmq_put(p, k);
        }
    }
}

static void spp_put(const uint8_t *p, int n)
{
  irqstate_t flags = enter_critical_section();

  for (int i = 0; i < n; i++)
    {
      if (g_spp_w - g_spp_r >= SPP_RX_SZ)
        {
          g_spp_r++;
          g_spp_drop++;
        }

      g_spp_rx[g_spp_w % SPP_RX_SZ] = p[i];
      g_spp_w++;
    }

  g_spp_rx_bytes += (uint32_t)n;
  leave_critical_section(flags);
  nxsem_post(&g_spp_sem);
  poll_notify(g_spp_fds, SPP_POLL_N, POLLIN);
}

static void vmq_put(const uint8_t *p, int k)
{
  irqstate_t flags = enter_critical_section();
  uint32_t i = g_vmq_w % VMQ_N;

  memcpy(g_vmq[i], p, k);
  g_vmq_len[i] = k;
  g_vmq_w++;
  if (g_vmq_w - g_vmq_r > VMQ_N)
    {
      g_vmq_r = g_vmq_w - VMQ_N;
      g_vmq_drop++;
    }

  leave_critical_section(flags);
  nxsem_post(&g_vmq_sem);
}

/* Move what the UART holds into the ring.  From the interrupt, or with
 * interrupts disabled.  Returns false if there was nothing.
 */

static bool uart_drain(void)
{
  bool any = false;

  while (!(getreg32(U_FR) & FR_RXFE))
    {
      uint32_t d = getreg32(U_DR);

      any = true;
      if (d & DR_OE)
        {
          g_overrun++;
        }

      if (g_ring_w - g_ring_r < RING_SZ)
        {
          g_ring[g_ring_w % RING_SZ] = d & 0xff;
          g_ring_w++;
        }
      else
        {
          g_ring_drop++;
        }
    }

  return any;
}

static int uart_interrupt(int irq, FAR void *context, FAR void *arg)
{
  static int empty;

  g_irqs++;
  if (uart_drain())
    {
      empty = 0;
    }
  else if (++empty >= IRQ_EMPTY_MAX)
    {
      /* A line that stays active for nothing would stop the system: give
       * up on it, the RX thread goes back to polling every ms.
       */

      putreg32(0, U_IMSC);
      up_disable_irq(STA206X_IRQ_UART3);
      g_irq_off = true;
    }

  putreg32(INT_RX, U_ICR);
  if (g_rx_wait)
    {
      g_rx_wait = false;
      nxsem_post(&g_rx_sem);
    }

  return OK;
}

/* Sleep until the interrupt brings bytes; at most 1 ms while it has not
 * proved to work, else 10 ms.
 */

static void rx_wait(void)
{
  irqstate_t flags;

  if (g_irqs == 0 || g_irq_off)
    {
      nxsig_usleep(1000);
      return;
    }

  flags = enter_critical_section();
  if (g_ring_r == g_ring_w)
    {
      g_rx_wait = true;
      nxsem_tickwait(&g_rx_sem, MSEC2TICK(10));
      g_rx_wait = false;
    }

  leave_critical_section(flags);
}

static void rx_poll(void)
{
  irqstate_t flags = enter_critical_section();

  uart_drain();
  leave_critical_section(flags);

  while (g_ring_r != g_ring_w)
    {
      uint8_t c = g_ring[g_ring_r % RING_SZ];

      g_ring_r++;
      if (c == 0xc0)
        {
          int n = g_rn;

          g_rn = 0;
          g_esc = false;
          if (n >= 4)
            {
              handle(n);
            }

          continue;
        }

      if (g_esc)
        {
          c = c == 0xdc ? 0xc0 : c == 0xdd ? 0xdb : c;
          g_esc = false;
        }
      else if (c == 0xdb)
        {
          g_esc = true;
          continue;
        }

      if (g_rn < (int)sizeof(g_rb))
        {
          g_rb[g_rn++] = c;
        }
    }
}

/* BCCMD: {type, len_words, seq, varid, status, payload...}.  'words' are
 * the payload words after status (>= 4 so the frame is 9 words, as CSR
 * tools send).  Returns the response status or a negative errno; the
 * response payload is copied back into 'w'.
 */

int sta206x_bc5_bccmd(uint16_t type, uint16_t varid, uint16_t *w, int nw)
{
  static uint8_t f[10 + 2 * 75];                 /* under reqlock */
  uint16_t seq;
  int nwt = nw < 4 ? 4 : nw;
  int ret;

  if (nwt > 75)
    {
      return -EINVAL;
    }

  nxmutex_lock(&g_bc5.reqlock);
  seq = g_bc5.bcseq++;
  memset(f, 0, sizeof(f));
  f[0] = type;
  f[2] = 5 + nwt;
  f[4] = seq & 0xff;
  f[5] = seq >> 8;
  f[6] = varid & 0xff;
  f[7] = varid >> 8;
  for (int i = 0; i < nw; i++)
    {
      f[10 + 2 * i] = w[i] & 0xff;
      f[11 + 2 * i] = w[i] >> 8;
    }

  g_bc5.bc_seq = 0xffff;
  ret = send_rel(2, f, 10 + 2 * nwt);
  if (ret == OK)
    {
      ret = -ETIMEDOUT;
      for (int i = 0; i < 100; i++)              /* 1 s */
        {
          if (g_bc5.bc_seq == seq)
            {
              uint8_t *r = g_bc5.bc_resp;
              for (int k = 0; k < nw && 10 + 2 * k + 1 < g_bc5.bc_len; k++)
                {
                  w[k] = r[10 + 2 * k] | r[11 + 2 * k] << 8;
                }

              ret = r[8] | r[9] << 8;
              if (ret == 0 && g_bc5.bc_len < 10 + 2 * nw)
                {
                  ret = -EMSGSIZE;                 /* truncated: never use it */
                }

              break;
            }

          nxsig_usleep(10000);
        }
    }

  nxmutex_unlock(&g_bc5.reqlock);
  return ret;
}

/* PS key get (default search order) / set into the RAM store only. */

int sta206x_bc5_ps_get(uint16_t key, uint16_t *val)
{
  uint16_t w[4] = { key, 1, 0, 0 };
  int ret = sta206x_bc5_bccmd(0, 0x7003, w, 4);

  if (ret == 0)
    {
      *val = w[3];
    }

  return ret;
}

static int ps_set_ram(uint16_t key, uint16_t val)
{
  uint16_t w[4] = { key, 1, 0x0008, val };      /* stores 0x0008 = RAM */
  return sta206x_bc5_bccmd(2, 0x7003, w, 4);
}

/* RoadTunes configuration: Garmin's navigator writes its PS table into the
 * BC5's persistent store when key 0x001d != 0x2410; this unit's chip never
 * got it (factory name "CSR - bc5", no USR keys, SSP enabled -> pairing
 * stalls).  We load the app keys (blobs/nuvi1390/bc5ps.bin, cut locally from
 * the user's own firmware by tools/extract_blobs.py, never committed) into
 * the volatile RAM store at every boot.
 * Records: uint16 LE {key, len, data[len]}..., key 0 ends.
 */

#ifdef STA206X_BC5_PSFILE
__asm__(".section .rodata\n.balign 4\n"
        ".global g_bc5ps\ng_bc5ps: .incbin \"" STA206X_BC5_PSFILE "\"\n"
        ".global g_bc5ps_end\ng_bc5ps_end:\n.text\n");
extern const uint8_t g_bc5ps[];
extern const uint8_t g_bc5ps_end[];
#endif

static uint16_t g_ps_ok;
static int16_t  g_act02 = -1;
static int16_t  g_act04 = -1;
static uint16_t g_ps_n;

static void ps_load_app(void)
{
#ifdef STA206X_BC5_PSFILE
  FAR const uint8_t *p = g_bc5ps;
  uint16_t w[75];

  while (p + 4 <= g_bc5ps_end)
    {
      uint16_t key = p[0] | p[1] << 8;
      uint16_t n = p[2] | p[3] << 8;
      int r;

      if (key == 0 || n == 0 || n > 72 || p + 4 + 2 * n > g_bc5ps_end)
        {
          break;
        }

      w[0] = key;
      w[1] = n;
      w[2] = 0x0008;                             /* RAM store only */
      for (int i = 0; i < n; i++)
        {
          w[3 + i] = p[4 + 2 * i] | p[5 + 2 * i] << 8;
        }

      r = sta206x_bc5_bccmd(2, 0x7003, w, 3 + n);
      g_ps_n++;
      if (r == 0)
        {
          g_ps_ok++;
        }
      else
        {
          syslog(LOG_WARNING, "bc5: ps %04x (%d words) -> %d\n", key, n, r);
        }

      p += 4 + 2 * n;
    }
#else
  syslog(LOG_WARNING, "bc5: no RoadTunes PS set built in "
         "(tools/extract_blobs.py --device 1390): factory config, "
         "pairing will not work\n");
#endif
}

/* Pairing persistence.  RoadTunes keeps its paired-device list and link
 * keys in USR PS keys; with our RAM-store configuration it writes them to
 * the RAM store too (live 2026-12-18: 0x0293 0x0296 0x02a2 changed, 0x02a1
 * 0x02aa 0x02b3 0x02b4 created, all in store 8, none in psi), so a reset
 * forgets the phone.  "pairsave" (from the bt service after pairing /
 * connect) copies every USR key that differs from the template into
 * PAIR_FILE on the GARMIN drive; the setup loads it back into the RAM store
 * before its warm reset.  The values are secrets (link keys): never logged.
 */

#define PAIR_FILE   "/mnt/garmin/.bt_pair.bin"
#define PAIR_FIRST  0x02a1                     /* USR23: pairing records only;
                                                * 0x028a..0x02a0 = static config (audit) */
#define PAIR_LAST   0x02bb                     /* USR49 */
#define PAIR_SKIP   0x028f                     /* USR5: set by op 0x04 */
#define PAIR_MAX    1536

static uint8_t  g_pairbuf[PAIR_MAX];
static uint8_t  g_pairold[PAIR_MAX];
static uint16_t g_pair_loaded;                 /* keys loaded at boot */
static int16_t  g_pair_load_ret = 1;           /* 1 = not tried */
static uint16_t g_pair_saved;                  /* keys in the last save */
static int16_t  g_pair_save_ret = 1;
static mutex_t  g_pairlock = NXMUTEX_INITIALIZER;

/* Template value of a key (the RoadTunes set built in), or NULL. */

static FAR const uint8_t *tmpl_find(uint16_t key, FAR int *n)
{
#ifdef STA206X_BC5_PSFILE
  FAR const uint8_t *p = g_bc5ps;

  while (p + 4 <= g_bc5ps_end)
    {
      uint16_t k = p[0] | p[1] << 8;
      uint16_t len = p[2] | p[3] << 8;

      if (k == 0 || p + 4 + 2 * len > g_bc5ps_end)
        {
          break;
        }

      if (k == key)
        {
          *n = len;
          return p + 4;
        }

      p += 4 + 2 * len;
    }
#endif

  return NULL;
}

static bool pair_key(uint16_t key)
{
  return key >= PAIR_FIRST && key <= PAIR_LAST && key != PAIR_SKIP;
}

/* Words in a key; 0 = the chip says it has none; < 0 = no usable answer. */

static int ps_size(uint16_t key, uint16_t stores)
{
  uint16_t w[4] = { key, 0, stores, 0 };       /* PSSIZE {key, size, stores} */
  int r = sta206x_bc5_bccmd(0, 0x3006, w, 4);

  return r == 0 ? (int)w[1] : r < 0 ? r : 0;
}

static void pair_load(void)
{
  struct file f;
  ssize_t n;
  int o = 0;
  int ret;

  ret = file_open(&f, PAIR_FILE, O_RDONLY);
  if (ret < 0)
    {
      g_pair_load_ret = ret;                     /* -ENOENT: never paired */
      return;
    }

  n = file_read(&f, g_pairbuf, sizeof(g_pairbuf));
  file_close(&f);
  if (n < 4)
    {
      g_pair_load_ret = -EINVAL;
      return;
    }

  g_pair_loaded = 0;
  while (o + 4 <= n)
    {
      static uint16_t w[75];
      uint16_t key = g_pairbuf[o] | g_pairbuf[o + 1] << 8;
      uint16_t len = g_pairbuf[o + 2] | g_pairbuf[o + 3] << 8;

      if (key == 0 || len == 0 || len > 72 || o + 4 + 2 * len > n ||
          !pair_key(key))
        {
          break;
        }

      w[0] = key;
      w[1] = len;
      w[2] = 0x0008;                             /* RAM store only */
      for (int i = 0; i < len; i++)
        {
          w[3 + i] = g_pairbuf[o + 4 + 2 * i] |
                     g_pairbuf[o + 5 + 2 * i] << 8;
        }

      if (sta206x_bc5_bccmd(2, 0x7003, w, 3 + len) == 0)
        {
          g_pair_loaded++;
        }

      o += 4 + 2 * len;
    }

  memset(g_pairbuf, 0, sizeof(g_pairbuf));       /* no key copies around */
  g_pair_load_ret = 0;
  syslog(LOG_INFO, "bc5: pairing: %u keys loaded\n", g_pair_loaded);
}

static int pair_save(void)
{
  static uint16_t w[75];
  struct file f;
  int o = 0;
  int old = -1;
  int saved = 0;
  int ret;

  if (g_bc5.phase != 5)
    {
      return -EAGAIN;
    }

  nxmutex_lock(&g_pairlock);
  for (uint16_t key = PAIR_FIRST; key <= PAIR_LAST; key++)
    {
      FAR const uint8_t *t;
      int tn = 0;
      int sz;
      bool same;

      if (!pair_key(key))
        {
          continue;
        }

      sz = ps_size(key, 0x0008);
      if (sz < 0)
        {
          ret = sz;
          goto abort;
        }

      if (sz == 0 || sz > 72 || o + 4 + 2 * sz + 4 > PAIR_MAX)
        {
          continue;
        }

      memset(w, 0, sizeof(w));
      w[0] = key;
      w[1] = sz;
      w[2] = 0x0008;
      ret = sta206x_bc5_bccmd(0, 0x7003, w, 3 + sz);
      if (ret != 0)
        {
          ret = ret < 0 ? ret : -EIO;
          goto abort;
        }

      t = tmpl_find(key, &tn);
      same = t != NULL && tn == sz;
      for (int i = 0; same && i < sz; i++)
        {
          same = (t[2 * i] | t[2 * i + 1] << 8) == w[3 + i];
        }

      if (same)
        {
          continue;
        }

      g_pairbuf[o++] = key & 0xff;
      g_pairbuf[o++] = key >> 8;
      g_pairbuf[o++] = sz & 0xff;
      g_pairbuf[o++] = sz >> 8;
      for (int i = 0; i < sz; i++)
        {
          g_pairbuf[o++] = w[3 + i] & 0xff;
          g_pairbuf[o++] = w[3 + i] >> 8;
        }

      saved++;
    }

  memset(w, 0, sizeof(w));
  memset(g_pairbuf + o, 0, 4);                   /* terminator */
  o += 4;

  /* unchanged -> no flash write */

  ret = file_open(&f, PAIR_FILE, O_RDONLY);
  if (ret >= 0)
    {
      old = file_read(&f, g_pairold, sizeof(g_pairold));
      file_close(&f);
    }

  if (old == o && memcmp(g_pairold, g_pairbuf, o) == 0)
    {
      ret = 0;
    }
  else
    {
      ret = file_open(&f, PAIR_FILE, O_WRONLY | O_CREAT | O_TRUNC, 0600);
      if (ret >= 0)
        {
          ssize_t n = file_write(&f, g_pairbuf, o);
          file_fsync(&f);
          file_close(&f);
          ret = n == o ? 1 : (n < 0 ? (int)n : -EIO);
        }
    }

  memset(g_pairbuf, 0, sizeof(g_pairbuf));
  memset(g_pairold, 0, sizeof(g_pairold));
  g_pair_saved = saved;
  g_pair_save_ret = ret;
  nxmutex_unlock(&g_pairlock);
  if (ret == 1)
    {
      syslog(LOG_INFO, "bc5: pairing: %d keys saved\n", saved);
    }

  return ret < 0 ? ret : 0;

  /* One key could not be read: a file without it would lose the phone, so
   * the old file stays.
   */

abort:
  memset(w, 0, sizeof(w));
  memset(g_pairbuf, 0, sizeof(g_pairbuf));
  g_pair_save_ret = ret;
  nxmutex_unlock(&g_pairlock);
  syslog(LOG_WARNING, "bc5: pairing not saved: %d\n", ret);
  return ret;
}

/* VM message on channel 13: m = {len_words, 0x0201, id, ...} as bytes.
 * Waits for the reply id (0x100 | id, or 0x12d for the 0x34 route) and
 * returns its status word (0 = OK).
 */

int sta206x_bc5_vm(const uint8_t *m, int len, uint16_t want)
{
  int ret;

  nxmutex_lock(&g_bc5.reqlock);
  g_bc5.vm_want = 0;
  g_bc5.vm_got = false;
  g_bc5.vm_want = want;                          /* the reply may beat the ack */
  ret = send_rel(13, m, len);
  if (ret == OK)
    {
      ret = -ETIMEDOUT;
      for (int i = 0; i < 150; i++)              /* 1.5 s */
        {
          if (g_bc5.vm_got)
            {
              ret = g_bc5.vm_status;
              break;
            }

          nxsig_usleep(10000);
        }
    }

  g_bc5.vm_want = 0;
  nxmutex_unlock(&g_bc5.reqlock);
  return ret;
}

bool sta206x_bc5_ready(void)
{
  return g_bc5.phase >= 5 && g_bc5.state == 2;
}

static int wait_link(int ms)
{
  for (int i = 0; i < ms / 10; i++)
    {
      if (g_bc5.state == 2)
        {
          return OK;
        }

      nxsig_usleep(10000);
    }

  return -ETIMEDOUT;
}

/* Bring-up runs in its own thread so that the RX thread keeps polling. */

static int bc5_setup(int argc, FAR char *argv[])
{
  static const uint16_t keys[5][2] =
  {
    { 0x01d9, 0x0406 }, { 0x01db, 0x0010 }, { 0x01e8, 0x000e },
    { 0x01e9, 0x000f }, { 0x01ab, 0x0001 },
  };

  static const uint8_t vmon[8] = { 4, 0, 1, 2, 0, 0, 0, 0 };
  uint16_t w[4] = { 0 };
  uint32_t links;
  int ret;

  g_bc5.phase = 1;
  if ((ret = wait_link(5000)) < 0)
    {
      goto fail;
    }

  g_bc5.phase = 2;
  nxsig_usleep(1500 * 1000);
  for (int i = 0; i < 5; i++)
    {
      if ((ret = ps_set_ram(keys[i][0], keys[i][1])) != 0)
        {
          ret = ret > 0 ? -EIO : ret;
          goto fail;
        }
    }

  ps_load_app();
  pair_load();                                   /* the phone we know */

  /* warm reset to apply; no reply - the chip restarts BCSP */

  g_bc5.phase = 3;
  links = g_bc5.links;
  nxmutex_lock(&g_bc5.reqlock);
  memset(w, 0, sizeof(w));
  {
    uint8_t f[18] = { 2, 0, 9, 0, 0, 0, 0x02, 0x40 };
    uint16_t seq = g_bc5.bcseq++;
    f[4] = seq & 0xff;
    f[5] = seq >> 8;
    send_rel(2, f, 18);
  }

  nxmutex_unlock(&g_bc5.reqlock);

  /* The BC5 does not announce itself after a reset: it only answers
   * SYNC.  So restart the link from our side.
   */

  nxsig_usleep(300 * 1000);
  if (g_bc5.links == links)
    {
      link_reset();
    }

  for (int i = 0; i < 500 && g_bc5.links == links; i++)
    {
      nxsig_usleep(10000);
    }

  if (g_bc5.links == links)
    {
      ret = -ETIMEDOUT;
      goto fail;
    }

  g_bc5.phase = 4;
  nxsig_usleep(3000 * 1000);                     /* RoadTunes settles */
  ret = sta206x_bc5_vm(vmon, 8, 0x100);
  if (ret < 0)
    {
      goto fail;
    }

  /* What the stock navigator sends after power-on to bring the app to
   * its active state: op 0x02 {0xe000}, op 0x04 {0x2005} (0x6005
   * in some runtime case; standby uses {0x2000} / {5}).  Masks, meaning
   * not decoded.  Not fatal.
   */

  {
    static const uint8_t op02[10] = { 5, 0, 1, 2, 2, 0, 2, 0, 0x00, 0xe0 };
    static const uint8_t op04[10] = { 5, 0, 1, 2, 4, 0, 2, 0, 0x05, 0x20 };
    int r2 = sta206x_bc5_vm(op02, 10, 0x102);
    int r4 = sta206x_bc5_vm(op04, 10, 0x104);

    syslog(LOG_INFO, "bc5: active mode: op02 %d op04 %d\n", r2, r4);
    g_act02 = r2;
    g_act04 = r4;
  }

  g_bc5.phase = 5;
  syslog(LOG_INFO, "bc5: ready (vm status %d)\n", ret);
  return 0;

fail:
  g_bc5.err = ret;
  syslog(LOG_ERR, "bc5: setup failed in phase %d: %d\n", g_bc5.phase, ret);
  return 0;
}

static int bc5_thread(int argc, FAR char *argv[])
{
  uint32_t last = getreg32(STA_FREERUN);

  for (; ; )
    {
      rx_poll();
      if (g_bc5.state < 2 && elapsed(last) > 250 * TICKS_MS)
        {
          last = getreg32(STA_FREERUN);
          send_unrel(1, g_bc5.state == 0 ? SYNC : CONF, 4);
        }

      rx_wait();
    }

  return 0;
}

static ssize_t bc5_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  static char tmp[704];                           /* not on the caller stack */
  int k = snprintf(tmp, sizeof(tmp),
                   "phase=%d err=%d link=%d links=%lu rx=%lu bad=%lu "
                   "retx=%lu vm_n=%lu vmq_drop=%lu\n", g_bc5.phase, g_bc5.err,
                   g_bc5.state, (unsigned long)g_bc5.links,
                   (unsigned long)g_bc5.rx_frames,
                   (unsigned long)g_bc5.rx_bad,
                   (unsigned long)g_bc5.tx_retx,
                   (unsigned long)g_bc5.vm_n,
                   (unsigned long)g_vmq_drop);

  k += snprintf(tmp + k, sizeof(tmp) - k,
                "uart: irqs=%lu%s overruns=%lu ring_drop=%lu\n",
                (unsigned long)g_irqs, g_irq_off ? " (off)" : "",
                (unsigned long)g_overrun, (unsigned long)g_ring_drop);
  k += snprintf(tmp + k, sizeof(tmp) - k,
                "app ps: %u/%u in RAM store, active op02 %d op04 %d\n",
                g_ps_ok, g_ps_n, g_act02, g_act04);
  k += snprintf(tmp + k, sizeof(tmp) - k,
                "pairing: boot load %d (%u keys), last save %d (%u keys)\n",
                g_pair_load_ret, g_pair_loaded, g_pair_save_ret,
                g_pair_saved);
  k += snprintf(tmp + k, sizeof(tmp) - k,
                "spp: rx=%lu tx=%lu drop=%lu\n",
                (unsigned long)g_spp_rx_bytes,
                (unsigned long)g_spp_tx_bytes,
                (unsigned long)g_spp_drop);
  if (g_psline[0] != 0)
    {
      k += snprintf(tmp + k, sizeof(tmp) - k, "%s\n", g_psline);
    }

  k += snprintf(tmp + k, sizeof(tmp) - k, "chan rx:");
  for (int c = 0; c < 16; c++)
    {
      if (g_chrx[c])
        {
          k += snprintf(tmp + k, sizeof(tmp) - k, " %d:%lu", c,
                        (unsigned long)g_chrx[c]);
        }
    }

  k += snprintf(tmp + k, sizeof(tmp) - k, "\n");
  for (uint32_t j = g_oth_w > OTH_N ? g_oth_w - OTH_N : 0;
       j < g_oth_w && k < (int)sizeof(tmp) - 90; j++)
    {
      uint32_t i = j % OTH_N;
      int n = g_oth_len[i] < OTH_SZ ? g_oth_len[i] : OTH_SZ;

      k += snprintf(tmp + k, sizeof(tmp) - k, "ch%d len %d:", g_oth_ch[i],
                    g_oth_len[i]);
      for (int b = 0; b < n; b++)
        {
          k += snprintf(tmp + k, sizeof(tmp) - k, " %02x", g_oth[i][b]);
        }

      k += snprintf(tmp + k, sizeof(tmp) - k, "\n");
    }

  if (filep->f_pos >= k)
    {
      return 0;
    }

  k -= filep->f_pos;
  k = (size_t)k > len ? (int)len : k;
  memcpy(buf, tmp + filep->f_pos, k);
  filep->f_pos += k;
  return k;
}

/* "ps 0x01d9" -> the value is logged (read-only GETREQ) */

static ssize_t bc5_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  char tmp[24];
  size_t n = len < sizeof(tmp) - 1 ? len : sizeof(tmp) - 1;
  unsigned int key;
  uint16_t v = 0;

  memcpy(tmp, buf, n);
  tmp[n] = 0;
  unsigned int nw = 1;
  unsigned int stores = 0;                       /* 0 = default order */

  if (strncmp(tmp, "pairsave", 8) == 0)
    {
      int r = pair_save();
      return r < 0 ? r : (ssize_t)len;
    }

  if (sscanf(tmp, "ps %x %u %x", &key, &nw, &stores) >= 1)
    {
      static uint16_t w[75];                     /* one writer at a time */
      char line[160];
      int r;
      int o;

      if (nw < 1 || nw > 72)
        {
          nw = 1;
        }

      memset(w, 0, sizeof(w));
      w[0] = key;
      w[1] = nw;
      w[2] = stores;
      r = sta206x_bc5_bccmd(0, 0x7003, w, 3 + nw);
      o = snprintf(line, sizeof(line), "bc5: ps %04x st %x status %d:", key,
                   stores, r);
      {
        int tn = 0;
        FAR const uint8_t *t = pair_key(key) ? tmpl_find(key, &tn) : NULL;
        bool same = t != NULL && (unsigned int)tn >= nw;

        for (unsigned int i = 0; same && i < nw; i++)
          {
            same = (t[2 * i] | t[2 * i + 1] << 8) == w[3 + i];
          }

        /* USR keys the app changed may hold link keys: no values */

        if (pair_key(key) && !same)
          {
            o += snprintf(line + o, sizeof(line) - o, " (value hidden)");
            nw = 0;
          }
      }

      for (unsigned int i = 0; i < nw && o < (int)sizeof(line) - 6; i++)
        {
          o += snprintf(line + o, sizeof(line) - o, " %04x", w[3 + i]);
        }

      memset(w, 0, sizeof(w));

      syslog(LOG_INFO, "%s\n", line);
      strlcpy(g_psline, line, sizeof(g_psline));
      UNUSED(v);
      return len;
    }

  return -EINVAL;
}

static const struct file_operations g_bc5_fops =
{
  .read  = bc5_read,
  .write = bc5_write,
};

/* /dev/btvm: raw RoadTunes VM messages (BCSP channel 13) for user space.
 * write(): one message {len_words, 0x0201, op, nbytes, payload...}, sent
 * reliably (one request at a time with the driver's own VM calls).
 * read(): one received message (reply 0x100|op or event 0x2xx); blocks up
 * to 1 s, then -EAGAIN (at once with O_NONBLOCK).  Single reader.
 * Only channel 13 is reachable: no BCCMD, no PS writes, no DFU (ch 12).
 */

static ssize_t btvm_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  irqstate_t flags;
  uint32_t i;
  int k;
  int ret;

  for (; ; )
    {
      flags = enter_critical_section();
      if (g_vmq_r != g_vmq_w)
        {
          i = g_vmq_r % VMQ_N;
          k = g_vmq_len[i];
          k = (size_t)k > len ? (int)len : k;
          memcpy(buf, g_vmq[i], k);
          g_vmq_r++;
          leave_critical_section(flags);
          return k;
        }

      leave_critical_section(flags);
      if (filep->f_oflags & O_NONBLOCK)
        {
          return -EAGAIN;
        }

      ret = nxsem_tickwait(&g_vmq_sem, MSEC2TICK(1000));
      if (ret == -ETIMEDOUT)
        {
          return -EAGAIN;
        }
      else if (ret < 0)
        {
          return ret;
        }
    }
}

static ssize_t btvm_write(FAR struct file *filep, FAR const char *buf,
                          size_t len)
{
  FAR const uint8_t *m = (FAR const uint8_t *)buf;
  int ret;

  if (len < 8 || len > VMQ_SZ || (len & 1) ||
      (size_t)(m[0] | m[1] << 8) * 2 != len ||
      (m[2] | m[3] << 8) != 0x0201 ||
      (size_t)(m[6] | m[7] << 8) != len - 8)
    {
      return -EINVAL;
    }

  if ((m[4] | m[5] << 8) == 0x26 && len == 8)
    {
      return -EPERM;                             /* without payload it kills the VM app */
    }

  if (!sta206x_bc5_ready())
    {
      return -ENOTCONN;
    }

  nxmutex_lock(&g_bc5.reqlock);
  ret = send_rel(13, m, len);
  nxmutex_unlock(&g_bc5.reqlock);
  return ret < 0 ? ret : (ssize_t)len;
}

static const struct file_operations g_btvm_fops =
{
  .read  = btvm_read,
  .write = btvm_write,
};

/* /dev/btspp: raw Bluetooth Classic SPP byte stream over RoadTunes
 * (BCSP channel 13 sub-type 0x02).  read() blocks up to 1 s then -EAGAIN
 * (immediately with O_NONBLOCK).  write() chunks into <= 96-byte frames.
 */

static ssize_t btspp_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  irqstate_t flags;
  uint32_t avail;
  size_t n;
  int ret;

  for (; ; )
    {
      flags = enter_critical_section();
      avail = g_spp_w - g_spp_r;
      if (avail > 0)
        {
          n = avail < len ? (size_t)avail : len;
          for (size_t i = 0; i < n; i++)
            {
              buf[i] = (char)g_spp_rx[(g_spp_r + i) % SPP_RX_SZ];
            }

          g_spp_r += (uint32_t)n;
          leave_critical_section(flags);
          return (ssize_t)n;
        }

      leave_critical_section(flags);
      if (filep->f_oflags & O_NONBLOCK)
        {
          return -EAGAIN;
        }

      ret = nxsem_tickwait(&g_spp_sem, MSEC2TICK(1000));
      if (ret == -ETIMEDOUT)
        {
          return -EAGAIN;
        }
      else if (ret < 0)
        {
          return ret;
        }
    }
}

static ssize_t btspp_write(FAR struct file *filep, FAR const char *buf,
                           size_t len)
{
  size_t off = 0;
  int ret;

  if (!sta206x_bc5_ready())
    {
      return -ENOTCONN;
    }

  while (off < len)
    {
      size_t n = len - off > SPP_TX_MAX ? SPP_TX_MAX : len - off;
      uint16_t nw = (uint16_t)((n + 1) / 2 + 2);
      uint8_t frame[4 + SPP_TX_MAX];

      frame[0] = nw & 0xff;
      frame[1] = nw >> 8;
      frame[2] = 0x02;
      frame[3] = (n & 1) ? 0x01 : 0x02;
      memcpy(frame + 4, (FAR const uint8_t *)buf + off, n);
      if (n & 1)
        {
          frame[4 + n] = 0;
        }

      nxmutex_lock(&g_bc5.reqlock);
      ret = send_rel(13, frame, nw * 2);
      nxmutex_unlock(&g_bc5.reqlock);
      if (ret < 0)
        {
          return off > 0 ? (ssize_t)off : ret;
        }

      off += n;
      g_spp_tx_bytes += (uint32_t)n;
    }

  return (ssize_t)off;
}

static int btspp_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                      bool setup)
{
  irqstate_t flags;
  int ret = OK;

  (void)filep;
  flags = enter_critical_section();
  if (setup)
    {
      int i;

      for (i = 0; i < SPP_POLL_N; i++)
        {
          if (g_spp_fds[i] == NULL)
            {
              g_spp_fds[i] = fds;
              fds->priv = &g_spp_fds[i];
              break;
            }
        }

      if (i >= SPP_POLL_N)
        {
          ret = -EBUSY;
        }
      else
        {
          pollevent_t ev = POLLOUT;

          if (g_spp_w != g_spp_r)
            {
              ev |= POLLIN;
            }

          leave_critical_section(flags);
          poll_notify(&fds, 1, ev);
          return OK;
        }
    }
  else if (fds->priv != NULL)
    {
      *(FAR struct pollfd_s **)fds->priv = NULL;
      fds->priv = NULL;
    }

  leave_critical_section(flags);
  return ret;
}

static int btspp_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  (void)filep;
  switch (cmd)
    {
      case TCGETS:
        if (arg != 0)
          {
            memset((FAR void *)(uintptr_t)arg, 0, sizeof(struct termios));
          }

        return OK;

      case TCSETS:
      case TCSETSW:
      case TCSETSF:
      case TCFLSH:
        return OK;

      default:
        return -ENOTTY;
    }
}

static const struct file_operations g_btspp_fops =
{
  .read  = btspp_read,
  .write = btspp_write,
  .poll  = btspp_poll,
  .ioctl = btspp_ioctl,
};

int sta206x_bc5_initialize(void)
{
  /* hold in reset, UART3 115200 8E1 (UARTCLK 48 MHz), release */

  putreg32(RST, GPIO1 + 0x14);
  putreg32(RST, GPIO1 + 0x04);
  putreg32(0, U_CR);
  putreg32(0, U_IMSC);
  putreg32(0x7ff, U_ICR);
  putreg32(26, U_IBRD);
  putreg32(3, U_FBRD);
  putreg32(0x76, U_LCRH);
  putreg32(0x301, U_CR);
  up_mdelay(20);
  while (!(getreg32(U_FR) & FR_RXFE))
    {
      getreg32(U_DR);
    }

  putreg32(0, U_RSR);
  link_reset();
  irq_attach(STA206X_IRQ_UART3, uart_interrupt, NULL);
  modifyreg32(U_IFLS, 7u << 3, 1u << 3);         /* RX interrupt at 4 bytes */
  putreg32(INT_RX, U_ICR);
  putreg32(INT_RX, U_IMSC);
  up_enable_irq(STA206X_IRQ_UART3);
  putreg32(RST, GPIO1 + 0x08);

  kthread_create("bc5", 120, 2048, bc5_thread, NULL);
  kthread_create("bc5setup", 100, 2048, bc5_setup, NULL);
  register_driver("/dev/btvm", &g_btvm_fops, 0666, NULL);
  register_driver("/dev/btspp", &g_btspp_fops, 0666, NULL);
  return register_driver("/dev/bc5", &g_bc5_fops, 0666, NULL);
}
