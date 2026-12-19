/****************************************************************************
 * arch/arm/src/sta206x/sta206x_pcm.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * PCM output to the nuvi1390 speaker: /dev/audio0, same ABI as the nuvi52
 *   write()  16-bit signed little-endian MONO samples (blocks while full)
 *   ioctl(PCMIOC_SETRATE, hz)   48000/44100/32000/24000/22050/16000/
 *                               12000/11025/8000 (default 16000)
 *   ioctl(PCMIOC_SETVOL, 0..100)  volume, 0 = muted (default 50)
 *   ioctl(PCMIOC_DRAIN, 0)      wait until everything queued has played
 *
 * Path (board audio type 3, live-proven 2026-12-18, docs/nuvi1390.md):
 * RAM ring --PL080 DMA0 ch0, request 11--> MSP0 0x101f9000 (I2S master,
 * one 32-bit word = L|R 16-bit) --> CSR BC5 codec --> amplifier (GPIO58,
 * bank 0x101e5000 bit 26, active high) --> speaker.  The BC5 must be up
 * (sta206x_bc5.c); at power-up we send it the VM route (with the sample
 * rate) and volume messages.
 *
 * The ring (NBUF x BUFW words, uncached) is played endlessly by a circular
 * LLI chain.  A 10 ms work item follows the DMA source address, zeroes what
 * was played (an underrun then plays silence) and powers down after 1.5 s
 * without data.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/wqueue.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>

#include "arm_internal.h"
#include "chip.h"
#include "sta206x_bc5.h"

#define PCMIOC_SETRATE  _AUDIOIOC(0x70)
#define PCMIOC_SETVOL   _AUDIOIOC(0x71)
#define PCMIOC_DRAIN    _AUDIOIOC(0x72)
#define PCMIOC_CALL     _AUDIOIOC(0x73)   /* arg 1 = phone call audio, 0 = back */

#define MSP           0x101f9000u
#define MSP_DR        (MSP + 0x00)
#define MSP_GCR       (MSP + 0x04)
#define MSP_TCF       (MSP + 0x08)
#define MSP_SRG       (MSP + 0x10)
#define MSP_DMACR     (MSP + 0x18)

#define DMA           0x10130000u
#define DMA_TCCLR     (DMA + 0x08)
#define DMA_ERRCLR    (DMA + 0x10)
#define CH_SRC        (DMA + 0x100)
#define CH_DST        (DMA + 0x104)
#define CH_LLI        (DMA + 0x108)
#define CH_CTL        (DMA + 0x10c)
#define CH_CFG        (DMA + 0x110)
#define CFG_E         (1u << 0)
#define CFG_H         (1u << 18)
#define CFG_A         (1u << 17)

/* Garmin's MSP0 TX control word: burst 4/4, 32-bit/32-bit, source
 * increment, source (memory) via AHB master 2.
 */

#define CTL           0x05489000u

#define GPIO1         0x101e5000u
#define AMP           (1u << 26)                    /* GPIO58 */

#define NBUF          4
#define BUFW          1024                          /* words per LLI */
#define RING          0x03c00000u                   /* uncached, above heap */
#define RING_SIZE     (NBUF * BUFW * 4)             /* bytes, power of 2 */
#define LLI           (RING + RING_SIZE)
#define LEAD          (BUFW * 2)                    /* bytes ahead of DMA */

static const uint32_t g_rates[9] =
{
  48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000
};

static struct
{
  mutex_t lock;
  struct work_s work;
  bool powered;
  bool running;
  bool call;                                        /* BC5 owns the codec (HFP) */
  bool route_bad;                                   /* mode 5 refused: retry */
  uint32_t rate;
  int vol;
  uint32_t wp;                                      /* bytes written */
  uint32_t rp;                                      /* bytes played */
  uint32_t last_hw;
  int idle_ms;
} g_pcm =
{
  .lock = NXMUTEX_INITIALIZER,
  .rate = 16000,
  .vol  = 50,
};

static void msleep(int ms)
{
  nxsig_usleep(ms * 1000);
}

static int vm_volume(int level)
{
  uint8_t m[12] = { 6, 0, 1, 2, 0x16, 0, 4, 0, 1, 0, 0, 0 };

  m[10] = level;
  return sta206x_bc5_vm(m, 12, 0x116);
}

/* op 0x34 {mode, rate, rate}: mode 5 = host I2S -> codec (media, the
 * navigator's normal mode), mode 0 = phone call (SCO <-> codec + CVC); the
 * stock navigator switches to 0 on an incoming/active call and back to 5
 * 100 ms after the call state returns to idle.  While a call is up the app
 * refuses mode 5 (reply status 0x16, live 2026-12-18).
 */

static int vm_route_mode(int mode, uint32_t rate)
{
  uint8_t m[14] = { 7, 0, 1, 2, 0x34, 0, 6, 0, 5, 0, 0, 0, 0, 0 };

  m[8]  = mode;
  m[10] = rate & 0xff;
  m[11] = rate >> 8;
  m[12] = rate & 0xff;
  m[13] = rate >> 8;
  return sta206x_bc5_vm(m, 14, 0x12d);
}

static int vm_route(uint32_t rate)
{
  return vm_route_mode(5, rate);
}

static void pcm_apply_volume(void)
{
  int level = (g_pcm.vol * 15 + 50) / 100;

  vm_volume(level);
  if (level == 0)
    {
      putreg32(AMP, GPIO1 + 0x08);                  /* amp off */
    }
  else
    {
      putreg32(AMP, GPIO1 + 0x04);
    }
}

/* MSP0 bit clock = 48 MHz / (SCKDIV + 1), 32 bit clocks per frame */

static uint32_t srg_for(uint32_t rate)
{
  uint32_t div = (48000000u + 16 * rate) / (32 * rate);

  return 0x001f3c00u | (div - 1);
}

static void dma_halt(void)
{
  if (getreg32(CH_CFG) & CFG_E)
    {
      modifyreg32(CH_CFG, 0, CFG_H);
      for (int i = 0; i < 5000 && (getreg32(CH_CFG) & CFG_A); i++)
        {
          up_udelay(1);
        }
    }

  putreg32(0, CH_CFG);
  putreg32(1, DMA_TCCLR);
  putreg32(1, DMA_ERRCLR);
}

static void pcm_start(void)
{
  volatile uint32_t *lli = (volatile uint32_t *)LLI;

  for (int k = 0; k < NBUF; k++)
    {
      lli[4 * k + 0] = RING + BUFW * 4 * k;
      lli[4 * k + 1] = MSP_DR;
      lli[4 * k + 2] = (LLI + 16 * ((k + 1) % NBUF)) | 1;  /* via master 2 */
      lli[4 * k + 3] = CTL | BUFW;
    }

  /* MSP0: I2S master, Garmin's sequence */

  putreg32(0, MSP_GCR);
  putreg32(0xa007, MSP_TCF);
  putreg32(srg_for(g_pcm.rate), MSP_SRG);
  putreg32(0, MSP_DMACR);
  putreg32(0x7e00, MSP_GCR);
  up_udelay(100);
  modifyreg32(MSP_GCR, 0, 0x10000);                 /* SGEN */
  up_udelay(100);
  putreg32(2, MSP_DMACR);                           /* TX DMA */

  dma_halt();
  putreg32(lli[0], CH_SRC);
  putreg32(MSP_DR, CH_DST);
  putreg32(lli[2], CH_LLI);
  putreg32(lli[3], CH_CTL);
  putreg32((11u << 6) | (1u << 11) | CFG_E, CH_CFG);

  modifyreg32(MSP_GCR, 0, 0x00100100);              /* TXEN | FGEN */

  g_pcm.last_hw = RING;
  g_pcm.rp = 0;
  g_pcm.running = true;
}

static void pcm_stop(void)
{
  dma_halt();
  putreg32(0, MSP_GCR);
  putreg32(0, MSP_DMACR);
  g_pcm.running = false;
}

static void pcm_power_up(void)
{
  putreg32(AMP, GPIO1 + 0x08);
  putreg32(AMP, GPIO1 + 0x14);                      /* output, low */
  if (sta206x_bc5_ready())
    {
      int r = vm_route(g_pcm.rate);
      g_pcm.route_bad = r != 0;
      if (r != 0)
        {
          syslog(LOG_WARNING, "pcm: route status %d\n", r);
        }

      pcm_apply_volume();
    }
  else
    {
      syslog(LOG_WARNING, "pcm: BC5 not ready, playing to nowhere\n");
    }

  g_pcm.powered = true;
}

static void pcm_power_down(void)
{
  putreg32(AMP, GPIO1 + 0x08);
  pcm_stop();
  g_pcm.powered = false;
}

static uint32_t hw_pos(void)
{
  uint32_t hw = getreg32(CH_SRC);

  if (hw < RING || hw >= RING + RING_SIZE)
    {
      return g_pcm.last_hw;
    }

  return hw;
}

static void pcm_track(void)
{
  uint32_t hw;
  uint32_t d;

  if (!g_pcm.running)
    {
      return;
    }

  hw = hw_pos();
  d = (hw - g_pcm.last_hw) & (RING_SIZE - 1);
  if (d != 0)
    {
      uint32_t o = g_pcm.last_hw - RING;

      for (uint32_t i = 0; i < d; i += 4)
        {
          *(volatile uint32_t *)(RING + ((o + i) & (RING_SIZE - 1))) = 0;
        }

      g_pcm.rp += d;
      g_pcm.last_hw = hw;
    }
}

static void pcm_work(FAR void *arg)
{
  nxmutex_lock(&g_pcm.lock);
  pcm_track();

  if (g_pcm.running && (int32_t)(g_pcm.wp - g_pcm.rp) <= 0)
    {
      g_pcm.idle_ms += 10;
    }
  else
    {
      g_pcm.idle_ms = 0;
    }

  if (g_pcm.powered && g_pcm.idle_ms >= 1500)
    {
      pcm_power_down();
      g_pcm.idle_ms = 0;
    }

  if (g_pcm.powered)
    {
      work_queue(HPWORK, &g_pcm.work, pcm_work, NULL, MSEC2TICK(10));
    }

  nxmutex_unlock(&g_pcm.lock);
}

static ssize_t pcm_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  FAR const int16_t *s = (FAR const int16_t *)buf;
  size_t n = len / 2;
  size_t done = 0;

  nxmutex_lock(&g_pcm.lock);

  if (g_pcm.call)
    {
      nxmutex_unlock(&g_pcm.lock);                /* UI sounds muted in a call */
      return len;
    }

  if (!g_pcm.powered)
    {
      memset((void *)RING, 0, RING_SIZE);
      pcm_power_up();
      pcm_start();
      g_pcm.wp = LEAD;
      work_queue(HPWORK, &g_pcm.work, pcm_work, NULL, MSEC2TICK(10));
    }

  while (done < n)
    {
      uint32_t space;
      uint32_t k;

      pcm_track();
      if ((int32_t)(g_pcm.wp - g_pcm.rp) < 256)
        {
          g_pcm.wp = g_pcm.rp + LEAD;               /* underrun: skip ahead */
        }

      space = (RING_SIZE - BUFW * 4 / 2 - (g_pcm.wp - g_pcm.rp)) / 4;
      if ((int32_t)space <= 0)
        {
          nxmutex_unlock(&g_pcm.lock);
          msleep(5);
          nxmutex_lock(&g_pcm.lock);
          continue;
        }

      k = n - done < space ? n - done : space;
      for (uint32_t i = 0; i < k; i++)
        {
          uint16_t v = (uint16_t)s[done + i];
          *(volatile uint32_t *)(RING + ((g_pcm.wp + 4 * i) &
                                         (RING_SIZE - 1))) =
            (uint32_t)v << 16 | v;
        }

      g_pcm.wp += 4 * k;
      done += k;
      g_pcm.idle_ms = 0;
    }

  nxmutex_unlock(&g_pcm.lock);
  return len;
}

static int pcm_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  int ret = OK;

  switch (cmd)
    {
      case PCMIOC_SETRATE:
        ret = -EINVAL;
        for (int i = 0; i < 9; i++)
          {
            if (g_rates[i] == arg)
              {
                nxmutex_lock(&g_pcm.lock);
                if (g_pcm.rate != arg)
                  {
                    g_pcm.rate = arg;
                    if (g_pcm.powered)
                      {
                        pcm_power_down();           /* re-routed at next write */
                      }
                  }

                nxmutex_unlock(&g_pcm.lock);
                ret = OK;
              }
          }
        break;

      case PCMIOC_SETVOL:
        nxmutex_lock(&g_pcm.lock);
        g_pcm.vol = arg > 100 ? 100 : (int)arg;
        if ((g_pcm.powered || g_pcm.call) && sta206x_bc5_ready())
          {
            pcm_apply_volume();                     /* in a call: call volume */
          }

        nxmutex_unlock(&g_pcm.lock);
        break;

      case PCMIOC_DRAIN:
        for (int t = 0; t < 600; t++)               /* max 6 s */
          {
            bool empty;

            nxmutex_lock(&g_pcm.lock);
            pcm_track();
            empty = !g_pcm.running || (int32_t)(g_pcm.wp - g_pcm.rp) <= 0;
            nxmutex_unlock(&g_pcm.lock);
            if (empty)
              {
                break;
              }

            msleep(10);
          }
        break;

      case PCMIOC_CALL:
        nxmutex_lock(&g_pcm.lock);
        if (arg != 0 && !g_pcm.call)
          {
            if (g_pcm.powered)
              {
                pcm_power_down();                   /* stop our I2S stream */
              }

            g_pcm.call = true;
            ret = vm_route_mode(0, g_pcm.rate);
            if (ret != 0)
              {
                syslog(LOG_WARNING, "pcm: call route status %d\n", ret);
              }

            putreg32(AMP, GPIO1 + 0x14);            /* output */
            pcm_apply_volume();                     /* amp on (level > 0) */
          }
        else if (arg == 0 && (g_pcm.call || g_pcm.route_bad))
          {
            /* The BC5 refuses mode 5 (status 0x16) while the call's SCO
             * link is still up (live: refused right after call state 0,
             * SCO-down event follows): the caller retries until it sticks.
             */

            g_pcm.call = false;
            putreg32(AMP, GPIO1 + 0x08);            /* amp off until next write */
            ret = vm_route(g_pcm.rate);             /* back to host audio */
            g_pcm.route_bad = ret != 0;
            if (ret != 0)
              {
                syslog(LOG_INFO, "pcm: media route status %d (retry)\n",
                       ret);
              }
          }

        nxmutex_unlock(&g_pcm.lock);
        ret = ret > 0 ? -EIO : ret;
        break;

      default:
        ret = -ENOTTY;
    }

  return ret;
}

static const struct file_operations g_pcm_fops =
{
  .write = pcm_write,
  .ioctl = pcm_ioctl,
};

int sta206x_pcm_initialize(void)
{
  return register_driver("/dev/audio0", &g_pcm_fops, 0222, NULL);
}
