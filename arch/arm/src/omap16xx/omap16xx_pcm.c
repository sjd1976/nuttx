/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_pcm.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * PCM output of the nuvi 350: /dev/audio0
 *   write()  16-bit signed little-endian samples (blocks while full)
 *   ioctl(PCMIOC_SETRATE, hz)     8000..48000 (default 16000), mono
 *   ioctl(PCMIOC_SETCH, 1 or 2)   after SETRATE: 2 = left, right, ...
 *                                 (the speaker plays both mixed)
 *   ioctl(PCMIOC_SETVOL, 0..100)  volume, 0 = muted (default 50)
 *   ioctl(PCMIOC_DRAIN, 0)        wait until everything queued has played
 *
 * A TLV320AIC23 type codec on I2C (address 0x1a) gets 6 MHz from timer 4
 * and I2S data from McBSP1, which is the bus master.  System DMA channel 1
 * plays a ring buffer in uncached RAM over and over.  Speaker amplifier:
 * GPIO3.11 (1 = on); GPIO2.6 = headphones plugged in (the nuvi 200 has the
 * same parts, but no headphone socket).
 *
 * A 10 ms work item follows the DMA, zeroes what has been played (an
 * underrun then plays silence) and powers down after 1.5 s without data.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/wqueue.h>
#include <nuttx/audio/nuvi_pcm.h>

#include "arm_internal.h"
#include "chip.h"

#define G2           0xfffbec00
#define G3           0xfffbb400
#define PIN_PHONES   (1u << 6)                   /* G2 */
#define PIN_AMP      (1u << 11)                  /* G3 */

#define MCLK_TCLR    0xfffb2c24                  /* timer 4: 12 MHz / 2 */
#define MCLK_TTGR    0xfffb2c30

#define I2C(o)       (0xfffb3800 + (o))          /* 16-bit registers */
#define I2C_IE       I2C(0x04)
#define I2C_STAT     I2C(0x08)
#define I2C_BUF      I2C(0x14)
#define I2C_CNT      I2C(0x18)
#define I2C_DATA     I2C(0x1c)
#define I2C_SYSC     I2C(0x20)
#define I2C_CON      I2C(0x24)
#define I2C_OA       I2C(0x28)
#define I2C_SA       I2C(0x2c)
#define I2C_PSC      I2C(0x30)
#define I2C_SCLL     I2C(0x34)
#define I2C_SCLH     I2C(0x38)
#define ST_NACK      0x0002
#define ST_ARDY      0x0004
#define ST_XRDY      0x0010
#define ST_BB        0x1000
#define CODEC        0x1a

#define BSP(o)       (0xfffb1000 + (o))          /* McBSP1, 16-bit */
#define DXR2         BSP(0x04)
#define DXR1         BSP(0x06)
#define SPCR2        BSP(0x08)
#define XCR2         BSP(0x10)
#define XCR1         BSP(0x12)
#define SRGR2        BSP(0x14)
#define SRGR1        BSP(0x16)
#define PCR0         BSP(0x24)

#define DMA(o)       (0xfffed840 + (o))          /* channel 1, 16-bit */
#define DMA_CSDP     DMA(0x00)
#define DMA_CCR      DMA(0x02)
#define DMA_CICR     DMA(0x04)
#define DMA_CSR      DMA(0x06)
#define DMA_CSSA     DMA(0x08)
#define DMA_CDSA     DMA(0x0c)
#define DMA_CEN      DMA(0x10)
#define DMA_CFN      DMA(0x12)
#define DMA_CSFI     DMA(0x14)
#define DMA_CSEI     DMA(0x16)
#define DMA_CSAC     DMA(0x18)
#define DMA_CDEI     DMA(0x1c)
#define DMA_CDFI     DMA(0x1e)
#define DMA_CCR2     DMA(0x24)
#define DMA_CLNK     DMA(0x28)
#define DMA_LCH      DMA(0x2a)
#define DMA_MUX      0xfffe10ec                  /* bits 6..11: request 2 */
#define CCR_EN       0x0080
#define CCR_SETUP    0xff62    /* both sides indexed, end_prog, omap3.1 off,
                                * repeat, autoinit, high priority, frame sync,
                                * request 2 */

#define RING         0x11e80000                  /* uncached, 64 KB aligned */
#define FRAMES       8192                        /* 32 bits each */
#define LEAD         512                         /* ahead after an underrun */


struct rate_s
{
  uint16_t hz;
  uint8_t  fper;                                 /* bit clocks per frame - 1 */
  uint8_t  div;                                  /* 6 MHz divider - 1 */
  uint8_t  codec;                                /* sample rate register */
};

static const struct rate_s g_rates[] =
{
  { 48000, 124, 0,  0x1d },
  { 44100, 67,  1,  0x3f },
  { 32000, 46,  3,  0x19 },
  { 24000, 49,  4,  0x01 },
  { 22050, 33,  7,  0x23 },
  { 16000, 74,  4,  0x19 },
  { 12000, 49,  9,  0x41 },
  { 11025, 31,  16, 0x63 },
  { 8000,  49,  14, 0x59 },
};

static mutex_t g_lock = NXMUTEX_INITIALIZER;
static struct work_s g_work;
static FAR const struct rate_s *g_rate = &g_rates[5];
static bool g_on;                                /* codec and DMA running */
static bool g_phones;
static int g_vol = 50;
static int g_ch = 1;
static uint32_t g_wp;                            /* frames, absolute */
static uint32_t g_rp;
static uint32_t g_last;                          /* DMA position */
static int g_gaps;                               /* underruns so far */
static int g_idle;                               /* ms without data */

static void msleep(int ms)
{
  nxsig_usleep(ms * 1000);
}

static void i2c_init(void)
{
  putreg16(2, I2C_SYSC);                         /* reset */
  up_udelay(10);
  putreg16(0, I2C_PSC);
  putreg16(9, I2C_SCLL);
  putreg16(9, I2C_SCLH);
  putreg16(0, I2C_OA);
  putreg16(0x8000, I2C_CON);
  putreg16(0, I2C_IE);
  putreg16(0, I2C_BUF);
}

/* 7-bit register, 9-bit value */

static int codec_write(int reg, int val)
{
  bool sent = false;
  uint16_t st;

  for (int i = 0; i < 1000 && (getreg16(I2C_STAT) & ST_BB) != 0; i++)
    {
      up_udelay(2);
    }

  putreg16(2, I2C_CNT);
  putreg16(CODEC, I2C_SA);
  putreg16(0xffff, I2C_STAT);
  putreg16(0x8603, I2C_CON);                     /* master, send, start, stop */
  for (int i = 0; i < 5000; i++)
    {
      st = getreg16(I2C_STAT);
      if ((st & ST_NACK) != 0)
        {
          putreg16(0x8000, I2C_CON);
          return -ENXIO;
        }

      if ((st & ST_XRDY) != 0 && !sent)
        {
          putreg16((reg << 1 | val >> 8) | (val & 0xff) << 8, I2C_DATA);
          putreg16(ST_XRDY, I2C_STAT);
          sent = true;
        }
      else if (sent && (st & ST_ARDY) != 0)
        {
          putreg16(ST_ARDY, I2C_STAT);
          return OK;
        }

      up_udelay(1);
    }

  return -ETIMEDOUT;
}

/* The ranges of the stock firmware; 0x79 = 0 dB, 1 dB steps */

static void set_volume(void)
{
  int lo = g_phones ? 0x3b : 0x57;
  int hi = g_phones ? 0x7f : 0x7b;
  int v = g_vol == 0 ? 0 : lo + (hi - lo) * g_vol / 100;

  codec_write(2, 0x80 | v);
  codec_write(3, 0x80 | v);
}

static bool phones_in(void)
{
#ifdef CONFIG_ARCH_BOARD_NUVI200
  return false;
#else
  return (getreg32(G2 + OMAP_GPIO_IN) & PIN_PHONES) != 0;
#endif
}

static void check_phones(void)
{
  g_phones = phones_in();
  putreg32(PIN_AMP, G3 + (g_phones ? OMAP_GPIO_CLR : OMAP_GPIO_SET));
}

static int power_up(void)
{
  int ret;

  memset((FAR void *)RING, 0, FRAMES * 4);
  g_wp = LEAD;
  g_rp = 0;
  g_last = 0;
  g_idle = 0;

  putreg32(getreg32(MCLK_TCLR) | 1, MCLK_TCLR);
  putreg32(0, MCLK_TTGR);
  i2c_init();
  codec_write(15, 0);                            /* reset */
  codec_write(5, 0x08);                          /* soft mute */
  codec_write(4, 0x10);                          /* DAC to output */
  codec_write(0, 0x97);                          /* line in muted */
  codec_write(1, 0x97);
  codec_write(7, 0x02);                          /* I2S, 16 bit, slave */
  codec_write(8, g_rate->codec);
  codec_write(6, 0x60);                          /* all on but osc, clkout */
  ret = codec_write(9, 0x01);
  if (ret < 0)
    {
      return ret;
    }

  /* McBSP1: 6 MHz from the CLKS pin, one 32-bit word per frame */

  putreg16(getreg16(SPCR2) & ~0xc1, SPCR2);
  putreg16((getreg16(SRGR2) & 0xc000) | 0x1000 | g_rate->fper, SRGR2);
  putreg16(0x0f00 | g_rate->div, SRGR1);
  putreg16((getreg16(PCR0) & 0xff7f) | 0x0f0a, PCR0);
  putreg16((getreg16(XCR2) & 0x7ffc) | 1, XCR2);
  putreg16((getreg16(XCR1) & 0x801f) | 0xa0, XCR1);
  up_udelay(200);
  putreg16(getreg16(SPCR2) | 0x2c0, SPCR2);
  up_udelay(200);

  /* DMA: per request one frame of two half words, DXR2 then DXR1 */

  putreg32((getreg32(DMA_MUX) & ~0xfc0) | 0x1c0, DMA_MUX);
  putreg16(0, DMA_CCR);
  putreg16(0x0741, DMA_CSDP);
  putreg16(0, DMA_CICR);
  putreg16(RING & 0xffff, DMA_CSSA);
  putreg16(RING >> 16, DMA_CSSA + 2);
  putreg16(DXR2 & 0xffff, DMA_CDSA);
  putreg16(DXR2 >> 16, DMA_CDSA + 2);
  putreg16(2, DMA_CEN);
  putreg16(FRAMES, DMA_CFN);
  putreg16(1, DMA_CSFI);
  putreg16(1, DMA_CSEI);
  putreg16(1, DMA_CDEI);
  putreg16(0xfffd, DMA_CDFI);
  putreg16(0, DMA_CCR2);
  putreg16(1, DMA_CLNK);
  putreg16(7, DMA_LCH);
  getreg16(DMA_CSR);
  putreg16(CCR_SETUP | CCR_EN, DMA_CCR);
  putreg16(getreg16(SPCR2) | 1, SPCR2);

  check_phones();
  set_volume();
  codec_write(5, 0);
  g_on = true;
  return OK;
}

static void power_down(void)
{
  putreg32(PIN_AMP, G3 + OMAP_GPIO_CLR);
  codec_write(5, 0x08);
  msleep(2);
  putreg16(0, DMA_CCR);
  putreg16(getreg16(SPCR2) & ~0xc1, SPCR2);
  codec_write(6, 0xe8);
  putreg32(getreg32(MCLK_TCLR) & ~1, MCLK_TCLR);
  g_on = false;
}

/* Follow the DMA (lock held).  CSAC holds the low half of the address.  Now
 * and then it reads a little lower than the time before.  Taken as progress
 * that would be almost a whole round, and clear everything still to play.
 */

static void track(void)
{
  uint32_t pos = ((getreg16(DMA_CSAC) - (RING & 0xffff)) & 0xffff) / 4;
  uint32_t d;

  if (!g_on || pos >= FRAMES)
    {
      return;
    }

  d = (pos - g_last) & (FRAMES - 1);
  if (d > FRAMES / 2)
    {
      syslog(LOG_INFO, "pcm: position went back by %lu\n",
             (unsigned long)(FRAMES - d));
      return;
    }

  for (uint32_t i = 0; i < d; i++)
    {
      putreg32(0, RING + 4 * ((g_last + i) & (FRAMES - 1)));
    }

  g_rp += d;
  g_last = pos;
}

static void pcm_work(FAR void *arg)
{
  nxmutex_lock(&g_lock);
  track();
  g_idle = (int32_t)(g_wp - g_rp) <= 0 ? g_idle + 10 : 0;
  if (g_on && phones_in() != g_phones)
    {
      check_phones();
      set_volume();
    }

  if (g_on && g_idle >= 1500)
    {
      power_down();
    }

  if (g_on)
    {
      work_queue(HPWORK, &g_work, pcm_work, NULL, MSEC2TICK(10));
    }

  nxmutex_unlock(&g_lock);
}

static ssize_t pcm_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  FAR const int16_t *s = (FAR const int16_t *)buf;
  int ch = g_ch;
  size_t n = len / (2 * ch);
  int ret;

  nxmutex_lock(&g_lock);
  if (!g_on)
    {
      ret = power_up();
      if (ret < 0)
        {
          syslog(LOG_ERR, "pcm: codec does not answer: %d\n", ret);
          nxmutex_unlock(&g_lock);
          return ret;
        }

      work_queue(HPWORK, &g_work, pcm_work, NULL, MSEC2TICK(10));
    }

  for (size_t i = 0; i < n; )
    {
      track();
      if ((int32_t)(g_wp - g_rp) < 64)
        {
          /* Also counts the restart after a pause of less than 1.5 s */

          syslog(LOG_WARNING, "pcm: gap %d at %lu ms, %ld frames late\n",
                 ++g_gaps, (unsigned long)TICK2MSEC(clock_systime_ticks()),
                 (long)(int32_t)(g_rp - g_wp));
          g_wp = g_rp + LEAD;                    /* underrun: skip ahead */
        }

      while (i < n && g_wp - g_rp < FRAMES - 64)
        {
          int l = s[ch * i];
          int r = s[ch * i + ch - 1];

          if (ch == 2 && !g_phones)
            {
              l = r = (l + r) / 2;
            }

          /* The first half word goes out first: left */

          putreg32((l & 0xffff) | (uint32_t)r << 16, RING + 4 * (g_wp++ & (FRAMES - 1)));
          i++;
        }

      g_idle = 0;
      if (i < n)
        {
          nxmutex_unlock(&g_lock);
          msleep(5);
          nxmutex_lock(&g_lock);
        }
    }

  nxmutex_unlock(&g_lock);
  return len;
}

static int pcm_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  int ret = OK;

  switch (cmd)
    {
      case PCMIOC_SETRATE:
        ret = -EINVAL;
        for (unsigned i = 0; i < sizeof(g_rates) / sizeof(g_rates[0]); i++)
          {
            if (g_rates[i].hz == arg)
              {
                nxmutex_lock(&g_lock);
                if (g_on && g_rate != &g_rates[i])
                  {
                    power_down();                /* the next write restarts */
                  }

                g_rate = &g_rates[i];
                g_ch = 1;
                nxmutex_unlock(&g_lock);
                ret = OK;
              }
          }
        break;

      case PCMIOC_SETCH:
        g_ch = arg == 2 ? 2 : 1;
        break;

      case PCMIOC_SETVOL:
        nxmutex_lock(&g_lock);
        g_vol = arg > 100 ? 100 : (int)arg;
        if (g_on)
          {
            set_volume();
          }

        nxmutex_unlock(&g_lock);
        break;

      case PCMIOC_DRAIN:
        for (int t = 0; t < 600; t++)            /* max 6 s */
          {
            bool empty;

            nxmutex_lock(&g_lock);
            track();
            empty = !g_on || (int32_t)(g_wp - g_rp) <= 0;
            nxmutex_unlock(&g_lock);
            if (empty)
              {
                break;
              }

            msleep(10);
          }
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

int omap16xx_pcm_initialize(void)
{
  putreg32(PIN_AMP, G3 + OMAP_GPIO_CLR);
  return register_driver("/dev/audio0", &g_pcm_fops, 0222, NULL);
}
