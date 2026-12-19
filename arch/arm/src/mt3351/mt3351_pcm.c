/****************************************************************************
 * arch/arm/src/mt3351/mt3351_pcm.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simple PCM output to the nuvi52 speaker: /dev/audio0
 *   write()  16-bit signed little-endian MONO samples (blocks while full)
 *   ioctl(PCMIOC_SETRATE, hz)   48000/44100/32000/24000/22050/16000/
 *                               12000/11025/8000 (default 16000)
 *   ioctl(PCMIOC_SETVOL, 0..100)  volume, 0 = muted (default 50)
 *   ioctl(PCMIOC_DRAIN, 0)      wait until everything queued has played
 *
 * Hardware (the power-up/tone sequence LIVE-confirmed with baremetal/nuvi52/ramprog/tonetest.c):
 * the audio block (0x8004b000) plays a ring buffer in RAM by itself; channel
 * 0 at +0x00 (start, end, read pointer +0x08, +0x10 rate|mono|16-bit,
 * +0x14 volume, +0x18 irq period); +0x100 enables; +0x200 DAC; +0x204
 * digital gain; analog gain 0x80061200; clock gates 45/46/51; speaker
 * amplifier = GPIO 47 (bank 1 bit 15), active high.
 *
 * A 10 ms work item follows the hardware read pointer, zeroes what has been
 * played (an underrun then plays silence instead of looping old audio) and
 * powers everything down after 1.5 s without data.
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

#define AU            0x8004b000u
#define CH0(o)        (AU + (o))
#define GLB           (AU + 0x100)
#define GLB104        (AU + 0x104)
#define IACK          (AU + 0x10c)
#define DACEN         (AU + 0x200)
#define DGAIN         (AU + 0x204)
#define A208          (AU + 0x208)
#define AN110C        0x8006110c
#define AN1200        0x80061200
#define AN1204        0x80061204
#define AN1208        0x80061208
#define AN120C        0x8006120c
#define GPIO_DIR1     0x80002010
#define GPIO_DOUT1    0x80002310
#define AMP           (1u << 15)                    /* GPIO 47 */

#define RING          0x11dd0000u                   /* non-cacheable */
#define RING_SIZE     32768u
#define LEAD          1024u                         /* bytes ahead after an underrun */

#define PCMIOC_SETRATE  _AUDIOIOC(0x70)
#define PCMIOC_SETVOL   _AUDIOIOC(0x71)
#define PCMIOC_DRAIN    _AUDIOIOC(0x72)

struct pcm_s
{
  mutex_t   lock;
  struct work_s work;
  bool      powered;
  bool      running;
  int       rate_code;
  int       vol;
  uint32_t  wp;                                     /* bytes written (abs) */
  uint32_t  rp;                                     /* bytes played (abs) */
  uint32_t  last_hw;                                /* last read pointer */
  int       idle_ms;
};

static struct pcm_s g_pcm =
{
  .lock      = NXMUTEX_INITIALIZER,
  .rate_code = 5,
  .vol       = 50,
};

/* For the battery gauge's load estimate: is the audio block playing? */

int mt3351_pcm_busy(void)
{
  return g_pcm.running;
}

static const uint32_t g_rates[9] =
{
  48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000
};

/* Volume curve: 1..19 ramp the digital gain (0x8004b204[9:4]) from
 * 0x10 to 0x1f; 20..100 keep it at 0x20 and raise the analog L/R gain
 * from 0 to 8.  0 = muted.
 */

#define VOL_DMIN  0x10              /* digital gain at volume 1 */
#define VOL_DMAX  0x20              /* digital gain from VOL_KNEE on */
#define VOL_AMAX  8                 /* analog gain at volume 100 */
#define VOL_KNEE  20

static void msleep(int ms)
{
  nxsig_usleep(ms * 1000);
}

static void pcm_apply_volume(void)
{
  int v = g_pcm.vol;
  int a = v < VOL_KNEE ? 0 : (v - VOL_KNEE) * VOL_AMAX / (100 - VOL_KNEE);
  int d = v == 0 ? 0 :
          v < VOL_KNEE ? VOL_DMIN + (VOL_DMAX - VOL_DMIN) * v / VOL_KNEE :
          VOL_DMAX;

  modifyreg32(DGAIN, 0x3f << 4, (uint32_t)d << 4);
  putreg32(a | (a << 4) | (v == 0 ? 0x300 : 0), AN1200);
}

static void pcm_power_up(void)
{
  putreg32(0x86000, 0x80001344);                    /* clocks on */
  msleep(1);
  putreg32(0x1fc, DGAIN);
  putreg32(0x59, A208);
  modifyreg32(GLB104, 3, 0);
  msleep(1);
  putreg32(2, AN120C);
  modifyreg32(AN110C, 0, 1u << 15);
  modifyreg32(AN1204, 0, 0x1000);
  modifyreg32(DACEN, 1, 0);
  putreg32(0x13, AN1208);
  msleep(1);
  modifyreg32(AN110C, 1u << 15, 0);
  modifyreg32(AN1204, 0x1000, 0);
  putreg32(0x1f, AN1208);
  msleep(2);
  modifyreg32(DGAIN, 0, 0xc);
  modifyreg32(DACEN, 0, 1);
  modifyreg32(DGAIN, 0xc, 0);
  msleep(1);
  pcm_apply_volume();
  msleep(1);
  g_pcm.powered = true;
}

static void pcm_stop(void)
{
  modifyreg32(GPIO_DOUT1, AMP, 0);                  /* amplifier off first */
  msleep(1);
  modifyreg32(GLB, 0x11, 0);
  putreg32(1, IACK);
  putreg32(0, CH0(0x18));
  g_pcm.running = false;
}

static void pcm_power_down(void)
{
  if (g_pcm.running)
    {
      pcm_stop();
    }

  putreg32(2, AN120C);
  putreg32(0x13, AN1208);
  modifyreg32(DACEN, 1, 0);
  modifyreg32(AN110C, 0, 1u << 15);
  modifyreg32(AN1204, 0, 0x1000);
  putreg32(0, AN1208);
  putreg32(0x86000, 0x80001324);                    /* clocks off */
  g_pcm.powered = false;
}

static void pcm_start(void)
{
  g_pcm.last_hw = RING;
  putreg32(RING, CH0(0x00));
  putreg32(RING + RING_SIZE - 1, CH0(0x04));
  putreg32(g_pcm.rate_code | 0x20 | 0x40, CH0(0x10));  /* mono, 16-bit */
  putreg32(0xe38, CH0(0x14));                       /* Garmin's maximum */
  putreg32(RING_SIZE / 2 / 4, CH0(0x18));
  modifyreg32(GLB, 0, 0x11);
  msleep(1);
  modifyreg32(GPIO_DIR1, 0, AMP);
  modifyreg32(GPIO_DOUT1, 0, AMP);
  g_pcm.running = true;
}

/* Follow the hardware read pointer (call with the lock held). */

static void pcm_track(void)
{
  uint32_t hw = getreg32(CH0(0x08));
  uint32_t d;

  if (!g_pcm.running || hw < RING || hw >= RING + RING_SIZE)
    {
      return;
    }

  d = (hw - g_pcm.last_hw) & (RING_SIZE - 1);
  if (d != 0)
    {
      /* zero what was played: an underrun then outputs silence */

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
  size_t done = 0;

  len &= ~1u;
  nxmutex_lock(&g_pcm.lock);

  if (!g_pcm.powered)
    {
      memset((void *)RING, 0, RING_SIZE);
      g_pcm.wp = 0;
      g_pcm.rp = 0;
      pcm_power_up();
      work_queue(HPWORK, &g_pcm.work, pcm_work, NULL, MSEC2TICK(10));
    }

  while (done < len)
    {
      uint32_t space;
      uint32_t n;

      pcm_track();
      if (g_pcm.running && (int32_t)(g_pcm.wp - g_pcm.rp) < 256)
        {
          g_pcm.wp = g_pcm.rp + LEAD;               /* underrun: skip ahead */
        }

      space = RING_SIZE - 512 - (g_pcm.wp - g_pcm.rp);
      if ((int32_t)space <= 0)
        {
          nxmutex_unlock(&g_pcm.lock);
          msleep(5);
          nxmutex_lock(&g_pcm.lock);
          continue;
        }

      n = len - done < space ? len - done : space;
      for (uint32_t i = 0; i < n; i++)
        {
          *(volatile uint8_t *)(RING + ((g_pcm.wp + i) & (RING_SIZE - 1))) =
            (uint8_t)buf[done + i];
        }

      g_pcm.wp += n;
      done += n;
      g_pcm.idle_ms = 0;

      if (!g_pcm.running)
        {
          pcm_start();
        }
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
                g_pcm.rate_code = i;
                if (g_pcm.running)
                  {
                    modifyreg32(CH0(0x10), 0xf, i);
                  }

                nxmutex_unlock(&g_pcm.lock);
                ret = OK;
              }
          }
        break;

      case PCMIOC_SETVOL:
        nxmutex_lock(&g_pcm.lock);
        g_pcm.vol = arg > 100 ? 100 : (int)arg;
        if (g_pcm.powered)
          {
            pcm_apply_volume();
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

int mt3351_pcm_initialize(void)
{
  return register_driver("/dev/audio0", &g_pcm_fops, 0222, NULL);
}
