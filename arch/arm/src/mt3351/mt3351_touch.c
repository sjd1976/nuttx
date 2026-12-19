/****************************************************************************
 * arch/arm/src/mt3351/mt3351_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * 4-wire resistive touch on the MT3351 touch/AUXADC block (0x80034000),
 * LIVE-confirmed with the usbdebug monitor:
 *   pen-down = bit1 of 0x80034040
 *   sample: 0x8003403c = ch << 4 (X=5, Y=1), set bit0 of 0x80034040, wait
 *   for GPIO 0x36 (X) / 0x39 (Y), wait bit0 clear, read 0x80034044.
 * Factory calibration (panel id 10) maps raw X/Y to 480x272 pixels.
 * Polled by a kernel thread every 10 ms; reports via the NuttX touchscreen
 * upper half (/dev/input0).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>
#include <nuttx/input/touchscreen.h>
#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"

#define TS_CMD    0x8003403c
#define TS_CTL    0x80034040
#define TS_DATA   0x80034044
#define GPIO_IN   0x80002400
#define TIMER2    0x8002a068              /* 914,062 Hz free-running */

#define CH_X      5
#define CH_Y      1

/* Max raw difference between the two X (and two Y) reads of one sample.
 * Was 8: owner found it needed hard presses; light touches read noisier.
 * The lift-off filter now catches the stray samples a looser value lets in.
 */

#define TS_TOL    20

/* Calibration from the launcher's 5-point Calibrate screen on this unit
 * (redone 2026-12-17: the 2026-11-22 values had drifted).  The factory
 * calibration the boot loader leaves was off by several pixels.
 */

/* Live calibration; TSIOC_SETCALIB/TSIOC_GETCALIB (arg: int32_t[6], same
 * format) replace/read it, e.g. from the launcher's calibration screen.
 */

static int32_t g_cal[6] =
{
  40173, -78, -5332323, -139, 35509, -9665888
};

static struct touch_lowerhalf_s g_lower;

static int gpio_in(int pin)
{
  return (getreg32(GPIO_IN + (pin >> 5) * 0x10) >> (pin & 31)) & 1;
}

static int ts_channel(int ch, uint16_t *out)
{
  int pin = (ch == CH_X) ? 0x36 : 0x39;
  uint32_t t;

  putreg32((uint32_t)(ch & 7) << 4, TS_CMD);
  modifyreg32(TS_CTL, 0, 1);                     /* start */

  t = getreg32(TIMER2);
  while (!gpio_in(pin) && getreg32(TIMER2) - t <= 0x32);

  t = getreg32(TIMER2);
  while (getreg32(TIMER2) - t < 3);              /* settle */

  t = getreg32(TIMER2);
  while (getreg32(TS_CTL) & 1)
    {
      if (getreg32(TIMER2) - t > 9141)           /* ~10 ms */
        {
          return 0;
        }
    }

  *out = (uint16_t)getreg32(TS_DATA);
  return 1;
}

static bool ts_pendown(void)
{
  return (getreg32(TS_CTL) & 2) != 0;
}

/* Sample X and Y twice; accept only if both reads agree (filters the
 * noisy samples taken while the pen is landing or lifting).
 */

static bool ts_read(int *sx, int *sy)
{
  uint16_t x1, y1, x2, y2;
  irqstate_t flags;
  bool ok;

  flags = enter_critical_section();
  ok = ts_channel(CH_X, &x1) && ts_channel(CH_Y, &y1) &&
       ts_channel(CH_X, &x2) && ts_channel(CH_Y, &y2);
  leave_critical_section(flags);

  if (!ok || abs(x1 - x2) > TS_TOL || abs(y1 - y2) > TS_TOL || !ts_pendown())
    {
      return false;
    }

  int32_t X = (x1 + x2) / 2;
  int32_t Y = (y1 + y2) / 2;
  int32_t x = (int32_t)(((int64_t)g_cal[0] * X + (int64_t)g_cal[1] * Y +
                         g_cal[2]) >> 16);
  int32_t y = (int32_t)(((int64_t)g_cal[3] * X + (int64_t)g_cal[4] * Y +
                         g_cal[5]) >> 16);

  *sx = x < 0 ? 0 : x > 479 ? 479 : x;
  *sy = y < 0 ? 0 : y > 271 ? 271 : y;
  return true;
}

static void ts_report(uint8_t flags, int x, int y)
{
  struct touch_sample_s s;

  memset(&s, 0, sizeof(s));
  s.npoints            = 1;
  s.point[0].id        = 0;
  s.point[0].flags     = flags;
  s.point[0].x         = x;
  s.point[0].y         = y;
  s.point[0].timestamp = TICK2USEC(clock_systime_ticks());
  touch_event(g_lower.priv, &s);
}

/* Lift-off filter: a sample is only reported once TS_DELAY further good
 * samples have followed it; when the pen lifts, the held-back samples
 * (where the noisy lift-off readings end up) are discarded.
 */

#define TS_DELAY 1
#define TS_POLL_US 10000

static int ts_thread(int argc, FAR char *argv[])
{
  int hx[TS_DELAY + 1];
  int hy[TS_DELAY + 1];
  int nheld = 0;
  bool down = false;
  int lx = 0;
  int ly = 0;

  for (; ; )
    {
      int x;
      int y;

      nxsig_usleep(TS_POLL_US);

      if (ts_pendown() && ts_read(&x, &y))
        {
          hx[nheld] = x;
          hy[nheld] = y;
          nheld++;

          if (nheld > TS_DELAY)
            {
              int ox = hx[0];
              int oy = hy[0];

              for (int i = 0; i < TS_DELAY; i++)
                {
                  hx[i] = hx[i + 1];
                  hy[i] = hy[i + 1];
                }

              nheld = TS_DELAY;

              if (!down)
                {
                  ts_report(TOUCH_DOWN | TOUCH_ID_VALID | TOUCH_POS_VALID,
                            ox, oy);
                  down = true;
                }
              else if (ox != lx || oy != ly)
                {
                  ts_report(TOUCH_MOVE | TOUCH_ID_VALID | TOUCH_POS_VALID,
                            ox, oy);
                }

              lx = ox;
              ly = oy;
            }
        }
      else if (!ts_pendown())
        {
          nheld = 0;                             /* drop lift-off samples */
          if (down)
            {
              ts_report(TOUCH_UP | TOUCH_ID_VALID | TOUCH_POS_VALID, lx, ly);
              down = false;
            }
        }
    }

  return 0;
}

static int ts_control(FAR struct touch_lowerhalf_s *lower, int cmd,
                      unsigned long arg)
{
  FAR int32_t *m = (FAR int32_t *)arg;
  irqstate_t flags;

  if (m == NULL)
    {
      return -EINVAL;
    }

  switch (cmd)
    {
      case TSIOC_SETCALIB:
        flags = enter_critical_section();
        memcpy(g_cal, m, sizeof(g_cal));
        leave_critical_section(flags);
        return OK;

      case TSIOC_GETCALIB:
        memcpy(m, g_cal, sizeof(g_cal));
        return OK;

      default:
        return -ENOTTY;
    }
}

/* Touch injection for automated tests: /dev/tsinject takes one text
 * command per write, and reports samples exactly like the pen would:
 *   t X Y [MS]              tap (down, hold MS = 80 ms, up)
 *   s X1 Y1 X2 Y2 [MS]      swipe in 10 ms steps over MS = 300 ms
 *   d X Y / m X Y / u       raw down / move / up
 */

static void inj_exec(const char *cmd);

/* NSH's echo writes word by word: collect until a newline. */

static ssize_t inj_write(FAR struct file *filep, FAR const char *buf,
                         size_t len)
{
  static char line[64];
  static size_t nline;

  for (size_t i = 0; i < len; i++)
    {
      if (buf[i] == '\n' || buf[i] == ';')
        {
          line[nline] = '\0';
          if (nline > 0)
            {
              inj_exec(line);
            }

          nline = 0;
        }
      else if (nline < sizeof(line) - 1)
        {
          line[nline++] = buf[i];
        }
    }

  return len;
}

static void inj_exec(const char *cmd)
{
  int a[5] = { 0, 0, 0, 0, 0 };
  int na;
  char op;

  while (*cmd == ' ')
    {
      cmd++;
    }

  op = cmd[0];
  na = sscanf(cmd + 1, "%d %d %d %d %d", &a[0], &a[1], &a[2], &a[3],
              &a[4]);
  syslog(LOG_INFO, "tsinject: %c %d %d %d %d (%d args)\n", op, a[0], a[1],
         a[2], a[3], na);

  switch (op)
    {
      case 't':
        if (na < 2)
          {
            return;
          }

        ts_report(TOUCH_DOWN | TOUCH_ID_VALID | TOUCH_POS_VALID, a[0], a[1]);
        nxsig_usleep((na >= 3 ? a[2] : 80) * 1000);
        ts_report(TOUCH_UP | TOUCH_ID_VALID | TOUCH_POS_VALID, a[0], a[1]);
        break;

      case 's':
        {
          int ms = na >= 5 ? a[4] : 300;
          int steps = ms / 10 > 1 ? ms / 10 : 2;

          if (na < 4)
            {
              return;
            }

          ts_report(TOUCH_DOWN | TOUCH_ID_VALID | TOUCH_POS_VALID, a[0], a[1]);
          for (int i = 1; i <= steps; i++)
            {
              nxsig_usleep(10000);
              ts_report(TOUCH_MOVE | TOUCH_ID_VALID | TOUCH_POS_VALID,
                        a[0] + (a[2] - a[0]) * i / steps,
                        a[1] + (a[3] - a[1]) * i / steps);
            }

          ts_report(TOUCH_UP | TOUCH_ID_VALID | TOUCH_POS_VALID, a[2], a[3]);
        }
        break;

      case 'd':
      case 'm':
        if (na < 2)
          {
            return;
          }

        ts_report((op == 'd' ? TOUCH_DOWN : TOUCH_MOVE) | TOUCH_ID_VALID |
                  TOUCH_POS_VALID, a[0], a[1]);
        break;

      case 'u':
        ts_report(TOUCH_UP | TOUCH_ID_VALID | TOUCH_POS_VALID,
                  na >= 1 ? a[0] : 0, na >= 2 ? a[1] : 0);
        break;

      default:
        return;
    }

}

static const struct file_operations g_inj_fops =
{
  .write = inj_write,
};

int mt3351_touch_initialize(void)
{
  int ret;

  memset(&g_lower, 0, sizeof(g_lower));
  g_lower.maxpoint = 1;
  g_lower.xres     = 480;
  g_lower.yres     = 272;
  g_lower.control  = ts_control;

  ret = touch_register(&g_lower, "/dev/input0", 8);
  if (ret < 0)
    {
      return ret;
    }

  register_driver("/dev/tsinject", &g_inj_fops, 0222, NULL);
  ret = kthread_create("touch", 100, 2048, ts_thread, NULL);
  return ret < 0 ? ret : OK;
}
