/****************************************************************************
 * arch/arm/src/sta206x/sta206x_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 1390 resistive touch via the PMIC's touch ADC (I2C 0x48): pen-down
 * = GPIO 21 low in PMIC standby mode (reg 0x08 = 5); X/Y/Z = reg 0x08
 * 0/1/2 + conversion; pen down if Z >= 8, position trusted if Z >= 24
 * (the stock firmware needs 31, i.e. a hard tap).  Polled by a kernel
 * thread every 10 ms; /dev/input0 + /dev/tsinject (as on the nuvi 52).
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

#include "sta206x_pmic.h"

#define Z_MIN     8                               /* untouched Z 0..1; the stock firmware used 31 (hard tap) */
#define TS_TOL    15
#define Z_POS_MIN 24                              /* positions only trusted at firmer pressure */
#define TS_JUMP   40                              /* px: bigger jumps need a confirming sample */

/* Default: the 10-bit ADC's full scale mapped onto the screen (x = X *
 * 480 / 1024, y = 272 - Y * 272 / 1024, 16.16).  A centre tap (raw X 485,
 * Y 515) lands within a few pixels of the centre, the edges less so: run
 * the launcher's touch calibration once (saved in the settings file, loaded
 * with TSIOC_SETCALIB at start).
 */

static int32_t g_cal[6] =
{
  30720, 0, 0, 0, -17408, 17825792
};

static struct touch_lowerhalf_s g_lower;
volatile int g_ts_dbg[10];   /* X1 Y1 Z X2 Y2, n_pendown, n_ok, n_zlow, n_tol, n_err (debug) */

/* GPIO 21 is the PMIC's INT line (latched), not a live pen signal, and a
 * Z conversion straight out of pen-detect standby reads garbage.  What
 * works (tools/pmic1390.py touchlog, live 2026-12-17): convert X, Y, Z in
 * that order; untouched X 0 / Z 0..1, touched Z 170..250.  So one sample
 * = two X,Y,Z triples; pen = both Z >= Z_MIN; positions must agree.
 */

static bool g_pen;

static bool ts_triple(int *x, int *y, int *z)
{
  *x = sta206x_pmic_touch(0);
  *y = sta206x_pmic_touch(1);
  *z = sta206x_pmic_touch(2);
  return *x >= 0 && *y >= 0 && *z >= 0;
}

static bool ts_pendown(void)
{
  return g_pen;
}

static bool ts_read(int *sx, int *sy)
{
  int x1 = 0, y1 = 0, z1 = 0, x2 = 0, y2 = 0, z2 = 0;
  bool ok = ts_triple(&x1, &y1, &z1);

  if (ok && z1 < Z_MIN)                          /* no pen: one triple is enough */
    {
      sta206x_pmic_touch_end();
      g_ts_dbg[5]++;
      g_ts_dbg[7]++;
      g_pen = false;
      return false;
    }

  ok = ok && ts_triple(&x2, &y2, &z2);

  sta206x_pmic_touch_end();
  g_ts_dbg[0] = x1; g_ts_dbg[1] = y1; g_ts_dbg[2] = z1; g_ts_dbg[3] = x2; g_ts_dbg[4] = y2;
  g_ts_dbg[5]++;
  g_pen = ok && z1 >= Z_MIN && z2 >= Z_MIN;
  if (!ok) { g_ts_dbg[9]++; return false; }
  if (!g_pen) { g_ts_dbg[7]++; return false; }
  if (z1 < Z_POS_MIN || z2 < Z_POS_MIN) { g_ts_dbg[7]++; return false; }   /* pen still down */
  if (abs(x1 - x2) > TS_TOL || abs(y1 - y2) > TS_TOL) { g_ts_dbg[8]++; return false; }
  g_ts_dbg[6]++;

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
#define TS_POLL_US      10000                  /* while the pen is down */
#define TS_UP_POLLS     3                      /* light drags dip below Z_MIN for one poll */
#define TS_IDLE_POLL_US 50000                  /* pen up: one X,Y,Z check */

/* A point far from the previous one is held back once; it is accepted
 * only if the next sample lands near it (a real fast stroke), otherwise
 * it was a glitch and is dropped.
 */

static bool ts_outlier(int x, int y, int px, int py, bool have_prev)
{
  static bool pending;
  static int qx;
  static int qy;

  if (!have_prev || (abs(x - px) <= TS_JUMP && abs(y - py) <= TS_JUMP))
    {
      pending = false;
      return false;
    }

  if (pending && abs(x - qx) <= TS_JUMP / 2 && abs(y - qy) <= TS_JUMP / 2)
    {
      pending = false;
      return false;                              /* confirmed */
    }

  pending = true;
  qx = x;
  qy = y;
  g_ts_dbg[8]++;
  return true;
}

static int ts_thread(int argc, FAR char *argv[])
{
  int hx[TS_DELAY + 1];
  int hy[TS_DELAY + 1];
  int nheld = 0;
  bool down = false;
  int nup = 0;                                   /* consecutive pen-up polls */
  int lx = 0;
  int ly = 0;

  for (; ; )
    {
      int x;
      int y;

      extern volatile bool g_pmic_fast;
      g_pmic_fast = down || nheld;
      nxsig_usleep(down || nheld ? TS_POLL_US : TS_IDLE_POLL_US);

      if (ts_read(&x, &y) && !ts_outlier(x, y, nheld ? hx[nheld - 1] : lx,
                                         nheld ? hy[nheld - 1] : ly,
                                         down || nheld))
        {
          nup = 0;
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
      else if (!ts_pendown() && ++nup >= TS_UP_POLLS)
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

int sta206x_touch_initialize(void)
{
  int ret;

  sta206x_pmic_write(0x08, 5);                   /* pen-detect standby */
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
