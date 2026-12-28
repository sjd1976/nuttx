/****************************************************************************
 * arch/arm/src/common/nuvi_touch.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Touchscreen upper part, shared by the nuvi 52 and the nuvi 1390: polling
 * thread with the lift-off filter, calibration, /dev/input0 and
 * /dev/tsinject.  Reading the panel is up to the chip (mt3351_touch.c,
 * sta206x_touch.c).
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>

#include <nuttx/clock.h>
#include <nuttx/kthread.h>
#include <nuttx/signal.h>
#include <nuttx/input/touchscreen.h>
#include <nuttx/fs/fs.h>

#include "nuvi_touch.h"

static struct touch_lowerhalf_s g_lower;
static FAR const struct nuvi_touch_ops_s *g_ops;

/* Raw position (sums of two samples) to pixels, 16.16 fixed point. */

void nuvi_touch_map(FAR const int32_t *cal, int xsum, int ysum,
                    FAR int *sx, FAR int *sy)
{
  int32_t X = xsum / 2;
  int32_t Y = ysum / 2;
  int32_t x = (int32_t)(((int64_t)cal[0] * X + (int64_t)cal[1] * Y +
                         cal[2]) >> 16);
  int32_t y = (int32_t)(((int64_t)cal[3] * X + (int64_t)cal[4] * Y +
                         cal[5]) >> 16);

  *sx = x < 0 ? 0 : x >= NUVI_TOUCH_XRES ? NUVI_TOUCH_XRES - 1 : x;
  *sy = y < 0 ? 0 : y >= NUVI_TOUCH_YRES ? NUVI_TOUCH_YRES - 1 : y;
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

      if (g_ops->active != NULL)
        {
          g_ops->active(down || nheld);
        }

      nxsig_usleep(down || nheld ? TS_POLL_US : g_ops->idle_us);

      if (g_ops->read(&x, &y) &&
          (g_ops->outlier == NULL ||
           !g_ops->outlier(x, y, nheld ? hx[nheld - 1] : lx,
                           nheld ? hy[nheld - 1] : ly, down || nheld)))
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
      else if (!g_ops->pendown() && ++nup >= g_ops->up_polls)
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
        memcpy(g_ops->cal, m, 6 * sizeof(int32_t));
        leave_critical_section(flags);
        return OK;

      case TSIOC_GETCALIB:
        memcpy(m, g_ops->cal, 6 * sizeof(int32_t));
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

int nuvi_touch_register(FAR const struct nuvi_touch_ops_s *ops)
{
  int ret;

  g_ops = ops;
  memset(&g_lower, 0, sizeof(g_lower));
  g_lower.maxpoint = 1;
  g_lower.xres     = NUVI_TOUCH_XRES;
  g_lower.yres     = NUVI_TOUCH_YRES;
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
