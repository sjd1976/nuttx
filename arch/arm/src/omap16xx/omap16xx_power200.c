/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power200.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * nuvi 200: battery readings (/dev/power itself: omap16xx_power.c).
 *
 *   GPIO2.11  external power (0 = present)
 *   GPIO3.9   stays high as the loader leaves it (probably USB current)
 *
 * Only the GPS receiver can measure the battery: its service writes "bat
 * MILLIVOLTS" and "temp CELSIUS" to /dev/power.  There is no gauge, and no
 * way to stop the charger: chg= is what its status output says.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/clock.h>

#include "arm_internal.h"
#include "chip.h"
#include "omap16xx_power.h"

#define PIN_NOEXT    (1u << 11)                  /* G2 */
#define PIN_KEY      (1u << 0)                   /* G3 */
#define PIN_HOLD     (1u << 8)                   /* G4 */
#define STALE        SEC2TICK(11 * 60)           /* measured every 10 min */

/* Measured, not open circuit: two runs from full to empty with screen and
 * GPS on, as whenever there is a reading.  Percent = time left.
 */

static const struct pwr_curve_s g_curve[] =
{
  {3074, 0}, {3102, 5}, {3129, 10}, {3183, 20}, {3237, 30}, {3294, 40},
  {3359, 50}, {3427, 60}, {3499, 70}, {3585, 80}, {3706, 90}, {3760, 95},
  {3846, 100}
};

static int g_mv;
static int g_temp = TEMP_NONE;
static clock_t g_mv_time;
static clock_t g_temp_time;

bool pwr_board_ext(void)
{
  return (getreg32(PWR_G2 + OMAP_GPIO_IN) & PIN_NOEXT) == 0;
}

void pwr_board_update(void)
{
  static bool ext;
  clock_t now = clock_systime_ticks();

  if (g_pwr.ext != ext)
    {
      ext = g_pwr.ext;
      g_mv = 0;                                  /* supply, not battery */
    }

  if (now - g_mv_time >= STALE)
    {
      g_mv = 0;
    }

  if (now - g_temp_time >= STALE)
    {
      g_temp = TEMP_NONE;
    }

  g_pwr.mv = g_mv;
  g_pwr.raw_mv = g_mv;
  g_pwr.temp = g_temp;
  g_pwr.why = "-";
  if (!ext)
    {
      g_pwr.chg = "off";
      g_pwr.pct = g_mv > 0 ? pwr_curve(g_curve, g_mv) : -1;
    }
  else
    {
      /* The voltage on external power says nothing about the charge */

      g_pwr.pct = g_pwr.stat == CHGSTAT_DONE ? 100 : -1;
      switch (g_pwr.stat)
        {
          case CHGSTAT_WAIT:
            g_pwr.chg = "wait";
            break;

          case CHGSTAT_CHARGE:
            g_pwr.chg = "charge";
            break;

          case CHGSTAT_DONE:
            g_pwr.chg = "full";
            break;

          default:
            g_pwr.chg = "fault";
            g_pwr.why = g_pwr.stat == CHGSTAT_TEMP ? "temperature" :
                        g_pwr.stat == CHGSTAT_BATTERY ? "battery" :
                        "unknown";
            break;
        }
    }

  g_pwr.chg_s = ext && g_pwr.stat == CHGSTAT_CHARGE ? g_pwr.chg_s + 1 : 0;
}

int pwr_board_write(FAR const char *cmd)
{
  int v;

  if (strncmp(cmd, "bat ", 4) == 0)
    {
      v = atoi(cmd + 4);
      if (v < 0 || v > 6000)
        {
          return -EINVAL;
        }

      g_mv = v;
      g_mv_time = clock_systime_ticks();
      return OK;
    }

  if (strncmp(cmd, "temp ", 5) == 0)
    {
      v = atoi(cmd + 5);
      if (v < -40 || v > 120)
        {
          return -EINVAL;
        }

      g_temp = v;
      g_temp_time = clock_systime_ticks();
      return OK;
    }

  return -EINVAL;
}

int pwr_board_extra(FAR char *buf, size_t size)
{
  return 0;
}

int pwr_board_init(void)
{
  /* The pins must be as the loader leaves them */

  return (getreg32(PWR_G3 + OMAP_GPIO_DIR) & PIN_KEY) == 0 ||
         (getreg32(PWR_G2 + OMAP_GPIO_DIR) & PIN_NOEXT) == 0 ||
         (getreg32(PWR_G4 + OMAP_GPIO_DIR) & PIN_HOLD) != 0 ? -ENODEV : OK;
}
