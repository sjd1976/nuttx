/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_power.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Between the common part of /dev/power (omap16xx_power.c) and the one that
 * measures the battery (omap16xx_power350.c, omap16xx_power200.c).
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_OMAP16XX_OMAP16XX_POWER_H
#define __ARCH_ARM_SRC_OMAP16XX_OMAP16XX_POWER_H

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PWR_G1       0xfffbe400
#define PWR_G2       0xfffbec00
#define PWR_G3       0xfffbb400
#define PWR_G4       0xfffbbc00

#define TEMP_NONE    -99

/* What the status output of the charger chip says */

enum chgstat_e
{
  CHGSTAT_WAIT = 0,                              /* not watched long enough */
  CHGSTAT_CHARGE,                                /* low */
  CHGSTAT_DONE,                                  /* high: full, or idle */
  CHGSTAT_TEMP,                                  /* blinks slowly */
  CHGSTAT_BATTERY,                               /* blinks fast */
  CHGSTAT_ODD                                    /* anything else */
};

struct pwr_s
{
  int       mv;                                  /* 0 = not known */
  int       raw_mv;
  int       pct;                                 /* -1 = not known */
  int       ma;                                  /* < 0: discharging */
  int       temp;                                /* C */
  int       low;                                 /* s until switched off */
  int       chg_s;                               /* charging for */
  bool      ext;
  enum chgstat_e stat;
  const char *chg;                               /* off wait pause charge */
  const char *why;                               /* full fault, and reason */
};

extern struct pwr_s g_pwr;

/* Charge from a voltage; the table ends with the entry for 100 */

struct pwr_curve_s
{
  int16_t mv;
  int16_t pct;
};

int pwr_curve(const struct pwr_curve_s *t, int mv);

/* The unit's part */

int  pwr_board_init(void);
bool pwr_board_ext(void);                        /* external power */
void pwr_board_update(void);                     /* once per second */
int  pwr_board_write(const char *cmd);           /* a command, or -EINVAL */
int  pwr_board_extra(char *buf, size_t size);    /* more fields */

#endif
