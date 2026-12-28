/****************************************************************************
 * arch/arm/src/common/nuvi_touch.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_COMMON_NUVI_TOUCH_H
#define __ARCH_ARM_SRC_COMMON_NUVI_TOUCH_H

#include <nuttx/config.h>
#include <stdbool.h>
#include <stdint.h>

/* Screen size in pixels */

#ifdef CONFIG_ARCH_CHIP_OMAP16XX
#  define NUVI_TOUCH_XRES 320
#  define NUVI_TOUCH_YRES 240
#else
#  define NUVI_TOUCH_XRES 480
#  define NUVI_TOUCH_YRES 272
#endif

struct nuvi_touch_ops_s
{
  FAR int32_t *cal;                  /* 6 x 16.16, TSIOC_SETCALIB/GETCALIB */
  int up_polls;                      /* pen-up polls that end a touch */
  int idle_us;                       /* poll interval with the pen up */

  /* A trusted position in pixels, or false. */

  CODE bool (*read)(FAR int *x, FAR int *y);

  /* Is the pen (still) down?  Asked when read() returned false. */

  CODE bool (*pendown)(void);

  /* Optional: hold back a point far from the previous one (px, py). */

  CODE bool (*outlier)(int x, int y, int px, int py, bool have_prev);

  /* Optional: told before every poll whether a touch is going on. */

  CODE void (*active)(bool on);
};

void nuvi_touch_map(FAR const int32_t *cal, int xsum, int ysum,
                    FAR int *sx, FAR int *sy);
int nuvi_touch_register(FAR const struct nuvi_touch_ops_s *ops);

#endif /* __ARCH_ARM_SRC_COMMON_NUVI_TOUCH_H */
