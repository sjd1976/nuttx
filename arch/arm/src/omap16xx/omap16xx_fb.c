/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_fb.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Framebuffer of the nuvi 350.  The panel is scanned as 240x320 portrait
 * from memory the boot loader set up (32-byte palette, then RGB565), but the
 * unit is used in landscape: logical (x, y) is pixel x * 240 + y.  Programs
 * draw into a cached 320x240 landscape buffer; FBIO_UPDATE turns the changed
 * area onto the panel.  No LCD controller register is written.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>

#include <nuttx/video/fb.h>

#include "arm_internal.h"
#include "chip.h"

#define FB_XRES    320
#define FB_YRES    240
#define FB_STRIDE  (FB_XRES * 2)
#define FB_LEN     (FB_STRIDE * FB_YRES)
#define PALETTE    32
#define BLOCK      16                            /* pixels of a cache line */

static uint16_t g_shadow[FB_YRES][FB_XRES] __attribute__((aligned(32)));
static volatile uint16_t *g_panel;
static bool g_landscape;

static int omap16xx_getvideoinfo(FAR struct fb_vtable_s *vtable,
                                 FAR struct fb_videoinfo_s *vinfo)
{
  memset(vinfo, 0, sizeof(*vinfo));
  vinfo->fmt     = FB_FMT_RGB16_565;
  vinfo->xres    = FB_XRES;
  vinfo->yres    = FB_YRES;
  vinfo->nplanes = 1;
  return OK;
}

static int omap16xx_getplaneinfo(FAR struct fb_vtable_s *vtable, int planeno,
                                 FAR struct fb_planeinfo_s *pinfo)
{
  if (planeno != 0)
    {
      return -EINVAL;
    }

  memset(pinfo, 0, sizeof(*pinfo));
  pinfo->fbmem        = g_shadow;
  pinfo->fblen        = FB_LEN;
  pinfo->stride       = FB_STRIDE;
  pinfo->display      = 0;
  pinfo->bpp          = 16;
  pinfo->xres_virtual = FB_XRES;
  pinfo->yres_virtual = FB_YRES;
  return OK;
}

static int omap16xx_updatearea(FAR struct fb_vtable_s *vtable,
                               FAR const struct fb_area_s *area)
{
  int x1 = area->x + area->w;
  int y1 = area->y + area->h;

  x1 = x1 > FB_XRES ? FB_XRES : x1;
  y1 = y1 > FB_YRES ? FB_YRES : y1;

  if (g_landscape)
    {
      for (int y = area->y; y < y1; y++)
        {
          FAR const uint16_t *src = &g_shadow[y][area->x];
          volatile uint16_t *dst = g_panel + y * FB_XRES + area->x;

          for (int x = area->x; x < x1; x++)
            {
              *dst++ = *src++;
            }
        }

      return OK;
    }

  /* One cache line of columns and rows at a time */

  for (int by = area->y; by < y1; by += BLOCK)
    {
      int ey = by + BLOCK > y1 ? y1 : by + BLOCK;

      for (int bx = area->x; bx < x1; bx += BLOCK)
        {
          int ex = bx + BLOCK > x1 ? x1 : bx + BLOCK;

          for (int x = bx; x < ex; x++)
            {
              FAR const uint16_t *src = &g_shadow[by][x];
              volatile uint16_t *dst = g_panel + x * FB_YRES + by;

              for (int y = by; y < ey; y++, src += FB_XRES)
                {
                  *dst++ = *src;
                }
            }
        }
    }

  return OK;
}

static struct fb_vtable_s g_fbvtable =
{
  .getvideoinfo = omap16xx_getvideoinfo,
  .getplaneinfo = omap16xx_getplaneinfo,
  .updatearea   = omap16xx_updatearea,
};

int up_fbinitialize(int display)
{
  struct fb_area_s all =
  {
    0, 0, FB_XRES, FB_YRES
  };

  uint32_t a = getreg16(OMAP_LCDDMA_TOP) |
               (uint32_t)getreg16(OMAP_LCDDMA_TOP + 2) << 16;

  if (display != 0)
    {
      return -EINVAL;
    }

  /* Only draw where the loader is known to have put the framebuffer */

  if (a != OMAP_FB0_BASE && a != OMAP_FB1_BASE && a != OMAP_FB2_BASE)
    {
      return -ENODEV;
    }

  g_landscape = (getreg32(OMAP_LCD_TIMING0) & 0x3ff) == FB_XRES - 1;
  g_panel = (volatile uint16_t *)(uintptr_t)(a + PALETTE);
  memset(g_shadow, 0, FB_LEN);
  return omap16xx_updatearea(&g_fbvtable, &all);
}

FAR struct fb_vtable_s *up_fbgetvplane(int display, int vplane)
{
  return (display == 0 && vplane == 0) ? &g_fbvtable : NULL;
}

void up_fbuninitialize(int display)
{
}
