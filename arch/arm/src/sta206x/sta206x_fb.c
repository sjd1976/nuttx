/****************************************************************************
 * arch/arm/src/sta206x/sta206x_fb.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Framebuffer for the nuvi1390 480x272 RGB565 panel.  The boot loader has
 * already configured the PL110 LCD controller with the upper panel base at
 * STA_FB_BASE (0x03f80800), stride 960 bytes; this driver just exposes that
 * memory as /dev/fb0.  The framebuffer RAM is mapped uncached (also with
 * CONFIG_STA206X_DCACHE), so CPU writes are visible immediately.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>

#include <nuttx/video/fb.h>

#include "arm_internal.h"
#include "chip.h"

#define FB_XRES    480
#define FB_YRES    272
#define FB_STRIDE  (FB_XRES * 2)
#define FB_LEN     (FB_STRIDE * FB_YRES)

#define LCD_L0_ADDR  STA_LCD_UPBASE       /* PL110 upper panel base */
#define FB_DEFAULT   STA_FB_BASE          /* as left by the loader */

static uintptr_t g_fbmem = FB_DEFAULT;

static int sta206x_getvideoinfo(FAR struct fb_vtable_s *vtable,
                               FAR struct fb_videoinfo_s *vinfo)
{
  memset(vinfo, 0, sizeof(*vinfo));
  vinfo->fmt     = FB_FMT_RGB16_565;
  vinfo->xres    = FB_XRES;
  vinfo->yres    = FB_YRES;
  vinfo->nplanes = 1;
  return OK;
}

static int sta206x_getplaneinfo(FAR struct fb_vtable_s *vtable, int planeno,
                               FAR struct fb_planeinfo_s *pinfo)
{
  if (planeno != 0)
    {
      return -EINVAL;
    }

  memset(pinfo, 0, sizeof(*pinfo));
  pinfo->fbmem        = (FAR void *)g_fbmem;
  pinfo->fblen        = FB_LEN;
  pinfo->stride       = FB_STRIDE;
  pinfo->display      = 0;
  pinfo->bpp          = 16;
  pinfo->xres_virtual = FB_XRES;
  pinfo->yres_virtual = FB_YRES;
  return OK;
}

static struct fb_vtable_s g_fbvtable =
{
  .getvideoinfo = sta206x_getvideoinfo,
  .getplaneinfo = sta206x_getplaneinfo,
};

int up_fbinitialize(int display)
{
  uint32_t a = getreg32(LCD_L0_ADDR);

  if (display != 0)
    {
      return -EINVAL;
    }

  /* Use whatever layer 0 address the controller has, if it is plausible
   * (in DRAM and above the NuttX heap); otherwise the known default.
   */

  if (a >= 0x03e00000 && a + FB_LEN <= 0x04000000)
    {
      g_fbmem = a;
    }

  /* Clear the monitor's status squares so the screen starts black. */

  memset((FAR void *)g_fbmem, 0, FB_LEN);
  return OK;
}

FAR struct fb_vtable_s *up_fbgetvplane(int display, int vplane)
{
  return (display == 0 && vplane == 0) ? &g_fbvtable : NULL;
}

void up_fbuninitialize(int display)
{
}
