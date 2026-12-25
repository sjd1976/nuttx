/****************************************************************************
 * arch/arm/src/common/nuvi_fb.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Framebuffer of the nuvi 52 and the nuvi 1390 (480x272 RGB565, stride 960
 * bytes).  The boot loader has already configured the LCD controller; this
 * driver just exposes that memory as /dev/fb0.  It is mapped uncached, so
 * CPU writes are visible immediately.  Addresses: NUVI_FB_* in chip.h.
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

static uintptr_t g_fbmem = NUVI_FB_DEFAULT;

static int nuvi_getvideoinfo(FAR struct fb_vtable_s *vtable,
                             FAR struct fb_videoinfo_s *vinfo)
{
  memset(vinfo, 0, sizeof(*vinfo));
  vinfo->fmt     = FB_FMT_RGB16_565;
  vinfo->xres    = FB_XRES;
  vinfo->yres    = FB_YRES;
  vinfo->nplanes = 1;
  return OK;
}

static int nuvi_getplaneinfo(FAR struct fb_vtable_s *vtable, int planeno,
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
  .getvideoinfo = nuvi_getvideoinfo,
  .getplaneinfo = nuvi_getplaneinfo,
};

int up_fbinitialize(int display)
{
  uint32_t a = getreg32(NUVI_FB_ADDRREG);

  if (display != 0)
    {
      return -EINVAL;
    }

  /* Use whatever framebuffer address the controller has, if it is plausible
   * (in DRAM and above the NuttX heap); otherwise the known default.
   */

  if (a >= NUVI_FB_RAMFIRST && a + FB_LEN <= NUVI_FB_RAMEND)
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
