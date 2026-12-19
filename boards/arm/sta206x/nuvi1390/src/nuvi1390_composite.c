/****************************************************************************
 * boards/arm/sta206x/nuvi1390/src/nuvi1390_composite.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB composite device (CONFIG_STA206X_USBDEV "usbdrive" config):
 *   CDC/ACM console: EP2 INT IN, EP2 OUT, EP3 IN (16-byte FIFOs)
 *   mass storage:    EP1 IN/OUT (64-byte packets; EP1 has the big FIFOs)
 *     LUN 0 = the GARMIN volume (/dev/garmin), READ-ONLY.
 * The MUSB FIFOs are fixed on this SoC: EP1 rx 512 / tx 128, EP2/3 16.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <syslog.h>

#include <nuttx/board.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/cdcacm.h>
#include <nuttx/usb/usbmsc.h>
#include <nuttx/usb/composite.h>

#if defined(CONFIG_USBDEV_COMPOSITE) && defined(CONFIG_USBMSC_COMPOSITE)

static FAR void *g_mschandle;

static int board_mscclassobject(int minor,
                                FAR struct usbdev_devinfo_s *devinfo,
                                FAR struct usbdevclass_driver_s **classdev)
{
  int ret = usbmsc_configure(1, &g_mschandle);

  if (ret < 0)
    {
      return ret;
    }

  ret = usbmsc_bindlun(g_mschandle, "/dev/garmin", 0, 0, 0, true);
  if (ret < 0)
    {
      syslog(LOG_WARNING, "usbdrive: GARMIN LUN not bound: %d\n", ret);
    }

  ret = usbmsc_classobject(g_mschandle, devinfo, classdev);
  if (ret < 0)
    {
      usbmsc_uninitialize(g_mschandle);
      g_mschandle = NULL;
    }

  return ret;
}

static void board_mscuninitialize(FAR struct usbdevclass_driver_s *classdev)
{
  if (g_mschandle != NULL)
    {
      usbmsc_uninitialize(g_mschandle);
      g_mschandle = NULL;
    }
}

int board_composite_initialize(int port)
{
  return OK;
}

int board_usbmsc_initialize(int port)
{
  return OK;
}

FAR void *board_composite_connect(int port, int configid)
{
  struct composite_devdesc_s dev[2];
  int ifnobase = 0;
  int strbase  = COMPOSITE_NSTRIDS;

  cdcacm_get_composite_devdesc(&dev[0]);
  dev[0].classobject      = cdcacm_classobject;
  dev[0].uninitialize     = cdcacm_uninitialize;
  dev[0].devinfo.ifnobase = ifnobase;
  dev[0].minor            = 0;
  dev[0].devinfo.strbase  = strbase;
  dev[0].devinfo.epno[CDCACM_EP_INTIN_IDX]   = 2;
  dev[0].devinfo.epno[CDCACM_EP_BULKIN_IDX]  = 3;
  dev[0].devinfo.epno[CDCACM_EP_BULKOUT_IDX] = 2;
  ifnobase += dev[0].devinfo.ninterfaces;
  strbase  += dev[0].devinfo.nstrings;

  usbmsc_get_composite_devdesc(&dev[1]);
  dev[1].classobject      = board_mscclassobject;
  dev[1].uninitialize     = board_mscuninitialize;
  dev[1].devinfo.ifnobase = ifnobase;
  dev[1].minor            = 0;
  dev[1].devinfo.strbase  = strbase;
  dev[1].devinfo.epno[USBMSC_EP_BULKIN_IDX]  = 1;
  dev[1].devinfo.epno[USBMSC_EP_BULKOUT_IDX] = 1;

  return composite_initialize(composite_getdevdescs(), dev, 2);
}

#endif
