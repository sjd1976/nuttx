/****************************************************************************
 * boards/arm/mt3351/nuvi52/src/nuvi52_composite.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB composite device: CDC/ACM console (EP1 OUT, EP2 INT IN, EP3 IN) +
 * mass storage (EP4 IN/OUT) with two LUNs:
 *   LUN 0  microSD (/dev/mmcsd0), read/write, only while "USB drive" mode
 *          is on (otherwise "medium not present")
 *   LUN 1  GARMIN volume (/dev/garmin): read-only for the PC; with
 *          CONFIG_MT3351_EMMC_WRITE read-write while "USB drive" mode is
 *          on (NuttX unmounts /mnt/garmin meanwhile)
 *
 * /dev/usbdrive: write "1" = unmount /mnt/garmin (when writable) and
 * /mnt/sd in NuttX and give them to the PC; write "0" = take them back and
 * mount them again; read -> "ON SD\n" (ON: mode on, SD: card exported).
 * NuttX and the PC never have a volume at the same time.  Without a card
 * the mode still works when the GARMIN volume can be exported.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <string.h>
#include <syslog.h>
#include <sys/mount.h>

#include <nuttx/board.h>
#include <nuttx/fs/fs.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/cdcacm.h>
#include <nuttx/usb/usbmsc.h>
#include <nuttx/usb/composite.h>

#include "chip.h"
#include "nuvi52_usbnet.h"

#if defined(CONFIG_USBDEV_COMPOSITE) && defined(CONFIG_USBMSC_COMPOSITE)

static FAR void *g_mschandle;
static bool g_drive_on;
static bool g_drive_sd;                  /* microSD exported */
static bool g_drive_garmin;              /* GARMIN exported read-write */

static int board_mscclassobject(int minor, FAR struct usbdev_devinfo_s *devinfo,
                                FAR struct usbdevclass_driver_s **classdev)
{
  int ret;

  mt3351_fbdbg(19, 0xffff);                      /* white: msc classobject */
  ret = usbmsc_configure(2, &g_mschandle);
  mt3351_fbdbg(20, ret < 0 ? 0xf800 : 0x07e0);
  if (ret < 0)
    {
      return ret;
    }

  /* LUN 1: the GARMIN volume, read-only.  LUN 0 stays empty until the user
   * switches "USB drive" on.
   */

  ret = usbmsc_bindlun(g_mschandle, "/dev/garmin", 1, 0, 0, true);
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

/* Referenced by boardctl(); mass storage is only used inside the composite
 * device here.
 */

int board_usbmsc_initialize(int port)
{
  return OK;
}

FAR void *board_composite_connect(int port, int configid)
{
  struct composite_devdesc_s dev[3];
  int ndev = 2;
  int ifnobase = 0;
  int strbase  = COMPOSITE_NSTRIDS;
  FAR void *h;

  mt3351_fbdbg(17, 0xffe0);                      /* yellow: composite connect */

  /* CDC/ACM console */

  cdcacm_get_composite_devdesc(&dev[0]);
  dev[0].classobject      = cdcacm_classobject;  /* not filled in by the */
  dev[0].uninitialize     = cdcacm_uninitialize; /* devdesc helper       */
  dev[0].devinfo.ifnobase = ifnobase;
  dev[0].minor            = 0;
  dev[0].devinfo.strbase  = strbase;
  dev[0].devinfo.epno[CDCACM_EP_INTIN_IDX]   = 2;
  dev[0].devinfo.epno[CDCACM_EP_BULKIN_IDX]  = 3;
  dev[0].devinfo.epno[CDCACM_EP_BULKOUT_IDX] = 1;
  ifnobase += dev[0].devinfo.ninterfaces;
  strbase  += dev[0].devinfo.nstrings;

  /* Mass storage */

  usbmsc_get_composite_devdesc(&dev[1]);
  dev[1].classobject      = board_mscclassobject;
  dev[1].uninitialize     = board_mscuninitialize;
  dev[1].devinfo.ifnobase = ifnobase;
  dev[1].minor            = 0;
  dev[1].devinfo.strbase  = strbase;
  dev[1].devinfo.epno[USBMSC_EP_BULKIN_IDX]  = 4;
  dev[1].devinfo.epno[USBMSC_EP_BULKOUT_IDX] = 4;

#ifdef CONFIG_NUVI52_USBNET
  /* Network link to an ESP32 host */

  nuvi52_usbnet_devdesc(&dev[2]);
  dev[2].devinfo.ifnobase = ifnobase + dev[1].devinfo.ninterfaces;
  dev[2].devinfo.strbase  = strbase + dev[1].devinfo.nstrings;
  ndev = 3;
#endif

  h = composite_initialize(composite_getdevdescs(), dev, ndev);
  mt3351_fbdbg(18, h != NULL ? 0x07e0 : 0xf800);
  return h;
}

/* "USB drive" mode */

static int drive_set(bool on)
{
  int ret;

  if (g_mschandle == NULL)
    {
      return -ENODEV;
    }

  if (on == g_drive_on)
    {
      return OK;
    }

  if (on)
    {
#ifdef CONFIG_MT3351_EMMC_WRITE
      ret = nx_umount2("/mnt/garmin", 0);
      if (ret < 0 && ret != -EINVAL && ret != -ENOENT)
        {
          syslog(LOG_WARNING, "usbdrive: GARMIN busy, not exported (%d)\n",
                 ret);
          return ret;                     /* a file is still open */
        }

      usbmsc_unbindlun(g_mschandle, 1);
      ret = usbmsc_bindlun(g_mschandle, "/dev/garmin", 1, 0, 0, false);
      if (ret < 0)
        {
          usbmsc_bindlun(g_mschandle, "/dev/garmin", 1, 0, 0, true);
          nx_mount("/dev/garmin", "/mnt/garmin", "vfat", 0, NULL);
          return ret;
        }

      g_drive_garmin = true;
#endif

      g_drive_sd = false;
      ret = nx_umount2("/mnt/sd", 0);
      if (ret < 0 && ret != -EINVAL && ret != -ENOENT)
        {
          syslog(LOG_WARNING, "usbdrive: card busy, not exported (%d)\n",
                 ret);                    /* a file is still open */
        }
      else
        {
          ret = usbmsc_bindlun(g_mschandle, "/dev/mmcsd0", 0, 0, 0, false);
          if (ret < 0)
            {
              nx_mount("/dev/mmcsd0", "/mnt/sd", "vfat", 0, NULL);
            }
          else
            {
              g_drive_sd = true;
            }
        }

      if (!g_drive_sd && !g_drive_garmin)
        {
          return ret < 0 ? ret : -ENOENT; /* nothing to give the PC */
        }

      g_drive_on = true;
      syslog(LOG_INFO, "usbdrive: on (GARMIN %s, microSD %s)\n",
             g_drive_garmin ? "rw" : "ro", g_drive_sd ? "yes" : "no");
    }
  else
    {
      if (g_drive_sd)
        {
          usbmsc_unbindlun(g_mschandle, 0);
          ret = nx_mount("/dev/mmcsd0", "/mnt/sd", "vfat", 0, NULL);
          syslog(LOG_INFO, "usbdrive: microSD back (mount %d)\n", ret);
          g_drive_sd = false;
        }

#ifdef CONFIG_MT3351_EMMC_WRITE
      if (g_drive_garmin)
        {
          usbmsc_unbindlun(g_mschandle, 1);
          usbmsc_bindlun(g_mschandle, "/dev/garmin", 1, 0, 0, true);
          ret = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", 0, NULL);
          syslog(LOG_INFO, "usbdrive: GARMIN back (mount %d)\n", ret);
          g_drive_garmin = false;
        }
#endif

      g_drive_on = false;
    }

  return OK;
}

static ssize_t drive_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  if (filep->f_pos > 0 || len < 4)
    {
      return 0;
    }

  buf[0] = g_drive_on ? '1' : '0';
  buf[1] = ' ';
  buf[2] = g_drive_sd ? '1' : '0';
  buf[3] = '\n';
  filep->f_pos = 4;
  return 4;
}

static ssize_t drive_write(FAR struct file *filep, FAR const char *buf,
                           size_t len)
{
  int ret;

  if (len < 1 || (buf[0] != '0' && buf[0] != '1'))
    {
      return len;                          /* ignore echo's extra writes */
    }

  ret = drive_set(buf[0] == '1');
  return ret < 0 ? ret : (ssize_t)len;
}

static const struct file_operations g_drive_fops =
{
  .read  = drive_read,
  .write = drive_write,
};

int nuvi52_usbdrive_initialize(void)
{
  return register_driver("/dev/usbdrive", &g_drive_fops, 0666, NULL);
}

#endif /* CONFIG_USBDEV_COMPOSITE && CONFIG_USBMSC_COMPOSITE */
