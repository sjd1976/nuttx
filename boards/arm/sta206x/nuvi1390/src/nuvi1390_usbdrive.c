/****************************************************************************
 * boards/arm/sta206x/nuvi1390/src/nuvi1390_usbdrive.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * "USB drive" mode for the home build (same /dev/usbdrive interface as the
 * nuvi 52, used by the launcher's USB drive screen):
 *
 *   write "1": sync, unmount /mnt/garmin (fails with -EBUSY while a file
 *              is open), then export /dev/garmin read-write as USB mass
 *              storage (1209:0003).  sta206x_usbdev takes the MUSB over
 *              from the usbcon console (STA206X_USBDEV_ONDEMAND).
 *   write "0": stop mass storage (the controller goes back to usbcon, the
 *              host sees the nuvimon device 1209:0002 again) and mount
 *              /mnt/garmin read-write again.
 *   read      : "ON SD\n" (SD always 0: no microSD support yet).
 *
 * NuttX and the PC never have the volume at the same time.  The PC only
 * gets /dev/garmin (the GARMIN partition; sta206x_mnand.c range-checks
 * every write to it); region 0x0e stays reachable only via /dev/fwupdate.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <syslog.h>
#include <unistd.h>
#include <sys/mount.h>

#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>
#include <nuttx/usb/usbmsc.h>
#include <nuttx/wqueue.h>

#if defined(CONFIG_USBMSC) && !defined(CONFIG_USBMSC_COMPOSITE) && \
    defined(CONFIG_STA206X_USBDEV_ONDEMAND)

static FAR void *g_msc;
static mutex_t g_drive_lock = NXMUTEX_INITIALIZER;

static int garmin_mount(void)
{
  int ret = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", 0, NULL);

  syslog(LOG_INFO, "usbdrive: GARMIN back in NuttX (mount %d)\n", ret);
  return ret;
}

static int drive_on(void)
{
  int ret;

  if (g_msc != NULL)
    {
      return OK;
    }

  sync();
  ret = nx_umount2("/mnt/garmin", 0);
  if (ret < 0 && ret != -EINVAL && ret != -ENOENT)
    {
      syslog(LOG_WARNING, "usbdrive: GARMIN busy, not exported (%d)\n",
             ret);
      return ret;                                /* a file is still open */
    }

  ret = usbmsc_configure(1, &g_msc);
  if (ret < 0)
    {
      g_msc = NULL;
      goto fail;
    }

  ret = usbmsc_bindlun(g_msc, "/dev/garmin", 0, 0, 0, false);
  if (ret >= 0)
    {
      ret = usbmsc_exportluns(g_msc);            /* takes the MUSB over */
    }

  if (ret < 0)
    {
      usbmsc_uninitialize(g_msc);
      g_msc = NULL;
      goto fail;
    }

  syslog(LOG_INFO, "usbdrive: GARMIN exported read-write\n");
  return OK;

fail:
  syslog(LOG_ERR, "usbdrive: export failed (%d)\n", ret);
  garmin_mount();
  return ret;
}

static int drive_off(void)
{
  if (g_msc == NULL)
    {
      return OK;
    }

  usbmsc_uninitialize(g_msc);                    /* MUSB back to usbcon */
  g_msc = NULL;
  return garmin_mount() < 0 ? -EIO : OK;
}

/* Host ejected the drive: give it back to NuttX a moment later (the MSC
 * worker that reports the eject must finish its CSW before the class
 * driver is torn down; usbmsc_uninitialize() also waits for that worker,
 * so this runs on the low-priority work queue, never on the worker).
 */

static struct work_s g_eject_work;

static void eject_worker(FAR void *arg)
{
  if (nxmutex_lock(&g_drive_lock) >= 0)
    {
      if (g_msc != NULL)
        {
          syslog(LOG_INFO, "usbdrive: host ejected the drive\n");
          drive_off();
        }

      nxmutex_unlock(&g_drive_lock);
    }
}

void board_usbmsc_eject(void)
{
  if (g_msc != NULL && work_available(&g_eject_work))
    {
      work_queue(LPWORK, &g_eject_work, eject_worker, NULL, MSEC2TICK(300));
    }
}

static ssize_t drive_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  if (filep->f_pos > 0 || len < 4)
    {
      return 0;
    }

  buf[0] = g_msc != NULL ? '1' : '0';
  buf[1] = ' ';
  buf[2] = '0';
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

  ret = nxmutex_lock(&g_drive_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = buf[0] == '1' ? drive_on() : drive_off();
  nxmutex_unlock(&g_drive_lock);
  return ret < 0 ? ret : (ssize_t)len;
}

static const struct file_operations g_drive_fops =
{
  .read  = drive_read,
  .write = drive_write,
};

int nuvi1390_usbdrive_initialize(void)
{
  return register_driver("/dev/usbdrive", &g_drive_fops, 0666, NULL);
}

/* Referenced by boardctl(BOARDIOC_USBDEV_CONTROL) builds; unused here. */

int board_usbmsc_initialize(int port)
{
  return OK;
}

#endif
