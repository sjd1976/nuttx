/****************************************************************************
 * boards/arm/sta206x/nuvi1390/src/nuvi1390_appinit.c
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <syslog.h>
#include <unistd.h>
#include <sys/mount.h>
#include <nuttx/fs/fs.h>
#include "nuvi_folders.h"
#ifdef CONFIG_STA206X_PMIC
#  include "sta206x_pmic.h"
#endif
#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif
#ifdef CONFIG_NET_SLIP
#  include <nuttx/net/slip.h>
#endif
#ifdef CONFIG_CRYPTO_RANDOM_POOL
#  include <nuttx/random.h>
#  include "arm_internal.h"
#  include "chip.h"
#endif

#ifdef CONFIG_NET
void arm_netinitialize(void)
{
  /* sl0 is registered in board_late_initialize() after /dev/btspp. */
}
#endif

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
  int ret;

#ifdef CONFIG_VIDEO_FB
  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "fb_register failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_STA206X_PMIC
  ret = sta206x_touch_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "touch init failed: %d\n", ret);
    }

  sta206x_backlight_initialize();
  sta206x_power_initialize();
#endif

#ifdef CONFIG_STA206X_BC5
  {
    int sta206x_bc5_initialize(void);
    int sta206x_pcm_initialize(void);
    sta206x_bc5_initialize();
    sta206x_pcm_initialize();
  }
#endif

#ifdef CONFIG_NET_SLIP
  ret = slip_initialize(0, "/dev/btspp");
  if (ret < 0)
    {
      syslog(LOG_ERR, "slip_initialize failed: %d\n", ret);
    }

#ifdef CONFIG_STA206X_USBNET
  {
    int usbslip_initialize(void);

    ret = usbslip_initialize();
    if (ret == OK)
      {
        ret = slip_initialize(1, "/dev/usbnet");
      }

    if (ret < 0)
      {
        syslog(LOG_ERR, "usbnet failed: %d\n", ret);
      }
  }
#endif
#endif

#ifdef CONFIG_CRYPTO_RANDOM_POOL
  up_rngaddint(RND_SRC_TIME, getreg32(STA_FREERUN));
#endif

#ifdef CONFIG_STA206X_GPS
  {
    int sta206x_gps_initialize(void);
    sta206x_gps_initialize();
  }
#endif

#ifdef CONFIG_STA206X_MNAND
  {
    int sta206x_mnand_initialize(void);
    if (sta206x_mnand_initialize() == OK)
      {
        /* read-write only with STA206X_MNAND_WRITE, and never while the
         * volume is exported over USB mass storage: the usbdrive config
         * exports it from boot (so NuttX mounts it read-only); with
         * STA206X_USBDEV_ONDEMAND /dev/usbdrive unmounts it first.
         */

#if defined(CONFIG_STA206X_MNAND_WRITE) && \
    (!defined(CONFIG_USBMSC) || defined(CONFIG_STA206X_USBDEV_ONDEMAND))
        int r = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", 0, NULL);
#else
        int r = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", MS_RDONLY,
                         NULL);
#endif
        if (r < 0)
          {
            syslog(LOG_ERR, "mount /mnt/garmin failed: %d\n", r);
          }
      }
  }
#endif

  nuvi_folders("/mnt/garmin", "/mnt/garmin");

#if defined(CONFIG_USBMSC) && !defined(CONFIG_USBMSC_COMPOSITE) && \
    defined(CONFIG_STA206X_USBDEV_ONDEMAND)
  {
    int nuvi1390_usbdrive_initialize(void);
    nuvi1390_usbdrive_initialize();
  }
#endif

#ifdef CONFIG_STA206X_WDOG
  {
    /* After /mnt/garmin: log a crash from the previous run to crash.txt,
     * /dev/crash, then arm the hang watchdog.
     */

    int sta206x_crash_initialize(void);
    ret = sta206x_crash_initialize();
    if (ret < 0)
      {
        syslog(LOG_ERR, "crash/watchdog init: %d\n", ret);
      }
  }
#endif

#ifdef CONFIG_FS_PROCFS
  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "mount /proc failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_NUVI_SYMTAB
  {
    void nuvi_keep_exports(void);
    nuvi_keep_exports();
  }
#endif

  UNUSED(ret);
}
#endif

int board_app_initialize(uintptr_t arg)
{
  UNUSED(arg);
  return 0;
}

#ifdef CONFIG_BOARDCTL_RESET
int board_reset(int status)
{
#ifdef CONFIG_STA206X_WDOG
  /* 10 = assert/panic (CONFIG_BOARD_ASSERT_RESET_VALUE): boot the
   * installed image from flash without locks (sta206x_crash.c).
   */

  if (status == 10)
    {
      void sta206x_panic_boot(void);
      sta206x_panic_boot();
    }
#endif

#ifdef CONFIG_STA206X_FWUPDATE
  /* 9 = "reboot 9": boot the installed region 0x0e image (read back from
   * flash and checked; falls back to the warm restart into m5 on error).
   */

  if (status == 9)
    {
      int sta206x_mnand_readboot(FAR uint32_t **image);
      void sta206x_boot_image(FAR const uint32_t *img, uint32_t len);
      FAR uint32_t *img;
      int len;

      sync();
      len = sta206x_mnand_readboot(&img);
      if (len > 0)
        {
          sta206x_boot_image(img, (uint32_t)len);
        }

      syslog(LOG_ERR, "reboot 9: installed image not usable (%d)\n", len);
    }
#endif

  up_systemreset();
  return 0;
}
#endif
