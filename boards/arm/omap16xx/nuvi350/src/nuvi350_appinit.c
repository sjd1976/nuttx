/****************************************************************************
 * boards/arm/omap16xx/nuvi350/src/nuvi350_appinit.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Board bring-up of the nuvi 350 and the nuvi 200.
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/fs/fs.h>

#include "arm_internal.h"
#include "chip.h"
#include "nuvi_folders.h"

#include <syslog.h>
#ifdef CONFIG_OMAP16XX_USBNET
#  include <nuttx/net/slip.h>
#  include <nuttx/net/usbslip.h>
#endif
#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif

#ifdef CONFIG_NET
/* No network hardware: the SLIP interface is added in the bring-up below. */

void arm_netinitialize(void)
{
}
#endif

void board_late_initialize(void)
{
  FAR const char *settings = "/mnt/sd";
  int ret;

  UNUSED(ret);
#ifdef CONFIG_NUVI_SYMTAB
  void nuvi_keep_exports(void);

  nuvi_keep_exports();
#endif
#ifdef CONFIG_FS_PROCFS
  nx_mount(NULL, "/proc", "procfs", 0, NULL);
#endif

#ifdef CONFIG_VIDEO_FB
  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "fb_register failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_TOUCH
  ret = omap16xx_touch_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "touch init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_BACKLIGHT
  ret = omap16xx_backlight_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "backlight init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_POWER
  ret = omap16xx_power_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "power init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_PCM
  ret = omap16xx_pcm_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "pcm init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_GPS
  ret = omap16xx_gps_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "gps init failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_USBNET
  ret = usbslip_initialize();
  if (ret == OK)
    {
      ret = slip_initialize(0, "/dev/usbnet");
    }

  if (ret < 0)
    {
      syslog(LOG_ERR, "usbnet failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_OMAP16XX_NAND
  if (omap16xx_nand_initialize() == OK)
    {
      ret = nx_mount("/dev/mtdcfg", "/mnt/cfg", "littlefs", 0, "autoformat");
      if (ret < 0)
        {
          syslog(LOG_ERR, "mount /mnt/cfg failed: %d\n", ret);
        }
      else
        {
          settings = NULL;                       /* /mnt/cfg is the real one */
          syslog(LOG_INFO, "nand: /mnt/cfg mounted (littlefs)\n");
#ifdef CONFIG_OMAP16XX_RTC
          omap16xx_rtc_restore();
#endif
        }
    }
#endif

#ifdef CONFIG_OMAP16XX_SDCARD
  if (omap16xx_sdcard_initialize() == OK)
    {
      ret = nx_mount("/dev/mmcsd0", "/mnt/sd", "vfat", 0, NULL);
      if (ret < 0)
        {
          syslog(LOG_ERR, "mount /mnt/sd failed: %d\n", ret);
        }
#ifdef CONFIG_OMAP16XX_RTC
      else
        {
          omap16xx_rtc_restore();
        }
#endif
    }
#endif

  /* Settings in the flash of an installed unit, else on the card, like the rest */

  nuvi_folders(settings, "/mnt/sd");

#ifdef CONFIG_OMAP16XX_CRASHLOG
  /* After the card: log a crash of the previous run to crash.txt */

  ret = omap16xx_crash_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "crash log failed: %d\n", ret);
    }
#endif
}

#ifdef CONFIG_BOARDCTL_RESET
int board_reset(int status)
{
  if (status == 9)
    {
      omap16xx_reboot_boot();
    }

  up_systemreset();
  return 0;
}
#endif
