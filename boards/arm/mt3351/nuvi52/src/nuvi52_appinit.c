/* boards/arm/mt3351/nuvi52/src/nuvi52_appinit.c */
/****************************************************************************
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <syslog.h>
#include <sys/mount.h>
#include <nuttx/fs/fs.h>

#ifdef CONFIG_VIDEO_FB
#  include <nuttx/video/fb.h>
#endif

#ifdef CONFIG_NUVI52_USBNET
#  include <nuttx/net/slip.h>
#  include <nuttx/net/usbslip.h>
#endif

#include "chip.h"
#include "nuvi_folders.h"

#ifdef CONFIG_NET
void arm_netinitialize(void)
{
  /* sl0 is registered in board_late_initialize() after /dev/usbnet. */
}
#endif

#ifdef CONFIG_BOARD_LATE_INITIALIZE
void board_late_initialize(void)
{
  int ret;

#ifdef CONFIG_NUVI_SYMTAB
  void nuvi_keep_exports(void);

  nuvi_keep_exports();
#endif

  mt3351_fbdbg(5, 0x8410);                       /* grey: board late init */

#ifdef CONFIG_VIDEO_FB
  ret = fb_register(0, 0);
  if (ret < 0)
    {
      syslog(LOG_ERR, "fb_register failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_MT3351_TOUCH
  ret = mt3351_touch_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "touch init failed: %d\n", ret);
    }
#endif

  ret = mt3351_power_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "power init failed: %d\n", ret);
    }

  ret = mt3351_pcm_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "pcm init failed: %d\n", ret);
    }

#ifdef CONFIG_MT3351_GPS
  ret = mt3351_gps_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "gps init failed: %d\n", ret);
    }
#endif

  ret = mt3351_backlight_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "backlight init failed: %d\n", ret);
    }

#ifdef CONFIG_FS_PROCFS
  ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);   /* ps, free, cpuload */
  if (ret < 0)
    {
      syslog(LOG_ERR, "mount /proc failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_MT3351_EMMC
  ret = mt3351_emmc_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "emmc init failed: %d\n", ret);
    }
#  ifdef CONFIG_FS_FAT
  else
    {
      /* The USB "GARMIN" volume.  Read-only unless MT3351_EMMC_WRITE: then
       * the block driver writes inside this volume only (see
       * mt3351_emmc.c), e.g. for settings when there is no microSD card.
       */

#ifdef CONFIG_MT3351_EMMC_WRITE
      ret = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", 0, NULL);
#else
      ret = nx_mount("/dev/garmin", "/mnt/garmin", "vfat", MS_RDONLY, NULL);
#endif
      if (ret < 0)
        {
          syslog(LOG_ERR, "mount /mnt/garmin failed: %d\n", ret);
        }
    }
#  endif
#endif

  mt3351_fbdbg(28, 0x8410);                      /* grey: before SD */
#ifdef CONFIG_MT3351_SDCARD
  ret = mt3351_sdcard_initialize();
#  ifdef CONFIG_FS_FAT
  if (ret >= 0)
    {
      ret = nx_mount("/dev/mmcsd0", "/mnt/sd", "vfat", 0, NULL);
      if (ret < 0)
        {
          syslog(LOG_ERR, "mount /mnt/sd failed: %d\n", ret);
        }
    }
#  endif
#endif

  nuvi_folders("/mnt/garmin", "/mnt/garmin");

#ifdef CONFIG_NUVI52_USBNET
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

#if defined(CONFIG_USBDEV_COMPOSITE) && defined(CONFIG_USBMSC_COMPOSITE)
  {
    int nuvi52_usbdrive_initialize(void);

    nuvi52_usbdrive_initialize();
  }
#endif

#ifdef CONFIG_MT3351_CRASHLOG
  ret = mt3351_crash_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "crash log init failed: %d\n", ret);
    }
#endif

  mt3351_fbdbg(29, 0xffff);                      /* white: late init done */
  UNUSED(ret);
}
#endif

#ifdef CONFIG_BOARDCTL
int board_app_initialize(uintptr_t arg)
{
  int ret;

  mt3351_fbdbg(6, 0xffff);                       /* white: board app init (nsh) */

  UNUSED(ret);
  return 0;
}
#endif

#ifdef CONFIG_BOARDCTL_RESET
/* boardctl(BOARDIOC_RESET) / NSH "reboot": watchdog reset back to the
 * usbdebug monitor.  "reboot bootloader" (status 3) leaves a STAY marker that
 * survives the reset, so a v10 monitor stays put instead of auto-booting
 * the OS again (development: tools/nuvi52/nuvi.py reboot).
 */

int board_reset(int status)
{
  if (status == 3)                               /* NSH "reboot bootloader" */
    {
      *(volatile uint32_t *)0x11ef0000 = 0x53544159;   /* "STAY", non-cached */
      *(volatile uint32_t *)0x11ef0004 = ~0x53544159u;
    }

  up_systemreset();
  return 0;
}
#endif
