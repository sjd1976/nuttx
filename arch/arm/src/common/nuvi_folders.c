/****************************************************************************
 * arch/arm/src/common/nuvi_folders.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * The same two folder names on every unit, so that the apps need not know
 * what a unit keeps its files on:
 *
 *   /mnt/cfg    settings and small state files
 *   /mnt/media  everything else: music, pictures, apps, logs
 *
 * They are soft links in the pseudo file system to the real mount points
 * (/mnt/garmin, /mnt/sd), which keep their names for programs on the drive,
 * the shell and the PC tools.  The nuvi 200 mounts its settings store at
 * /mnt/cfg itself.
 *
 * A link is only a name: the path is looked up again at every open.  So it
 * may be made before the volume is mounted, it does not keep the volume busy
 * (USB drive mode can unmount it), and without the volume everything below
 * it fails with ENOENT, as below a mount point with nothing mounted.
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <syslog.h>
#include <unistd.h>

#include "nuvi_folders.h"

static void folder(FAR const char *target, FAR const char *name)
{
  if (target != NULL && symlink(target, name) < 0)
    {
      syslog(LOG_ERR, "%s -> %s failed: %d\n", name, target, errno);
    }
}

void nuvi_folders(FAR const char *settings, FAR const char *media)
{
  folder(settings, "/mnt/cfg");
  folder(media, "/mnt/media");
}
