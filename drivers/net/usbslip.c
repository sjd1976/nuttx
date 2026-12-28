/****************************************************************************
 * drivers/net/usbslip.c
 *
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

/* /dev/usbnet: a SLIP byte stream in small USB packets, for an ESP32-S3 USB
 * host that shares its Wi-Fi (tools/esp32/nuvi-bridge).  The USB side is
 * sta206x_usbcon.c or omap16xx_usbcon.c (beside the console, on the same
 * endpoints) or nuvi52_usbnet.c (an interface of its own).
 *
 *   to the host:   'n' len 0 0        + len (0..60) bytes
 *   from the host: 0xf5 len flags 0x5a + len (0..60) bytes
 *                  flags bit 0: the host has internet
 *
 * len 0 is a keep-alive.  The unit announces itself every 250 ms; the host
 * must stay silent until it has seen that, because older images would take
 * the packets as typed text and older monitors as commands.  The link counts
 * as up while host packets with bit 0 set keep coming; ioctl(TIOCMGET)
 * reports that as TIOCM_CD.  While it is down, writes are discarded.
 *
 * usbslip_rx/tx/poll run in interrupt context.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <fcntl.h>
#include <nuttx/poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>

#include <nuttx/net/usbslip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define RING_SZ        8192                      /* power of two */
#define TX_ROOM        1200                      /* one escaped packet */
#define ANNOUNCE_TICKS MSEC2TICK(250)
#define LINK_TICKS     MSEC2TICK(3500)
#define NPOLL          2

/****************************************************************************
 * Private Data
 ****************************************************************************/

struct ring_s
{
  uint8_t  b[RING_SZ];
  uint32_t w;
  uint32_t r;
};

static struct ring_s g_rx;
static struct ring_s g_tx;
static clock_t g_announced;
static clock_t g_seen;
static bool g_online;
static bool g_txfull;
static sem_t g_rxsem = SEM_INITIALIZER(0);
static FAR struct pollfd_s *g_fds[NPOLL];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static bool link_up(void)
{
  return g_online && clock_systime_ticks() - g_seen < LINK_TICKS;
}

static ssize_t usbnet_read(FAR struct file *filep, FAR char *buf, size_t len)
{
  for (; ; )
    {
      irqstate_t flags = enter_critical_section();
      size_t n = 0;
      int ret;

      while (n < len && g_rx.r != g_rx.w)
        {
          buf[n++] = (char)g_rx.b[g_rx.r++ % RING_SZ];
        }

      leave_critical_section(flags);
      if (n > 0 || len == 0)
        {
          return (ssize_t)n;
        }

      if (filep->f_oflags & O_NONBLOCK)
        {
          return -EAGAIN;
        }

      ret = nxsem_wait(&g_rxsem);
      if (ret < 0)
        {
          return ret;
        }
    }
}

static ssize_t usbnet_write(FAR struct file *filep, FAR const char *buf,
                            size_t len)
{
  irqstate_t flags = enter_critical_section();
  size_t n = 0;

  if (!link_up())
    {
      leave_critical_section(flags);
      return (ssize_t)len;
    }

  while (n < len && g_tx.w - g_tx.r < RING_SZ)
    {
      g_tx.b[g_tx.w++ % RING_SZ] = (uint8_t)buf[n++];
    }

  if (n < len)
    {
      g_txfull = true;
    }

  leave_critical_section(flags);
  return n > 0 || len == 0 ? (ssize_t)n : -EAGAIN;
}

static int usbnet_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                       bool setup)
{
  irqstate_t flags = enter_critical_section();
  pollevent_t ev = 0;
  int i;

  if (!setup)
    {
      if (fds->priv != NULL)
        {
          *(FAR struct pollfd_s **)fds->priv = NULL;
          fds->priv = NULL;
        }

      leave_critical_section(flags);
      return OK;
    }

  for (i = 0; i < NPOLL && g_fds[i] != NULL; i++);
  if (i == NPOLL)
    {
      leave_critical_section(flags);
      return -EBUSY;
    }

  g_fds[i]  = fds;
  fds->priv = &g_fds[i];
  if (g_rx.w != g_rx.r)
    {
      ev |= POLLIN;
    }

  if (g_tx.w - g_tx.r <= RING_SZ - TX_ROOM)
    {
      ev |= POLLOUT;
    }

  leave_critical_section(flags);
  poll_notify(&fds, 1, ev);
  return OK;
}

static int usbnet_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  switch (cmd)
    {
      case TIOCMGET:
        if (arg == 0)
          {
            return -EINVAL;
          }

        *(FAR int *)(uintptr_t)arg = link_up() ? TIOCM_CD : 0;
        return OK;

      case TCGETS:
        if (arg == 0)
          {
            return -EINVAL;
          }

        memset((FAR void *)(uintptr_t)arg, 0, sizeof(struct termios));
        return OK;

      case TCSETS:
      case TCSETSW:
      case TCSETSF:
      case TCFLSH:
        return OK;

      default:
        return -ENOTTY;
    }
}

static const struct file_operations g_usbnet_fops =
{
  .read  = usbnet_read,
  .write = usbnet_write,
  .ioctl = usbnet_ioctl,
  .poll  = usbnet_poll,
};

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Take a packet from the host.  False: not ours, it is console input. */

bool usbslip_rx(FAR const uint8_t *p, int n)
{
  int len = n - 4;
  int i;

  if (len < 0 || p[0] != USBNET_HOST_MAGIC || p[1] != len || p[3] != 0x5a)
    {
      return false;
    }

  g_seen   = clock_systime_ticks();
  g_online = (p[2] & 1) != 0;

  /* No room: drop the packet; the IP/TCP checksums catch the gap. */

  if (len > 0 && RING_SZ - (g_rx.w - g_rx.r) >= (uint32_t)len)
    {
      for (i = 0; i < len; i++)
        {
          g_rx.b[g_rx.w++ % RING_SZ] = p[4 + i];
        }
    }

  return true;
}

/* Build the next packet for the host; returns its size or 0. */

int usbslip_tx(FAR uint8_t *p)
{
  clock_t now = clock_systime_ticks();
  uint32_t n  = 0;
  uint32_t i;

  if (!link_up())
    {
      g_tx.r = g_tx.w;
    }
  else
    {
      n = g_tx.w - g_tx.r;
    }

  if (n == 0 && now - g_announced < ANNOUNCE_TICKS)
    {
      return 0;
    }

  n    = n > 60 ? 60 : n;
  p[0] = 'n';
  p[1] = (uint8_t)n;
  p[2] = 0;
  p[3] = 0;
  for (i = 0; i < n; i++)
    {
      p[4 + i] = g_tx.b[g_tx.r++ % RING_SZ];
    }

  g_announced = now;
  return (int)n + 4;
}

/* Wake the readers and writers.  Repeated every tick while input is
 * waiting, since the SLIP driver takes at most one packet per event.
 */

void usbslip_poll(void)
{
  pollevent_t ev = 0;

  if (g_rx.w != g_rx.r)
    {
      int val;

      ev |= POLLIN;
      if (nxsem_get_value(&g_rxsem, &val) == OK && val < 1)
        {
          nxsem_post(&g_rxsem);
        }
    }

  if (g_txfull && g_tx.w - g_tx.r <= RING_SZ - TX_ROOM)
    {
      g_txfull = false;
      ev |= POLLOUT;
    }

  if (ev != 0)
    {
      poll_notify(g_fds, NPOLL, ev);
    }
}

int usbslip_initialize(void)
{
  return register_driver("/dev/usbnet", &g_usbnet_fops, 0666, NULL);
}
