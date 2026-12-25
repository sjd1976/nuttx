/****************************************************************************
 * boards/arm/mt3351/nuvi52/src/nuvi52_usbnet.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Third interface of the USB composite device: vendor class, EP1 IN and
 * EP2 OUT (bulk, 64 bytes; the directions the console and the drive leave
 * free).  Carries the packets of drivers/net/usbslip.c to an ESP32 host
 * (tools/esp32/nuvi-bridge).
 *
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/net/usbslip.h>
#include <nuttx/usb/composite.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/wdog.h>

#include "nuvi52_usbnet.h"

#define PKT        64
#define NRDREQS    4
#define EPIN       1
#define EPOUT      2
#define PUMP_TICKS MSEC2TICK(2)
#define DESCLEN    (USB_SIZEOF_IFDESC + 2 * USB_SIZEOF_EPDESC)

static FAR struct usbdev_ep_s *g_epin;
static FAR struct usbdev_ep_s *g_epout;
static FAR struct usbdev_req_s *g_wrreq;
static FAR struct usbdev_req_s *g_rdreq[NRDREQS];
static bool g_configured;
static bool g_wrbusy;
static struct wdog_s g_wdog;

static void make_epdesc(FAR struct usb_epdesc_s *ep, uint8_t addr)
{
  memset(ep, 0, USB_SIZEOF_EPDESC);
  ep->len          = USB_SIZEOF_EPDESC;
  ep->type         = USB_DESC_TYPE_ENDPOINT;
  ep->addr         = addr;
  ep->attr         = USB_EP_ATTR_XFER_BULK;
  ep->mxpacketsize[0] = PKT;
}

/* Send the next packet, if there is one and the last one has gone out. */

static void pump(void)
{
  irqstate_t flags = enter_critical_section();

  if (g_configured && !g_wrbusy)
    {
      int n = usbslip_tx(g_wrreq->buf);

      if (n > 0)
        {
          g_wrreq->len   = n;
          g_wrreq->flags = 0;
          g_wrbusy = EP_SUBMIT(g_epin, g_wrreq) == OK;
        }
    }

  leave_critical_section(flags);
}

static void timer(wdparm_t arg)
{
  if (g_configured)
    {
      usbslip_poll();
      pump();
      wd_start(&g_wdog, PUMP_TICKS, timer, 0);
    }
}

static void wrcomplete(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  g_wrbusy = false;
  if (req->result == OK)
    {
      pump();
    }
}

static void rdcomplete(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  if (req->result == OK && req->xfrd > 0)
    {
      irqstate_t flags = enter_critical_section();

      usbslip_rx(req->buf, req->xfrd);
      usbslip_poll();
      leave_critical_section(flags);
    }

  if (req->result != -ESHUTDOWN && g_configured)
    {
      req->len = PKT;
      EP_SUBMIT(ep, req);
    }
}

static void resetconfig(void)
{
  if (g_configured)
    {
      g_configured = false;
      wd_cancel(&g_wdog);
      EP_DISABLE(g_epin);
      EP_DISABLE(g_epout);
      g_wrbusy = false;
    }
}

static int setconfig(uint8_t config)
{
  struct usb_epdesc_s desc;
  int ret;
  int i;

  resetconfig();
  if (config == 0)
    {
      return OK;
    }

  make_epdesc(&desc, USB_DIR_IN | EPIN);
  ret = EP_CONFIGURE(g_epin, &desc, false);
  if (ret < 0)
    {
      return ret;
    }

  make_epdesc(&desc, USB_DIR_OUT | EPOUT);
  ret = EP_CONFIGURE(g_epout, &desc, true);
  if (ret < 0)
    {
      EP_DISABLE(g_epin);
      return ret;
    }

  g_wrbusy = false;
  g_configured = true;
  for (i = 0; i < NRDREQS; i++)
    {
      g_rdreq[i]->len = PKT;
      EP_SUBMIT(g_epout, g_rdreq[i]);
    }

  wd_start(&g_wdog, PUMP_TICKS, timer, 0);
  return OK;
}

static void class_unbind(FAR struct usbdevclass_driver_s *driver,
                         FAR struct usbdev_s *dev)
{
  int i;

  resetconfig();
  if (g_wrreq != NULL)
    {
      usbdev_freereq(g_epin, g_wrreq);
      g_wrreq = NULL;
    }

  for (i = 0; i < NRDREQS; i++)
    {
      if (g_rdreq[i] != NULL)
        {
          usbdev_freereq(g_epout, g_rdreq[i]);
          g_rdreq[i] = NULL;
        }
    }

  if (g_epin != NULL)
    {
      DEV_FREEEP(dev, g_epin);
      g_epin = NULL;
    }

  if (g_epout != NULL)
    {
      DEV_FREEEP(dev, g_epout);
      g_epout = NULL;
    }
}

static int class_bind(FAR struct usbdevclass_driver_s *driver,
                      FAR struct usbdev_s *dev)
{
  int i;

  g_epin  = DEV_ALLOCEP(dev, EPIN, true, USB_EP_ATTR_XFER_BULK);
  g_epout = DEV_ALLOCEP(dev, EPOUT, false, USB_EP_ATTR_XFER_BULK);
  if (g_epin == NULL || g_epout == NULL)
    {
      class_unbind(driver, dev);
      return -ENODEV;
    }

  g_wrreq = usbdev_allocreq(g_epin, PKT);
  if (g_wrreq == NULL)
    {
      class_unbind(driver, dev);
      return -ENOMEM;
    }

  g_wrreq->callback = wrcomplete;
  for (i = 0; i < NRDREQS; i++)
    {
      g_rdreq[i] = usbdev_allocreq(g_epout, PKT);
      if (g_rdreq[i] == NULL)
        {
          class_unbind(driver, dev);
          return -ENOMEM;
        }

      g_rdreq[i]->callback = rdcomplete;
    }

  return OK;
}

static int class_setup(FAR struct usbdevclass_driver_s *driver,
                       FAR struct usbdev_s *dev,
                       FAR const struct usb_ctrlreq_s *ctrl,
                       FAR uint8_t *dataout, size_t outlen)
{
  if ((ctrl->type & USB_REQ_TYPE_MASK) == USB_REQ_TYPE_STANDARD &&
      ctrl->req == USB_REQ_SETCONFIGURATION && ctrl->type == 0)
    {
      return setconfig(ctrl->value[0]);
    }

  return -EOPNOTSUPP;
}

static void class_disconnect(FAR struct usbdevclass_driver_s *driver,
                             FAR struct usbdev_s *dev)
{
  irqstate_t flags = enter_critical_section();

  resetconfig();
  leave_critical_section(flags);
}

static const struct usbdevclass_driverops_s g_ops =
{
  .bind       = class_bind,
  .unbind     = class_unbind,
  .setup      = class_setup,
  .disconnect = class_disconnect,
};

static struct usbdevclass_driver_s g_driver =
{
  .speed = USB_SPEED_FULL,
  .ops   = &g_ops,
};

static int classobject(int minor, FAR struct usbdev_devinfo_s *devinfo,
                       FAR struct usbdevclass_driver_s **classdev)
{
  *classdev = &g_driver;
  return OK;
}

static void uninitialize(FAR struct usbdevclass_driver_s *classdev)
{
}

static int16_t mkconfdesc(FAR uint8_t *buf,
                          FAR struct usbdev_devinfo_s *devinfo,
                          uint8_t speed, uint8_t type)
{
  FAR struct usb_ifdesc_s *ifd = (FAR struct usb_ifdesc_s *)buf;

  memset(ifd, 0, USB_SIZEOF_IFDESC);
  ifd->len     = USB_SIZEOF_IFDESC;
  ifd->type    = USB_DESC_TYPE_INTERFACE;
  ifd->ifno    = devinfo->ifnobase;
  ifd->neps    = 2;
  ifd->classid = USB_CLASS_VENDOR_SPEC;
  buf += USB_SIZEOF_IFDESC;
  make_epdesc((FAR struct usb_epdesc_s *)buf, USB_DIR_IN | EPIN);
  buf += USB_SIZEOF_EPDESC;
  make_epdesc((FAR struct usb_epdesc_s *)buf, USB_DIR_OUT | EPOUT);
  return DESCLEN;
}

static int mkstrdesc(uint8_t id, FAR struct usb_strdesc_s *strdesc)
{
  return -EINVAL;
}

void nuvi52_usbnet_devdesc(FAR struct composite_devdesc_s *dev)
{
  memset(dev, 0, sizeof(*dev));
  dev->mkconfdesc          = mkconfdesc;
  dev->mkstrdesc           = mkstrdesc;
  dev->classobject         = classobject;
  dev->uninitialize        = uninitialize;
  dev->nconfigs            = 1;
  dev->configid            = 1;
  dev->cfgdescsize         = DESCLEN;
  dev->devinfo.ninterfaces = 1;
  dev->devinfo.nendpoints  = 2;
  dev->devinfo.epno[0]     = EPIN;
  dev->devinfo.epno[1]     = EPOUT;
}
