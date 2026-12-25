############################################################################
# boards/arm/mt3351/nuvi52/src/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
############################################################################

include $(TOPDIR)/Make.defs

CSRCS = nuvi52_appinit.c

ifeq ($(CONFIG_USBDEV_COMPOSITE),y)
CSRCS += nuvi52_composite.c
endif

ifeq ($(CONFIG_NUVI52_USBNET),y)
CSRCS += nuvi52_usbnet.c
endif

include $(TOPDIR)/boards/Board.mk
