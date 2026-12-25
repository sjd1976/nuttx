############################################################################
# boards/arm/sta206x/nuvi1390/src/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
############################################################################

include $(TOPDIR)/Make.defs

CSRCS = nuvi1390_appinit.c
ifeq ($(CONFIG_BOARDCTL_POWEROFF),y)
CSRCS += nuvi1390_poweroff.c
endif

ifeq ($(CONFIG_USBDEV_COMPOSITE),y)
CSRCS += nuvi1390_composite.c
endif

ifeq ($(CONFIG_STA206X_USBDEV_ONDEMAND),y)
CSRCS += nuvi1390_usbdrive.c
endif

ifeq ($(CONFIG_NUVI1390_SYMTAB),y)
CSRCS += nuvi1390_exports.c
endif

include $(TOPDIR)/boards/Board.mk
