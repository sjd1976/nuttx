/****************************************************************************
 * arch/arm/src/common/nuvi_fwupdate.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_COMMON_NUVI_FWUPDATE_H
#define __ARCH_ARM_SRC_COMMON_NUVI_FWUPDATE_H

#include <nuttx/config.h>
#include <stdint.h>

struct nuvi_fwu_ops_s
{
  FAR uint8_t *buf;                  /* RAM outside the heap */
  uint32_t bufsize;
  uint32_t hwid;
  uint32_t region_first;             /* sectors: [first, end) */
  uint32_t region_end;
  uint32_t test_first;               /* FWU_TEST: unused part of the region */

  /* One 512-byte sector; called between begin() and end(). */

  CODE int (*read)(uint32_t sector, FAR uint32_t *buf);
  CODE int (*write)(uint32_t sector, FAR const uint32_t *buf);

  /* begin: lock the card and open the write window; end: undo both. */

  CODE int (*begin)(void);
  CODE void (*end)(void);

  /* NULL = the loader will boot this image, else the reason why not. */

  CODE FAR const char *(*image_check)(FAR const uint8_t *p, uint32_t len);

  /* Sector 0 that the loader refuses to boot. */

  CODE void (*sector0_invalid)(FAR uint32_t *dst);
};

int nuvi_fwupdate_register(FAR const struct nuvi_fwu_ops_s *ops);

#endif /* __ARCH_ARM_SRC_COMMON_NUVI_FWUPDATE_H */
