/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_nandecc.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Error correction for 2048+64 byte raw NAND pages, shared by the NuttX
 * driver (omap16xx_nand.c) and the bare-metal start menu (nand_ro.h).
 * Plain C, no library calls, little endian.
 *
 * Each 256 bytes of data get a 22-bit code: one flipped bit is corrected,
 * two are detected.  (drivers/mtd/hamming.c works per 256 bytes too, but
 * needs the NuttX headers, and hamming_verify256x() returns an unset value
 * for clean data and stops at the first flipped ECC bit.)
 *
 * Spare area of a page written with ECC:
 *    0..2   ff   bad block mark; Garmin's preboot loader puts the page's row
 *                number here, so these bytes are never ours
 *    3..7   ff
 *    8..13       marker "NVECC1"; valid with up to 4 of its 48 bits flipped
 *   14..39  ff
 *   40..63       8 codes of 3 bytes, little endian, inverted (ff ff ff for
 *                256 bytes of ff)
 *
 * Code before inversion: bits 0..10 = XOR of the bit numbers (byte * 8 +
 * bit) of all set bits; bits 11..21 = the same for the inverted bit numbers.
 *
 * Pages without the marker were written by older versions or by the preboot
 * loader.  They are handed out as they are.
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_OMAP16XX_OMAP16XX_NANDECC_H
#define __ARCH_ARM_SRC_OMAP16XX_OMAP16XX_NANDECC_H

#include <stdint.h>

#define NANDECC_PAGE     2048u
#define NANDECC_SPARE    64u
#define NANDECC_CHUNK    256u
#define NANDECC_MARK_AT  8u
#define NANDECC_MARK_LEN 6u
#define NANDECC_MARK_TOL 4u
#define NANDECC_CODE_AT  40u

/* Results of nandecc_correct() */

#define NANDECC_NONE     0   /* No marker: data as read */
#define NANDECC_ERASED   1   /* Erased page with one flipped bit: now all ff */
#define NANDECC_OK       2   /* Data good, perhaps after a correction */
#define NANDECC_BAD      3   /* More flipped bits than can be corrected */

typedef uint32_t __attribute__((may_alias)) nandecc_word_t;

static inline uint32_t nandecc_ones(uint32_t v)
{
  uint32_t n = 0;

  while (v != 0)
    {
      v &= v - 1u;
      n++;
    }

  return n;
}

/* Code of 256 bytes, not inverted.  p must be 4-byte aligned. */

static inline uint32_t nandecc_code(const uint8_t *p)
{
  const nandecc_word_t *w = (const nandecc_word_t *)(const void *)p;
  uint32_t all = 0;
  uint32_t odd = 0;
  uint32_t parity = 0;
  uint32_t i;

  for (i = 0; i < NANDECC_CHUNK / 4u; i++)
    {
      uint32_t v = w[i];

      all ^= v;
      v ^= v >> 16;
      v ^= v >> 8;
      v ^= v >> 4;
      if ((0x6996u >> (v & 15u)) & 1u)
        {
          odd ^= i << 5;
          parity ^= 0x7ffu;
        }
    }

  for (i = 0; i < 32u; i++)
    {
      if ((all >> i) & 1u)
        {
          odd ^= i;
        }
    }

  return odd | ((odd ^ parity) << 11);
}

static inline const uint8_t *nandecc_mark(void)
{
  static const uint8_t mark[NANDECC_MARK_LEN] =
  {
    'N', 'V', 'E', 'C', 'C', '1'
  };

  return mark;
}

/* Fill the 64 spare bytes for a page.  data must be 4-byte aligned. */

static inline void nandecc_make(const uint8_t *data, uint8_t *spare)
{
  uint32_t i;

  for (i = 0; i < NANDECC_SPARE; i++)
    {
      spare[i] = 0xff;
    }

  for (i = 0; i < NANDECC_MARK_LEN; i++)
    {
      spare[NANDECC_MARK_AT + i] = nandecc_mark()[i];
    }

  for (i = 0; i < NANDECC_PAGE / NANDECC_CHUNK; i++)
    {
      uint32_t c = ~nandecc_code(data + i * NANDECC_CHUNK);
      uint8_t *s = spare + NANDECC_CODE_AT + i * 3u;

      s[0] = (uint8_t)c;
      s[1] = (uint8_t)(c >> 8);
      s[2] = (uint8_t)(c >> 16);
    }
}

/* One flipped bit in an otherwise erased page?  Clears it. */

static inline int nandecc_erased(uint8_t *data, const uint8_t *spare)
{
  uint32_t at = 0;
  uint32_t n = 0;
  uint32_t i;

  for (i = 0; i < NANDECC_SPARE; i++)
    {
      if (spare[i] != 0xff)
        {
          return 0;
        }
    }

  for (i = 0; i < NANDECC_PAGE; i++)
    {
      if (data[i] != 0xff)
        {
          n += nandecc_ones(data[i] ^ 0xffu);
          at = i;
          if (n > 1u)
            {
              return 0;
            }
        }
    }

  if (n != 1u)
    {
      return 0;
    }

  data[at] = 0xff;
  return 1;
}

/* Check a page and correct it in place.  data must be 4-byte aligned.
 * *fixed = number of flipped bits found in data and codes.  With
 * NANDECC_BAD the chunks that could be corrected are, the others stay as
 * read.
 */

static inline int nandecc_correct(uint8_t *data, const uint8_t *spare,
                                  uint32_t *fixed)
{
  int ret = NANDECC_OK;
  uint32_t diff = 0;
  uint32_t i;

  *fixed = 0;
  for (i = 0; i < NANDECC_MARK_LEN; i++)
    {
      diff += nandecc_ones((uint32_t)spare[NANDECC_MARK_AT + i] ^
                           nandecc_mark()[i]);
    }

  if (diff > NANDECC_MARK_TOL)
    {
      if (nandecc_erased(data, spare))
        {
          *fixed = 1;
          return NANDECC_ERASED;
        }

      return NANDECC_NONE;
    }

  for (i = 0; i < NANDECC_PAGE / NANDECC_CHUNK; i++)
    {
      const uint8_t *s = spare + NANDECC_CODE_AT + i * 3u;
      uint8_t *d = data + i * NANDECC_CHUNK;
      uint32_t want = ~(s[0] | (uint32_t)s[1] << 8 | (uint32_t)s[2] << 16);
      uint32_t x = (want ^ nandecc_code(d)) & 0x3fffffu;
      uint32_t at = x & 0x7ffu;

      if (x == 0)
        {
          continue;
        }

      if ((at ^ (x >> 11)) == 0x7ffu)
        {
          d[at >> 3] ^= (uint8_t)(1u << (at & 7u));
          (*fixed)++;
        }
      else if ((x & (x - 1u)) == 0)
        {
          (*fixed)++;                       /* The code itself has the flip */
        }
      else
        {
          ret = NANDECC_BAD;
        }
    }

  return ret;
}

#endif /* __ARCH_ARM_SRC_OMAP16XX_OMAP16XX_NANDECC_H */
