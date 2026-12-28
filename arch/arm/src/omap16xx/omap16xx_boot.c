/****************************************************************************
 * arch/arm/src/omap16xx/omap16xx_boot.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARM926 MMU with a flat (VA == PA) 1 MB section map, needed for two things:
 * the D-cache, and the exception vectors.  Address 0 is not RAM on this board,
 * so the first megabyte is mapped to OMAP_VECTOR_RAM instead.  NuttX itself
 * stays a no-MMU build.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>

#include <nuttx/arch.h>

#include "arm_internal.h"
#include "chip.h"

#define SECT_DEV   0x00000c12u          /* AP=11, bit4, C=0 B=0 */
#define SECT_WB    0x00000c1eu          /* AP=11, bit4, C=1 B=1 */
#define SECT_NCB   0x00000c16u          /* AP=11, bit4, C=0 B=1 */

extern const uint32_t omap16xx_earlyvec_start[];
extern const uint32_t omap16xx_earlyvec_end[];

/* tools/nuvi350/mksdimg.py looks for this text to name and mark the image */

#ifdef CONFIG_ARCH_BOARD_NUVI200
#  define LCD_LINE 319                   /* pixels per scanned line - 1 */
static const char g_board[] = "NUVI-BOARD:200;";
#else
#  define LCD_LINE 239
static const char g_board[] = "NUVI-BOARD:350;";
#endif

static uint32_t g_pgtable[4096] __attribute__((aligned(16384)));

static void omap16xx_mmu_enable(void)
{
  uint32_t ctrl;

  for (uint32_t i = 0; i < 4096; i++)
    {
      uint32_t pa = i << 20;
      uint32_t attr = SECT_DEV;

      if (pa >= OMAP_RAM_BASE && pa < OMAP_RAM_END)
        {
          attr = pa < OMAP_RAM_NC ? SECT_WB : SECT_NCB;
        }
      else if (pa == 0)
        {
          pa   = OMAP_VECTOR_RAM;
          attr = SECT_NCB;
        }

      g_pgtable[i] = pa | attr;
    }

  __asm__ __volatile__
  (
    "mov  r0, #0\n"
    "mcr  p15, 0, r0, c7, c10, 4\n"      /* drain write buffer */
    "mcr  p15, 0, r0, c7, c6, 0\n"       /* invalidate D-cache */
    "mcr  p15, 0, r0, c7, c5, 0\n"       /* invalidate I-cache */
    "mcr  p15, 0, r0, c8, c7, 0\n"       /* invalidate TLBs */
    "mcr  p15, 0, %0, c2, c0, 0\n"       /* TTB */
    "mvn  r0, #0\n"
    "mcr  p15, 0, r0, c3, c0, 0\n"       /* all domains manager */
    :
    : "r"(g_pgtable)
    : "r0", "memory"
  );

  __asm__ __volatile__("mrc p15, 0, %0, c1, c0, 0" : "=r"(ctrl));
  ctrl |= (1u << 12) | (1u << 3) | (1u << 2) | (1u << 0);  /* I, W, C, M */
  ctrl &= ~(1u << 13);                                     /* vectors at 0 */
  __asm__ __volatile__("mcr p15, 0, %0, c1, c0, 0\n nop\n nop\n nop\n"
                       : : "r"(ctrl) : "memory");
}

/* The nuvi 200 and 350 look alike from here but use the same pins for other
 * things.  Their screens scan in different directions, as the stock loader
 * set them up: on the other unit show red for 5 s and reset, before any pin
 * is touched.
 */

static void omap16xx_check_board(void)
{
  uint32_t fb;

  __asm__ __volatile__("" : : "r"(g_board));     /* keep the text */
  if ((getreg32(OMAP_LCD_TIMING0) & 0x3ff) == LCD_LINE)
    {
      return;
    }

  fb = getreg16(OMAP_LCDDMA_TOP) |
       (uint32_t)getreg16(OMAP_LCDDMA_TOP + 2) << 16;
  if (fb >= OMAP_RAM_NC && fb < OMAP_RAM_END - 32 - 320 * 240 * 2)
    {
      for (uint32_t i = 0; i < 320 * 240 * 2; i += 4)
        {
          putreg32(0xf800f800, fb + 32 + i);
        }
    }

  omap16xx_wdog_start(5000);
  for (; ; )
    {
    }
}

/* Called from arm_nommuhead.S right after .bss was cleared */

void omap16xx_earlyinit(void)
{
  volatile uint32_t *dst = (volatile uint32_t *)OMAP_VECTOR_RAM;
  const uint32_t *src = omap16xx_earlyvec_start;

  omap16xx_check_board();

#if CONFIG_OMAP16XX_WDOG_SEC > 0
  omap16xx_wdog_start(CONFIG_OMAP16XX_WDOG_SEC * 1000);
#endif

  while (src < omap16xx_earlyvec_end)
    {
      *dst++ = *src++;
    }

  omap16xx_mmu_enable();
#ifdef CONFIG_OMAP16XX_CRASHLOG
  omap16xx_crash_early();
#endif
  omap16xx_usbcon_init();
}

/* The console is set up in omap16xx_earlyinit() */

void arm_earlyserialinit(void)
{
}
