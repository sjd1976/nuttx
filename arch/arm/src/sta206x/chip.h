/* arch/arm/src/sta206x/chip.h - nuvi 1390 register map
 * (live-measured with the bare-metal monitor unless marked; see docs/nuvi1390.md).
 */

#ifndef __ARCH_ARM_SRC_STA206X_CHIP_H
#define __ARCH_ARM_SRC_STA206X_CHIP_H

/* VIC: ARM PL190 PrimeCell (ID read live).  Nomadik puts a second bank at
 * +0x20 for IRQs 32-63 (assumption, verify).
 */

#define STA_VIC_BASE           0x10140000
#define STA_VIC_IRQSTATUS(b)   (STA_VIC_BASE + 0x20 * (b) + 0x000)
#define STA_VIC_RAWINTR(b)     (STA_VIC_BASE + 0x20 * (b) + 0x008)
#define STA_VIC_INTSELECT(b)   (STA_VIC_BASE + 0x20 * (b) + 0x00c)
#define STA_VIC_INTENABLE(b)   (STA_VIC_BASE + 0x20 * (b) + 0x010)
#define STA_VIC_INTENCLEAR(b)  (STA_VIC_BASE + 0x20 * (b) + 0x014)

/* MTU timers (Nomadik MTU layout): IMSC/RIS/MIS/ICR, then timer n at
 * 0x10 + 0x10 n: LR, VAL, CR, BGLR.  MTU1 timer 3 = free-running 3.25 MHz
 * down counter left by the loader (CR 0x82).
 */

#define STA_MTU0_BASE          0x101e2000
#define STA_MTU1_BASE          0x101e3000
#define STA_MTU_IMSC(m)        ((m) + 0x00)
#define STA_MTU_RIS(m)         ((m) + 0x04)
#define STA_MTU_MIS(m)         ((m) + 0x08)
#define STA_MTU_ICR(m)         ((m) + 0x0c)
#define STA_MTU_LR(m, n)       ((m) + 0x10 + 0x10 * (n))
#define STA_MTU_VAL(m, n)      ((m) + 0x14 + 0x10 * (n))
#define STA_MTU_CR(m, n)       ((m) + 0x18 + 0x10 * (n))
#define STA_MTU_BGLR(m, n)     ((m) + 0x1c + 0x10 * (n))
#define STA_MTU_CR_ENA         0x80
#define STA_MTU_CR_PERIODIC    0x40
#define STA_MTU_CR_32BIT       0x02
#define STA_MTU_HZ             3250000
#define STA_FREERUN            STA_MTU_VAL(STA_MTU1_BASE, 3)  /* counts DOWN */

/* Tick timer: configured in sta206x_timerisr.c (block/timer/IRQ there). */

/* Watchdog: ARM SP805, clocked at 32 kHz (measured 32866 Hz).  Used
 * only in interrupt mode (sta206x_crash.c): its reset output ends in the
 * loader's sleep path (2026-12-18).
 */

#define STA_WDT_BASE           0x101e1000
#define STA_WDT_LOAD           (STA_WDT_BASE + 0x000)
#define STA_WDT_VALUE          (STA_WDT_BASE + 0x004)
#define STA_WDT_CTRL           (STA_WDT_BASE + 0x008)   /* b0 INTEN, b1 RESEN */
#define STA_WDT_INTCLR         (STA_WDT_BASE + 0x00c)
#define STA_WDT_RIS            (STA_WDT_BASE + 0x010)
#define STA_WDT_LOCK           (STA_WDT_BASE + 0xc00)
#define STA_WDT_UNLOCK_KEY     0x1acce551
#define STA_VIC_FIQSTATUS(b)   (STA_VIC_BASE + 0x20 * (b) + 0x004)

/* Crash record: survives the restart from flash (above the console ring
 * 0x03d00000-0x03d400ff, below m5's warm flag 0x03dff000; uncached).
 */

#define STA_CRASH_BASE         0x03d80000
#define STA_CRASH_SIZE         0x00008000
#define NUVI_CRASH_BASE        STA_CRASH_BASE   /* common/nuvi_crash.c */
#define NUVI_CRASH_SIZE        STA_CRASH_SIZE
#define NUVI_CRASH_TASKHANG    1

/* common/nuvi_fb.c: framebuffer address register, the loader's value and
 * the uncached RAM it has to be in.
 */

#define NUVI_FB_ADDRREG        STA_LCD_UPBASE
#define NUVI_FB_DEFAULT        STA_FB_BASE
#define NUVI_FB_RAMFIRST       0x03e00000
#define NUVI_FB_RAMEND         0x04000000

#ifdef CONFIG_STA206X_WDOG
/* arm_initialstate.c: threads start with FIQ unmasked, so the hang
 * watchdog's FIQ also gets through while IRQs are disabled.
 */

#  define ARM_THREADS_FIQ_ENABLED 1
#endif

/* Mentor MUSB + ST glue (0x10200204) */

#define STA_USB_BASE           0x10200000

/* LCD: PL110 (ST variant), 480x272 RGB565 */

#define STA_LCD_BASE           0x10120000
#define STA_LCD_UPBASE         (STA_LCD_BASE + 0x10)
#define STA_LCD_CONTROL        (STA_LCD_BASE + 0x1c)   /* b0 LCDEN, b11 LCDPWR */
#define STA_FB_BASE            0x03f80800
#define STA_FB_WIDTH           480
#define STA_FB_HEIGHT          272

#ifndef __ASSEMBLY__
#include <stdbool.h>
#include <stddef.h>
void sta206x_mark(const char *m);
void sta206x_panic_boot(void) __attribute__((noreturn));
void sta206x_wdog_disable(void);
void sta206x_wdog_hold(bool hold);
#endif

#endif /* __ARCH_ARM_SRC_STA206X_CHIP_H */
