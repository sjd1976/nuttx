/****************************************************************************
 * arch/arm/src/omap16xx/chip.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OMAP16xx registers used by the nuvi 350 port.  Values marked "measured"
 * were checked on the unit; the rest follows the TI manuals.
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_OMAP16XX_CHIP_H
#define __ARCH_ARM_SRC_OMAP16XX_CHIP_H

/* Interrupt handlers: level 1, then four level 2 banks */

#define OMAP_IH1_BASE        0xfffecb00
#define OMAP_IH2_BASE        0xfffe0000
#define OMAP_IH_BASE(b)      ((b) == 0 ? OMAP_IH1_BASE : \
                              OMAP_IH2_BASE + 0x100 * ((b) - 1))
#define OMAP_IH_ITR          0x00
#define OMAP_IH_MIR          0x04      /* 1 = masked */
#define OMAP_IH_SIR_IRQ      0x10
#define OMAP_IH_CONTROL      0x18      /* bit 0: new IRQ agreement (ack) */
#define OMAP_IH_ILR(n)       (0x1c + 4 * (n))   /* bit 1: level, bit 0: FIQ */

/* MPU timer 1.  Reads of CNTL return garbage in the upper bits: never
 * read-modify-write it.
 */

#define OMAP_TIMER1_CNTL     0xfffec500
#define OMAP_TIMER1_LOAD     0xfffec504
#define OMAP_TIMER1_READ     0xfffec508
#define OMAP_TIMER_ST        0x01
#define OMAP_TIMER_AR        0x02
#define OMAP_TIMER_CLKEN     0x20
#define OMAP_TIMER_HZ        6000000   /* prescaler /2, measured */

/* 32768 Hz up-counter, always running */

#define OMAP_SYNC32K         0xfffbc410
#define OMAP_SYNC32K_HZ      32768

/* 32 kHz watchdog, counts up to 0xffffffff, then resets the SoC (measured) */

#define OMAP_WDT_BASE        0xfffeb000
#define OMAP_WDT_LDR         (OMAP_WDT_BASE + 0x2c)
#define OMAP_WDT_TGR         (OMAP_WDT_BASE + 0x30)
#define OMAP_WDT_CNTRL       (OMAP_WDT_BASE + 0x24)
#define OMAP_WDT_WPS         (OMAP_WDT_BASE + 0x34)
#define OMAP_WDT_SPR         (OMAP_WDT_BASE + 0x48)

/* GPIO modules 1..4 at 0xfffbe400, 0xfffbec00, 0xfffbb400, 0xfffbbc00 */

#define OMAP_GPIO_IN         0x2c
#define OMAP_GPIO_OUT        0x30
#define OMAP_GPIO_DIR        0x34      /* 1 = input */
#define OMAP_GPIO_CLR        0xb0
#define OMAP_GPIO_SET        0xf0

/* RAM (32 MB at 0x10000000).  The last 2 MB are not cached:
 *   0x11e00000  exception vectors, seen by the CPU at address 0
 *   0x11e01000  console ring (header + 256 KB)
 *   0x11e42000  state at the last tick, for a look after a reset
 *   0x11e50000  crash record (32 KB, omap16xx_crash.c)
 *   0x11e60000  copy of the USB loader (CONFIG_OMAP16XX_WARM_LOADER)
 *   0x11e80000  audio ring (32 KB)
 *   0x11f69f80, 0x11fb4fc0, 0x11fda7e0  framebuffers of the loader
 */

#define OMAP_RAM_BASE        0x10000000
#define OMAP_FWU_BUF         0x11c00000u
#define OMAP_FWU_BUFSIZE     0x00200000u
#define OMAP_RAM_NC          0x11e00000
#define OMAP_RAM_END         0x12000000
#define OMAP_VECTOR_RAM      OMAP_RAM_NC
#define OMAP_LOG_BASE        0x11e01000

/* Words: ticks, PC, LR, SP, PID, cause (0 = none noted, 1 = software reset,
 * 2 = switched off), first 8 letters of the task name.  Survives a reset;
 * read it from the monitor: nuvimon dump 0x11e42000 32
 */

#define OMAP_LASTTICK        0x11e42000

#define NUVI_CRASH_BASE      0x11e50000          /* common/nuvi_crash.c */
#define NUVI_CRASH_SIZE      0x00008000
#define NUVI_CRASH_FILE      "/mnt/sd/crash.txt"

/* Words: magic, length; then the ldr.bin image */

#define OMAP_WARM_BASE       0x11e60000
#define OMAP_WARM_MAGIC      0x4d524157
#define OMAP_WARM_MAXLEN     0x0001fff8
#define OMAP_LOADER_BASE     0x10040000

/* LCD DMA start address, two 16-bit registers, and its known values */

#define OMAP_LCDDMA_TOP      0xfffee3c8
#define OMAP_FB0_BASE        0x11fb4fc0
#define OMAP_FB1_BASE        0x11fda7e0          /* nuvi 350 */
#define OMAP_FB2_BASE        0x11f69f80          /* nuvi 200 */

/* LCD timing 0, bits 0-9: pixels per line - 1.  The panel of the 350 scans
 * 240x320, that of the 200 320x240.
 */

#define OMAP_LCD_TIMING0     0xfffec004

#ifndef __ASSEMBLY__
void omap16xx_wdog_start(uint32_t ms);
void omap16xx_wdog_feed(void);
void omap16xx_reboot_boot(void);
void omap16xx_usbcon_init(void);
void omap16xx_usbcon_poll(void);
int omap16xx_touch_initialize(void);
int omap16xx_touch_aux(uint8_t cmd);
int omap16xx_backlight_initialize(void);
int omap16xx_power_initialize(void);
int omap16xx_sdcard_initialize(void);
int omap16xx_nand_initialize(void);
int omap16xx_gps_initialize(void);
int omap16xx_pcm_initialize(void);
void omap16xx_rtc_restore(void);
void omap16xx_crash_early(void);
int omap16xx_crash_initialize(void);
#endif

#endif /* __ARCH_ARM_SRC_OMAP16XX_CHIP_H */
