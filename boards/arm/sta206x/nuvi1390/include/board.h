/* boards/arm/sta206x/nuvi1390/include/board.h */

#ifndef __BOARDS_ARM_STA206X_NUVI1390_INCLUDE_BOARD_H
#define __BOARDS_ARM_STA206X_NUVI1390_INCLUDE_BOARD_H

/* Clocks (measured 2026-12-17): CPU ~351 MHz, MTU timers 3.25 MHz. */

#define BOARD_CPU_FREQUENCY   351000000


/* Firmware-update file format shared with the 52's launcher (nuvihome).
 * /dev/fwupdate (CONFIG_STA206X_FWUPDATE, sta206x_mnand.c) implements
 * these ioctls on the 1390; the HWID keeps a 52 update file from ever
 * matching this unit.
 */

#include <stdint.h>
#include <nuttx/fs/ioctl.h>

#define FWUIOC_RESET    _BOARDIOC(0x40)
#define FWUIOC_CHECK    _BOARDIOC(0x41)
#define FWUIOC_INSTALL  _BOARDIOC(0x42)
#define FWUIOC_LOADRAM  _BOARDIOC(0x43)   /* file already at 0x03800000 (m5 upload) */

/* /dev/gps (sta206x_gps.c): on-chip GPS coprocessor, RCIF calls */

#define GPSIOC_BOOT     _BOARDIOC(0x50)   /* load + start images A and B */
#define GPSIOC_RPC      _BOARDIOC(0x51)   /* arg: struct gps_rpc_s * */
#define GPSIOC_STOP     _BOARDIOC(0x52)   /* hold the coprocessor */

#ifndef __ASSEMBLY__
struct gps_rpc_s
{
  uint32_t id;                  /* RCIF id 0x02..0x2c */
  uint32_t p[10];               /* params; p[0] replaced by the pool address
                                 * when inlen or outlen != 0 */
  uint32_t result;              /* [0x1019fcb4] */
  uint16_t inlen;               /* bytes of buf copied to the pool first */
  uint16_t outlen;              /* bytes of the pool copied back to buf */
  uint8_t  buf[0x300] __attribute__((aligned(4)));
};
#endif
#define FWU_REAL        0
#define FWU_TEST        1
#define NVU_MAGIC       "NUVIUPD1"
#define NVU_HWID        972

struct nvu_header_s
{
  char     magic[8];
  uint32_t header_size;
  uint32_t hwid;
  uint32_t payload_size;
  uint32_t payload_crc;
  char     version[32];
  uint32_t flags;
  uint32_t header_crc;
};

#endif /* __BOARDS_ARM_STA206X_NUVI1390_INCLUDE_BOARD_H */
