/****************************************************************************
 * include/nuttx/audio/nuvi_pcm.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ioctl()s of /dev/audio0 on the nuvi boards (16-bit PCM).  One list for all
 * drivers and programs: a number must not mean two things.
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_AUDIO_NUVI_PCM_H
#define __INCLUDE_NUTTX_AUDIO_NUVI_PCM_H

#include <nuttx/fs/ioctl.h>

#define PCMIOC_SETRATE  _AUDIOIOC(0x70)   /* Hz */
#define PCMIOC_SETVOL   _AUDIOIOC(0x71)   /* 0..100 */
#define PCMIOC_DRAIN    _AUDIOIOC(0x72)   /* wait until all is played */
#define PCMIOC_CALL     _AUDIOIOC(0x73)   /* 1 = phone call audio, 0 = back */
#define PCMIOC_SETCH    _AUDIOIOC(0x74)   /* 2 = stereo, after SETRATE; fails
                                           * where there is only mono */

#endif /* __INCLUDE_NUTTX_AUDIO_NUVI_PCM_H */
