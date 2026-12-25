/****************************************************************************
 * boards/arm/sta206x/nuvi1390/src/nuvi1390_exports.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pulls commonly needed libc, POSIX, networking, math, and ARM EABI helper
 * symbols into the base image so tools/mksymtab_elf.py exports them to
 * storage-backed ELF binaries and dlopen() plugins.
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_NUVI1390_SYMTAB

#include <arpa/inet.h>
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <malloc.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static volatile uint64_t g_keep_u64;
static volatile double g_keep_f64;

static void keep_libgcc_helpers(void)
{
  volatile int a = 17;
  volatile int b = 5;
  volatile unsigned ua = 17u;
  volatile unsigned ub = 5u;
  volatile int64_t la = 123456789LL;
  volatile int64_t lb = 7LL;
  volatile uint64_t ula = 123456789ULL;
  volatile uint64_t ulb = 7ULL;
  volatile float fa = 1.5f;
  volatile float fb = 2.5f;
  volatile double da = 1.5;
  volatile double db = 2.5;

  /* Force integer/64-bit/soft-float ARM EABI helpers to link in pass 1 */

  int q = a / b;
  int r = a % b;
  unsigned uq = ua / ub;
  unsigned ur = ua % ub;
  int64_t lq = la / lb;
  int64_t lr = la % lb;
  uint64_t ulq = ula / ulb;
  uint64_t ulr = ula % ulb;

  float fc = fa + fb - fa * fb / fb;
  double dc = da + db - da * db / db;
  fc += (float)a + (float)ua;
  dc += (double)fc + (double)a + (double)ua;
  q += (int)fc + (int)dc;

  g_keep_u64 = (uint64_t)(q + r) + (uint64_t)(uq + ur) +
               (uint64_t)(lq + lr) + ulq + ulr;
  g_keep_f64 = dc + (double)fc;
}

static const void * const g_keep_exports[] =
{
  /* stdio / stdlib / string */

  (const void *)fopen,
  (const void *)fclose,
  (const void *)fread,
  (const void *)fwrite,
  (const void *)fseek,
  (const void *)ftell,
  (const void *)feof,
  (const void *)ferror,
  (const void *)rewind,
  (const void *)fflush,
  (const void *)fgets,
  (const void *)fputs,
  (const void *)fgetc,
  (const void *)fputc,
  (const void *)fprintf,
  (const void *)vfprintf,
  (const void *)vsnprintf,
  (const void *)sscanf,
  (const void *)puts,
  (const void *)putchar,
  (const void *)getchar,
  (const void *)fileno,
  (const void *)remove,
  (const void *)rename,
  (const void *)malloc,
  (const void *)calloc,
  (const void *)realloc,
  (const void *)free,
  (const void *)mallinfo,
  (const void *)qsort,
  (const void *)bsearch,
  (const void *)atoi,
  (const void *)atol,
  (const void *)strtol,
  (const void *)strtoul,
  (const void *)strtod,
  (const void *)rand,
  (const void *)srand,
  (const void *)exit,
  (const void *)_exit,
  (const void *)abort,
  (const void *)abs,
  (const void *)strdup,
  (const void *)strcasecmp,
  (const void *)strncasecmp,
  (const void *)memchr,
  (const void *)memcmp,
  (const void *)memmove,
  (const void *)strstr,
  (const void *)strchr,
  (const void *)strrchr,
  (const void *)strncat,
  (const void *)strncpy,

  /* POSIX / FS / devices / IPC */

  (const void *)open,
  (const void *)close,
  (const void *)read,
  (const void *)write,
  (const void *)lseek,
  (const void *)ioctl,
  (const void *)fcntl,
  (const void *)stat,
  (const void *)fstat,
  (const void *)access,
  (const void *)mkdir,
  (const void *)unlink,
  (const void *)opendir,
  (const void *)readdir,
  (const void *)closedir,
  (const void *)mmap,
  (const void *)munmap,
  (const void *)poll,
  (const void *)usleep,
  (const void *)nanosleep,
  (const void *)sleep,
  (const void *)clock_gettime,
  (const void *)gettimeofday,
  (const void *)time,
  (const void *)gmtime_r,
  (const void *)localtime_r,
  (const void *)mktime,
  (const void *)posix_spawn,
  (const void *)waitpid,
  (const void *)kill,
  (const void *)dlopen,
  (const void *)dlsym,
  (const void *)dlclose,
  (const void *)dlerror,

  /* Networking */

  (const void *)socket,
  (const void *)bind,
  (const void *)connect,
  (const void *)listen,
  (const void *)accept,
  (const void *)send,
  (const void *)sendto,
  (const void *)recv,
  (const void *)recvfrom,
  (const void *)setsockopt,
  (const void *)getsockopt,
  (const void *)shutdown,
  (const void *)getaddrinfo,
  (const void *)freeaddrinfo,
  (const void *)inet_aton,
  (const void *)inet_ntoa,
  (const void *)inet_pton,
  (const void *)inet_ntop,
  (const void *)htons,
  (const void *)ntohs,
  (const void *)htonl,
  (const void *)ntohl,

  /* Math */

  (const void *)sin,
  (const void *)cos,
  (const void *)tan,
  (const void *)atan2,
  (const void *)sqrt,
  (const void *)fabs,
  (const void *)floor,
  (const void *)ceil,
  (const void *)pow,
  (const void *)sinf,
  (const void *)cosf,
  (const void *)sqrtf,
  (const void *)fabsf,
  (const void *)floorf,
};

void nuvi1390_keep_exports(void)
{
  static volatile const void *sink;

  if (sink != NULL)
    {
      keep_libgcc_helpers();
    }

  sink = g_keep_exports;
}

#endif /* CONFIG_NUVI1390_SYMTAB */
