/* SPDX-License-Identifier: MIT */
/*
 * The lwIP `struct sockaddr_in`, compiled from the text of the real lwIP
 * headers: run.sh cuts the two structs and the two typedefs out of
 * lwip/sockets.h and lwip/inet.h of the ESP-IDF tree into LWIP_SOCKADDR_INC.
 * When the IDF tree is not there, run.sh defines LWIP_SOCKADDR_RESTATED and the
 * layout below, written out from lwIP 2.x, is used instead (the summary line
 * says which one was used).
 *
 * This file also holds the reporting, so test_sockaddr.c, which includes
 * espm.h (printf, memcpy... are syscall macros there), needs no libc.
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t  u8_t;
typedef uint16_t u16_t;
typedef uint32_t u32_t;
typedef u32_t    in_addr_t;

#ifdef LWIP_SOCKADDR_RESTATED
typedef u8_t  sa_family_t;
typedef u16_t in_port_t;
struct in_addr { in_addr_t s_addr; };
struct sockaddr_in {
    u8_t            sin_len;
    sa_family_t     sin_family;
    in_port_t       sin_port;
    struct in_addr  sin_addr;
    char            sin_zero[8];
};
static const int lwip_source_is_real = 0;
#else
#include LWIP_SOCKADDR_INC
static const int lwip_source_is_real = 1;
#endif

#define SZ(m) sizeof(((struct sockaddr_in *)0)->m)

/* index order shared with test_sockaddr.c */
const unsigned long lwip_sockaddr_in[] = {
    sizeof(struct sockaddr_in),
    offsetof(struct sockaddr_in, sin_len),    SZ(sin_len),
    offsetof(struct sockaddr_in, sin_family), SZ(sin_family),
    offsetof(struct sockaddr_in, sin_port),   SZ(sin_port),
    offsetof(struct sockaddr_in, sin_addr),   SZ(sin_addr),
    offsetof(struct sockaddr_in, sin_zero),   SZ(sin_zero),
};

int      lwip_len_of(const void *p)    { return ((const struct sockaddr_in *)p)->sin_len; }
int      lwip_family_of(const void *p) { return ((const struct sockaddr_in *)p)->sin_family; }
unsigned lwip_port_of(const void *p)   { return ((const struct sockaddr_in *)p)->sin_port; }
unsigned lwip_addr_of(const void *p)   { return ((const struct sockaddr_in *)p)->sin_addr.s_addr; }

static int g_run, g_fail;

void t_check(const char *name, int ok)
{
    g_run++;
    if (ok) {
        printf("  ok   %s\n", name);
    } else {
        printf("  FAIL %s\n", name);
        g_fail++;
    }
}

int t_summary(void)
{
    printf("%d check(s), %d failed (lwIP layout taken from %s)\n", g_run, g_fail,
           lwip_source_is_real ? "the real lwIP headers" : "the restated layout");
    return g_fail ? 1 : 0;
}
