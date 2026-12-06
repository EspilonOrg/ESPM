/* SPDX-License-Identifier: MIT */
/*
 * espm_sockaddr_t must be byte for byte lwIP's struct sockaddr_in. The
 * sock_connect, sock_bind, sendto and recvfrom syscalls hand the address to
 * lwIP as is, and lwIP reads sin_len first and an 8-bit sin_family second: a
 * type laid out like the Linux one (16-bit sin_family at offset 0) makes
 * connect() and bind() fail for every module that uses it.
 *
 * This file includes espm.h, which turns printf, memcpy and friends into
 * syscall macros: it calls no libc function. The lwIP side and the reporting
 * are in lwip_sockaddr.c.
 */
#include <stddef.h>

#include "espm.h"

extern const unsigned long lwip_sockaddr_in[];
enum { L_SIZE, L_LEN_OFF, L_LEN_SZ, L_FAM_OFF, L_FAM_SZ, L_PORT_OFF, L_PORT_SZ,
       L_ADDR_OFF, L_ADDR_SZ, L_ZERO_OFF, L_ZERO_SZ };
extern int      lwip_len_of(const void *p);
extern int      lwip_family_of(const void *p);
extern unsigned lwip_port_of(const void *p);
extern unsigned lwip_addr_of(const void *p);
extern void     t_check(const char *name, int ok);
extern int      t_summary(void);

#define SZ(m) sizeof(((espm_sockaddr_t *)0)->m)

int main(void)
{
    t_check("sizeof(espm_sockaddr_t) == sizeof(struct sockaddr_in)", sizeof(espm_sockaddr_t) == lwip_sockaddr_in[L_SIZE]);
    t_check("sin_len: same offset and size as lwIP (8 bits at offset 0)", offsetof(espm_sockaddr_t, sin_len) == lwip_sockaddr_in[L_LEN_OFF] && SZ(sin_len) == lwip_sockaddr_in[L_LEN_SZ]);
    t_check("sin_family: same offset and size as lwIP (8 bits at offset 1)", offsetof(espm_sockaddr_t, sin_family) == lwip_sockaddr_in[L_FAM_OFF] && SZ(sin_family) == lwip_sockaddr_in[L_FAM_SZ]);
    t_check("sin_port: same offset and size as lwIP", offsetof(espm_sockaddr_t, sin_port) == lwip_sockaddr_in[L_PORT_OFF] && SZ(sin_port) == lwip_sockaddr_in[L_PORT_SZ]);
    t_check("sin_addr: same offset and size as lwIP", offsetof(espm_sockaddr_t, sin_addr) == lwip_sockaddr_in[L_ADDR_OFF] && SZ(sin_addr) == lwip_sockaddr_in[L_ADDR_SZ]);
    t_check("sin_zero: same offset and size as lwIP", offsetof(espm_sockaddr_t, sin_zero) == lwip_sockaddr_in[L_ZERO_OFF] && SZ(sin_zero) == lwip_sockaddr_in[L_ZERO_SZ]);

    /* What a module does: fill the fields, hand the bytes to the syscall. lwIP must read the same values back. */
    espm_sockaddr_t a = { 0 };
    a.sin_family = AF_INET;
    a.sin_port = htons(8080);
    a.sin_addr = htonl(ESPM_IP(10, 0, 0, 1));
    t_check("lwIP reads AF_INET from the sin_family a module wrote", lwip_family_of(&a) == AF_INET);
    t_check("lwIP reads the port a module wrote", lwip_port_of(&a) == htons(8080));
    t_check("lwIP reads the address a module wrote", lwip_addr_of(&a) == htonl(ESPM_IP(10, 0, 0, 1)));
    a.sin_len = (uint8_t)sizeof(a);
    t_check("lwIP reads the sin_len a module wrote", lwip_len_of(&a) == (int)sizeof(a));
    return t_summary();
}
