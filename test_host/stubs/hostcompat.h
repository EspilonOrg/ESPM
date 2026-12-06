/* SPDX-License-Identifier: MIT */
/* Force-included by the host build: newlib/BSD bits glibc lacks. */
#pragma once
#include <string.h>
#include <stddef.h>
static inline size_t strlcpy(char *d, const char *s, size_t n)
{
    size_t l = strlen(s);
    if (n) { size_t c = l >= n ? n - 1 : l; memcpy(d, s, c); d[c] = 0; }
    return l;
}
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
