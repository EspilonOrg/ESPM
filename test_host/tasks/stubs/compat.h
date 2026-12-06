/* SPDX-License-Identifier: MIT */
/* Force-included. strlcpy is BSD/newlib, not in every glibc the host may have. */
#ifndef SIM_COMPAT_H
#define SIM_COMPAT_H

#include <stddef.h>

size_t sim_strlcpy(char *dst, const char *src, size_t n);
#define strlcpy sim_strlcpy

#endif
