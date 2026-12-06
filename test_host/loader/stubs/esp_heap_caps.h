/* SPDX-License-Identifier: MIT */
#pragma once
#include <stddef.h>
#define MALLOC_CAP_EXEC   1
#define MALLOC_CAP_SPIRAM 2
#define MALLOC_CAP_8BIT   4
void *heap_caps_malloc(size_t n, unsigned caps);
void heap_caps_free(void *p);
size_t heap_caps_get_largest_free_block(unsigned caps);
