/* SPDX-License-Identifier: MIT */
/* Host replacement of include/espm_store.h: the store lives under ./root. */
#pragma once
#include "espm_types.h"
#include <stddef.h>
#include <stdbool.h>
#define ESPM_STORE_BASE       "./root"
#define ESPM_STORE_PARTITION  "store"
void       espm_buf_init(void);
bool       espm_store_is_mounted(void);
