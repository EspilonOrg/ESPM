/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Architecture-specific Relocations
 */
#ifndef ESPM_RELOC_H
#define ESPM_RELOC_H

#include "espm_types.h"

int espm_reloc_apply(void *target, int rtype, uint32_t sym_addr, int32_t addend);

#endif /* ESPM_RELOC_H */
