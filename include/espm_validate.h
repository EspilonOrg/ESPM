/* SPDX-License-Identifier: MIT */
/*
 * ESPM - ELF Validation
 */
#ifndef ESPM_VALIDATE_H
#define ESPM_VALIDATE_H

#include "espm_types.h"

espm_err_t espm_validate(const void *elf_data, size_t elf_size);

#endif /* ESPM_VALIDATE_H */
