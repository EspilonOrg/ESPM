/* SPDX-License-Identifier: MIT */
/*
 * ESPM - ELF Loader
 */
#ifndef ESPM_LOADER_H
#define ESPM_LOADER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "espm_types.h"

typedef void *(*espm_resolver_fn)(const char *name);

espm_err_t espm_load(const void *elf_data, size_t elf_size,
                     espm_resolver_fn resolver, espm_module_t *mod);

void espm_unload(espm_module_t *mod);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_LOADER_H */
