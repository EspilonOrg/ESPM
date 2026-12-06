#pragma once
/* persist test: the registry is a recorder */
#include "espm_types.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef struct {
    const char *name; const void *data; size_t data_size;
    int core_id; uint32_t timeout_ms; bool verify;
} espm_load_config_t;
#define ESPM_LOAD_CONFIG_DEFAULT() { .core_id = ESPM_CORE_ANY }
espm_err_t espm_registry_load(const espm_load_config_t *config);
