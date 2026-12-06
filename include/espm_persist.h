/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Persistent Module Storage (NVS)
 */
#ifndef ESPM_PERSIST_H
#define ESPM_PERSIST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "espm_types.h"

espm_err_t espm_persist_init(void);
espm_err_t espm_persist_save(const char *name, const void *data, size_t size,
                             int core_id, uint32_t timeout_ms);
espm_err_t espm_persist_delete(const char *name);
espm_err_t espm_persist_autoload(void);

#ifdef __cplusplus
}
#endif

#endif /* ESPM_PERSIST_H */
