/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - SPIFFS Persistent Store
 *
 * Provides mount/wipe/stats for the offline data and certificate store.
 * All other espm_store subsystems (certs, buffer) depend on this being
 * initialized first.
 */
#ifndef ESPM_STORE_H
#define ESPM_STORE_H

#include "espm_types.h"
#include <stddef.h>
#include <stdbool.h>

/* SPIFFS VFS base path and partition label (must match partitions.csv) */
#define ESPM_STORE_BASE       "/spiffs"
#define ESPM_STORE_PARTITION  "store"

/**
 * @brief Mount the SPIFFS store partition.
 *
 * Safe to call multiple times (idempotent). Formats on first boot if
 * the partition has never been initialized.
 */
espm_err_t espm_store_init(void);

/**
 * @brief Securely wipe the store: overwrite all files with random data,
 *        then reformat the SPIFFS partition.
 *
 * This is a destructive operation. All certs and buffered data are lost.
 */
espm_err_t espm_store_wipe(void);

/** @brief Return approximate free bytes in the store partition. */
size_t     espm_store_free_bytes(void);

/** @brief Return true if the store is mounted and ready. */
bool       espm_store_is_mounted(void);

#endif /* ESPM_STORE_H */
