/* SPDX-License-Identifier: MIT */
/*
 * espilonRTOS - Offline Data Buffer
 *
 * FIFO ring buffer stored on SPIFFS for data captured while the C2 is
 * unreachable. When the C2 reconnects, call espm_buf_flush() to deliver
 * all pending entries via a callback, then zero-delete them from flash.
 *
 * Entry types below are conventions - modules may use ESPM_BUF_TYPE_CUSTOM
 * and interpret the payload however they wish.
 */
#ifndef ESPM_BUFFER_H
#define ESPM_BUFFER_H

#include "espm_types.h"
#include <stdint.h>
#include <stddef.h>

/* ── Entry type tags ─────────────────────────────────────── */
#define ESPM_BUF_TYPE_SCAN    0x01   /* WiFi / BLE scan results   */
#define ESPM_BUF_TYPE_PCAP    0x02   /* Packet capture chunk      */
#define ESPM_BUF_TYPE_LOG     0x03   /* Module log line           */
#define ESPM_BUF_TYPE_CREDS   0x04   /* Captured credentials      */
#define ESPM_BUF_TYPE_CUSTOM  0xFF   /* Module-defined payload    */

/**
 * @brief Flush callback invoked once per buffered entry.
 *
 * @param type    Entry type tag (ESPM_BUF_TYPE_*)
 * @param ts_ms   Timestamp when entry was pushed (ms since boot)
 * @param data    Entry payload (valid only during the callback)
 * @param len     Payload length in bytes
 * @param ctx     User context pointer passed to espm_buf_flush()
 */
typedef void (*espm_buf_flush_fn)(uint8_t type, uint64_t ts_ms,
                                  const void *data, size_t len, void *ctx);

/**
 * @brief Push data into the offline buffer.
 *
 * If the buffer is full (max entries reached), the oldest entry is evicted
 * to make room (FIFO eviction policy).
 *
 * @param type  Entry type tag
 * @param data  Payload to store
 * @param len   Payload length (max CONFIG_ESPM_BUF_MAX_PAYLOAD)
 */
espm_err_t espm_buf_push(uint8_t type, const void *data, size_t len);

/**
 * @brief Flush all pending entries via @p fn, then zero-delete from flash.
 *
 * Called by the C2 reconnect handler. Stops early on OOM; remaining
 * entries are preserved for the next flush attempt.
 */
espm_err_t espm_buf_flush(espm_buf_flush_fn fn, void *ctx);

/** @brief Number of entries waiting in the buffer. */
uint32_t   espm_buf_pending_count(void);

/** @brief Approximate bytes used by the buffer on flash. */
size_t     espm_buf_pending_bytes(void);

/** @brief Delete all buffered entries without delivering them. */
espm_err_t espm_buf_clear(void);

/**
 * @brief Initialize buffer internals (mutex).
 *
 * Called by espm_store_init() during single-threaded boot.
 * Must complete before any task calls espm_buf_push() or espm_buf_flush().
 */
void espm_buf_init(void);

#endif /* ESPM_BUFFER_H */
