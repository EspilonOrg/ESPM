/* SPDX-License-Identifier: MIT */
/* Host fakes shared by the store tests: an in-memory NVS, a mutex that does
 * nothing (one thread), and recorders for mbedtls. */
#include "freertos/semphr.h"
#include "nvs.h"
#include "esp_spiffs.h"
#include "mbedtls/hkdf.h"
#include "mbedtls/md.h"
#include "mbedtls/aes.h"
#include "mbedtls/platform_util.h"
#include "espm_store.h"
#include <string.h>
#include <stdlib.h>

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t) { (void)s; (void)t; return 1; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { (void)s; return 1; }
const char *esp_err_to_name(esp_err_t e) { (void)e; return "err"; }
__attribute__((weak)) bool espm_store_is_mounted(void) { return true; }
__attribute__((weak)) void espm_buf_init(void) {}
int  format_calls;
esp_err_t esp_spiffs_info(const char *l, size_t *t, size_t *u) { (void)l; *t = 1; *u = 0; return 0; }
esp_err_t esp_spiffs_format(const char *l) { (void)l; format_calls++; return 0; }

/* ---- NVS ---- */
#define NK 64
static struct { char key[32]; unsigned char *v; size_t n; int used; } kv[NK];
int nvs_commits;
int nvs_key_count(void) { int c = 0; for (int i = 0; i < NK; i++) c += kv[i].used; return c; }
int nvs_has(const char *k) { for (int i = 0; i < NK; i++) if (kv[i].used && !strcmp(kv[i].key, k)) return 1; return 0; }
void nvs_reset(void) { for (int i = 0; i < NK; i++) { free(kv[i].v); memset(&kv[i], 0, sizeof(kv[i])); } }
static int slot(const char *k, int create)
{
    for (int i = 0; i < NK; i++) if (kv[i].used && !strcmp(kv[i].key, k)) return i;
    if (!create) return -1;
    for (int i = 0; i < NK; i++) if (!kv[i].used) { kv[i].used = 1; strcpy(kv[i].key, k); return i; }
    return -1;
}
static esp_err_t put(const char *k, const void *v, size_t n)
{
    if (strlen(k) > 15) return ESP_FAIL;          /* NVS key limit */
    int i = slot(k, 1); if (i < 0) return ESP_FAIL;
    free(kv[i].v); kv[i].v = malloc(n ? n : 1); memcpy(kv[i].v, v, n); kv[i].n = n; return 0;
}
static esp_err_t get(const char *k, void *v, size_t *n, int exact)
{
    int i = slot(k, 0); if (i < 0) return ESP_ERR_NVS_NOT_FOUND;
    if (exact && *n != kv[i].n) return ESP_FAIL;
    if (!v) { *n = kv[i].n; return 0; }
    if (*n < kv[i].n) return ESP_FAIL;
    memcpy(v, kv[i].v, kv[i].n); *n = kv[i].n; return 0;
}
esp_err_t nvs_open(const char *ns, int m, nvs_handle_t *h) { (void)ns; (void)m; *h = 1; return 0; }
esp_err_t nvs_set_str(nvs_handle_t h, const char *k, const char *v) { (void)h; return put(k, v, strlen(v) + 1); }
esp_err_t nvs_get_str(nvs_handle_t h, const char *k, char *v, size_t *n) { (void)h; return get(k, v, n, 0); }
esp_err_t nvs_set_blob(nvs_handle_t h, const char *k, const void *v, size_t n) { (void)h; return put(k, v, n); }
esp_err_t nvs_get_blob(nvs_handle_t h, const char *k, void *v, size_t *n) { (void)h; return get(k, v, n, 0); }
esp_err_t nvs_set_i32(nvs_handle_t h, const char *k, int32_t v) { (void)h; return put(k, &v, 4); }
esp_err_t nvs_get_i32(nvs_handle_t h, const char *k, int32_t *v) { (void)h; size_t n = 4; return get(k, v, &n, 1); }
esp_err_t nvs_set_u32(nvs_handle_t h, const char *k, uint32_t v) { (void)h; return put(k, &v, 4); }
esp_err_t nvs_get_u32(nvs_handle_t h, const char *k, uint32_t *v) { (void)h; size_t n = 4; return get(k, v, &n, 1); }
esp_err_t nvs_erase_key(nvs_handle_t h, const char *k)
{ (void)h; int i = slot(k, 0); if (i < 0) return ESP_ERR_NVS_NOT_FOUND; free(kv[i].v); memset(&kv[i], 0, sizeof(kv[i])); return 0; }
esp_err_t nvs_commit(nvs_handle_t h) { (void)h; nvs_commits++; return 0; }

/* ---- mbedtls ---- */
int hkdf_calls, hkdf_fail_on;                 /* fail the Nth call (1-based), 0 = never */
int mbedtls_hkdf(const mbedtls_md_info_t *md, const unsigned char *s, size_t sl, const unsigned char *ikm, size_t il,
                 const unsigned char *info, size_t infol, unsigned char *okm, size_t ol)
{
    (void)md; (void)s; (void)sl; (void)ikm; (void)il; (void)info; (void)infol;
    hkdf_calls++;
    memset(okm, 0x5A, ol);                    /* derived bytes are written before a failure, as in mbedtls */
    return (hkdf_fail_on && hkdf_calls == hkdf_fail_on) ? -1 : 0;
}
const mbedtls_md_info_t *mbedtls_md_info_from_type(int t) { static mbedtls_md_info_t i; (void)t; return &i; }
int mbedtls_md_hmac(const mbedtls_md_info_t *m, const unsigned char *k, size_t kl, const unsigned char *in, size_t il, unsigned char *o)
{ (void)m; (void)k; (void)kl; (void)in; (void)il; memset(o, 0x11, 32); return 0; }
void mbedtls_aes_init(mbedtls_aes_context *c) { (void)c; }
void mbedtls_aes_free(mbedtls_aes_context *c) { (void)c; }
int mbedtls_aes_setkey_enc(mbedtls_aes_context *c, const unsigned char *k, unsigned b) { (void)c; (void)k; (void)b; return 0; }
int mbedtls_aes_setkey_dec(mbedtls_aes_context *c, const unsigned char *k, unsigned b) { (void)c; (void)k; (void)b; return 0; }
int mbedtls_aes_crypt_cbc(mbedtls_aes_context *c, int m, size_t l, unsigned char iv[16], const unsigned char *i, unsigned char *o)
{ (void)c; (void)m; (void)iv; memcpy(o, i, l); return 0; }
void mbedtls_platform_zeroize(void *p, size_t n) { volatile unsigned char *v = p; while (n--) *v++ = 0; }
esp_err_t esp_vfs_spiffs_register(const esp_vfs_spiffs_conf_t *c) { (void)c; return 0; }
