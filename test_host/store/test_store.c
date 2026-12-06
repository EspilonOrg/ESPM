/* SPDX-License-Identifier: MIT */
/* Host tests: espm_buffer.c, espm_persist.c, espm_store.c, espm_certs.c compiled
 * VERBATIM (each #included below) against the fakes in fakes.c. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <dirent.h>
#include <unistd.h>

static int fails, checks;
#define CHECK(c, msg) do { checks++; if (!(c)) { fails++; printf("  FAIL: %s  (%s:%d)\n", msg, __FILE__, __LINE__); } else printf("  ok:   %s\n", msg); } while (0)

#if defined(T_BUFFER)
#include "../../src/espm_buffer.c"
extern void nvs_reset(void);

static int delivered[16], ndel;
static int cb_pushes;
static void cb(uint8_t type, uint64_t ts, const void *p, size_t n, void *ctx)
{
    (void)ts; (void)ctx; (void)n; (void)type;
    delivered[ndel++] = ((const uint8_t *)p)[0];
    if (cb_pushes > 0) { uint8_t b[4] = { (uint8_t)(100 + cb_pushes), 0, 0, 0 }; cb_pushes--; espm_buf_push(1, b, 4); }
}
int main(void)
{
    system("rm -rf root; mkdir -p root/buf");
    espm_buf_init();
    puts("E-2 flush: entries pushed by the callback survive");
    for (uint8_t i = 1; i <= 2; i++) { uint8_t b[4] = { i, 0, 0, 0 }; espm_buf_push(1, b, 4); }
    cb_pushes = 1;
    espm_buf_flush(cb, NULL);
    CHECK(ndel == 2 && delivered[0] == 1 && delivered[1] == 2, "the two queued entries were delivered in order");
    CHECK(espm_buf_pending_count() == 1, "the entry pushed during the callback is still pending");
    ndel = 0; espm_buf_flush(cb, NULL);
    CHECK(ndel == 1 && delivered[0] == 101, "the next flush delivers the entry pushed during the callback");
    CHECK(espm_buf_pending_count() == 0, "nothing pending afterwards");

    puts("E-2 flush on a full ring: the push evicts an entry that was already delivered, not a pending one");
    system("rm -rf root; mkdir -p root/buf"); ndel = 0;
    for (uint8_t i = 1; i <= 4; i++) { uint8_t b[4] = { i, 0, 0, 0 }; espm_buf_push(1, b, 4); }
    cb_pushes = 1;
    espm_buf_flush(cb, NULL);
    CHECK(ndel == 4, "all four delivered");
    ndel = 0; espm_buf_flush(cb, NULL);
    CHECK(ndel == 1 && delivered[0] == 101, "the entry pushed on a full ring is delivered by the next flush");
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
#elif defined(T_PERSIST)
#include "../../src/espm_persist.c"
extern void nvs_reset(void); extern int nvs_has(const char *); extern int nvs_key_count(void);

static char loaded[16][32]; static int nloaded; static int load_core[16]; static uint32_t load_to[16];
espm_err_t espm_registry_load(const espm_load_config_t *c)
{ strcpy(loaded[nloaded], c->name); load_core[nloaded] = c->core_id; load_to[nloaded] = c->timeout_ms; nloaded++; return ESPM_OK; }

static uint8_t blob[64];
int main(void)
{
    memset(blob, 7, sizeof(blob));
    espm_persist_init();

    puts("E-4/W-5 meta keys: two 14-char names with the same 13-char prefix");
    CHECK(espm_persist_save("scanner_wifi_1", blob, 64, 1, 5000) == ESPM_OK, "first save accepted");
    CHECK(espm_persist_save("scanner_wifi_2", blob, 64, 0, 0) != ESPM_OK, "second save refused");
    CHECK(!nvs_has("scanner_wifi_2"), "the refused save left no blob");
    int32_t c = -9; nvs_get_i32(s_nvs, "scanner_wifi__c", &c);
    CHECK(c == 1, "the first module keeps its core_id");
    CHECK(espm_persist_save("scanner_wifi_1", blob, 64, 1, 6000) == ESPM_OK, "re-saving the same name is allowed");
    espm_persist_delete("scanner_wifi_1");
    CHECK(nvs_key_count() == 1, "delete leaves only the index key");  /* index key remains, empty */

    puts("S-4 key shapes: index key, meta shapes, comma");
    nvs_reset(); s_inited = true;
    espm_persist_save("keep", blob, 64, 0, 100);
    CHECK(espm_persist_save("espm_idx", blob, 64, 0, 0) != ESPM_OK, "name espm_idx refused");
    char idx[64]; size_t n = sizeof(idx); nvs_get_str(s_nvs, "espm_idx", idx, &n);
    CHECK(strcmp(idx, "keep") == 0, "the index is intact");
    CHECK(espm_persist_save("keep_c", blob, 64, 0, 0) != ESPM_OK, "name keep_c (meta key of keep) refused");
    CHECK(espm_persist_save("a,b", blob, 64, 0, 0) != ESPM_OK, "name with a comma refused");
    CHECK(espm_persist_delete("espm_idx") != ESPM_OK, "delete espm_idx refused");
    n = sizeof(idx); CHECK(nvs_get_str(s_nvs, "espm_idx", idx, &n) == 0, "the index key still exists");

    puts("W-6 index full: a refused save leaves nothing in NVS");
    nvs_reset(); s_inited = true;
    int saved = 0; char nm[16];
    for (int i = 0; i < 40; i++) { snprintf(nm, sizeof(nm), "mod%02d_______", i); if (espm_persist_save(nm, blob, 64, 0, 1) == ESPM_OK) saved++; else break; }
    int keys = nvs_key_count();
    CHECK(saved > 5 && saved < 40, "the index fills up and refuses a save");
    CHECK(keys == 1 + 3 * saved, "keys = index + (blob, core, timeout) per saved module: no orphan blob");

    puts("autoload still loads a legacy 14-char module with its meta");
    nvs_reset(); s_inited = true;
    nvs_set_blob(s_nvs, "legacy_name_14", blob, 64); nvs_set_i32(s_nvs, "legacy_name_1_c", 1); nvs_set_u32(s_nvs, "legacy_name_1_t", 777);
    nvs_set_str(s_nvs, "espm_idx", "legacy_name_14");
    nloaded = 0; espm_persist_autoload();
    CHECK(nloaded == 1 && load_core[0] == 1 && load_to[0] == 777, "legacy module loaded with its core and timeout");
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
#elif defined(T_STORE)
#include "../../src/espm_store.c"
/* A directory listing that returns names the way the SPIFFS VFS does for a
 * root listing: flat, without the leading '/'. */
static struct dirent fake_ent; static int fake_pos; static const char *const fake_names[] = { "certs/ca", "buf/000001.bin" };
DIR *opendir(const char *p) { (void)p; fake_pos = 0; return (DIR *)&fake_pos; }
struct dirent *readdir(DIR *d) { (void)d; if (fake_pos >= 2) return NULL; strcpy(fake_ent.d_name, fake_names[fake_pos++]); return &fake_ent; }
int closedir(DIR *d) { (void)d; return 0; }
extern int format_calls;
int main(void)
{
    system("rm -rf root; mkdir -p root/certs root/buf");
    s_mounted = true;
    FILE *f = fopen("root/certs/ca", "wb"); for (int i = 0; i < 100; i++) fputc('K', f); fclose(f);
    f = fopen("root/buf/000001.bin", "wb"); for (int i = 0; i < 100; i++) fputc('K', f); fclose(f);
    puts("E-8 wipe overwrites the files the listing names");
    CHECK(espm_store_wipe() == ESPM_OK && format_calls == 1, "wipe ran and formatted");
    int left = 0;
    const char *paths[] = { "root/certs/ca", "root/buf/000001.bin" };
    for (int p = 0; p < 2; p++) { f = fopen(paths[p], "rb"); int k = 0, ch; while ((ch = fgetc(f)) != EOF) k += (ch == 'K'); fclose(f); left += k; }
    CHECK(left < 10, "no original byte survives in either file (random overwrite happened)");
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
#elif defined(T_CERTS)
#include "../../src/espm_certs.c"
extern int hkdf_calls, hkdf_fail_on;
int main(void)
{
    system("rm -rf root; mkdir -p root/certs");
    uint8_t mk[32] = {1};
    puts("Z-9 a cert named x.k is the key file of x");
    CHECK(espm_certs_init(mk, 32) == ESPM_OK, "init");
    CHECK(espm_certs_write_key("x", "secretsecret", 12) == ESPM_OK, "key x written");
    CHECK(espm_certs_write("x.k", "pub", 3) != ESPM_OK, "cert x.k refused");
    CHECK(espm_certs_delete("x.k") != ESPM_OK, "delete x.k refused");
    uint8_t out[64]; size_t l = sizeof(out);
    CHECK(espm_certs_read_key("x", out, &l) == ESPM_OK && l == 12, "key x still reads back");
    l = sizeof(out); CHECK(espm_certs_read("x.k", out, &l) != ESPM_OK, "key file not readable as a cert");

    puts("S-5 deinit zeroizes the derived keys");
    CHECK(s_wrap_key[0] == 0x5A && s_mac_key[0] == 0x5A, "keys are live before deinit");
    espm_certs_deinit();
    int z = 1; for (int i = 0; i < 32; i++) if (s_wrap_key[i] || s_mac_key[i]) z = 0;
    CHECK(z, "both keys are zero after deinit");
    CHECK(espm_certs_write_key("y", "k", 1) != ESPM_OK, "key operations refused after deinit");

    puts("Z-10 failed re-init leaves no usable key");
    espm_certs_init(mk, 32);
    hkdf_calls = 0; hkdf_fail_on = 2;
    CHECK(espm_certs_init(mk, 32) != ESPM_OK, "re-init fails on the MAC derivation");
    z = 1; for (int i = 0; i < 32; i++) if (s_wrap_key[i] || s_mac_key[i]) z = 0;
    CHECK(z, "wrap and mac keys zero after the failure");
    CHECK(!s_key_ready, "key_ready cleared");
    CHECK(espm_certs_write_key("y", "k", 1) != ESPM_OK, "write_key refused, not encrypted with a zero key");
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
#endif
