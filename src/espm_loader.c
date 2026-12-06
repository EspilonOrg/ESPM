/* SPDX-License-Identifier: MIT */
/*
 * ESPM - ELF Loader
 *
 * Loads relocatable ELF (.o) into IRAM (code) and DRAM (data),
 * applies relocations via espm_reloc_apply(), resolves symbols,
 * and returns an executable module handle.
 *
 * Module compilation requirements:
 *   -mlongcalls              (indirect calls via literal pool)
 *   -mtext-section-literals  (literals in .text, no separate .literal)
 *   -fno-common              (no common symbols)
 */
#include "espm_module.h"
#include "espm_loader.h"
#include "espm_validate.h"
#include "espm_reloc.h"
#include "espm_layout.h"

#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#if CONFIG_IDF_TARGET_ESP32S3
#include "esp32s3/rom/cache.h"
#include "soc/soc.h"
#endif

static const char *TAG = "espm";

/* ── Helpers ─────────────────────────────────────────────── */

static inline const void *elf_ptr(const void *elf, size_t elf_size,
                                  size_t offset, size_t len)
{
    /* offset + len wraps in 32 bits: compare the other way round. */
    if (offset > elf_size || len > elf_size - offset) return NULL;
    return (const uint8_t *)elf + offset;
}

static const Elf32_Shdr *get_shdr(const void *elf, size_t elf_size,
                                  const Elf32_Ehdr *eh, int idx)
{
    if (idx < 0 || idx >= eh->e_shnum) return NULL;
    /* idx and e_shentsize are both under 2^16, so the product fits; the sum
     * with e_shoff may not, so test it before making it. */
    size_t rel = (size_t)idx * eh->e_shentsize;
    if (eh->e_shoff > elf_size || rel > elf_size - eh->e_shoff) return NULL;
    return elf_ptr(elf, elf_size, eh->e_shoff + rel, sizeof(Elf32_Shdr));
}

/* True if [p, p+len) lies wholly inside the block [blk, blk+blk_len) that was
 * actually allocated. A NULL block holds nothing. */
static bool in_block(const uint8_t *p, size_t len, const void *blk, size_t blk_len)
{
    if (!blk || !p || (uintptr_t)p < (uintptr_t)blk) return false;
    size_t off = (size_t)((uintptr_t)p - (uintptr_t)blk);
    return off <= blk_len && len <= blk_len - off;
}

/* Bytes a relocation reads or writes at r_offset: the target section must hold
 * at least this many from there. The numbers are per architecture - the type
 * values of the two ELF machines overlap. A type that patches nothing needs only
 * its own offset to lie inside the section. */
static uint32_t reloc_min_size(int rtype)
{
#if CONFIG_IDF_TARGET_ARCH_RISCV
    switch (rtype) {
    case R_RISCV_CALL:
    case R_RISCV_CALL_PLT:      return 8u;  /* AUIPC + JALR */
    case R_RISCV_RVC_BRANCH:
    case R_RISCV_RVC_JUMP:      return 2u;  /* 16-bit instruction */
    case R_RISCV_RELAX:
    case R_RISCV_NONE:          return 1u;  /* nothing is written */
    default:                    return 4u;
    }
#else
    switch (rtype) {
    case R_XTENSA_SLOT0_OP:     /* 2- or 3-byte instruction, left as the assembler wrote it */
    case R_XTENSA_ASM_EXPAND:
    case R_XTENSA_NONE:         return 1u;  /* nothing is written */
    default:                    return 4u;
    }
#endif
}

static const char *get_sh_name(const void *elf, size_t elf_size,
                               const Elf32_Ehdr *eh, const Elf32_Shdr *sh)
{
    const Elf32_Shdr *shstr = get_shdr(elf, elf_size, eh, eh->e_shstrndx);
    if (!shstr || shstr->sh_type != SHT_STRTAB) return "";
    const char *base = elf_ptr(elf, elf_size, shstr->sh_offset, shstr->sh_size);
    if (!base || sh->sh_name >= shstr->sh_size) return "";
    /* espm_validate() guarantees a final NUL; this pointer goes to strcmp()
     * and the log, so do not take that on trust. */
    if (!memchr(base + sh->sh_name, 0, shstr->sh_size - sh->sh_name)) return "";
    return base + sh->sh_name;
}

/*
 * Word-aligned copy to IRAM.
 * ESP32 Xtensa LX6 IRAM only supports 32-bit aligned access.
 * Standard memcpy uses byte copies which causes LoadStoreError.
 */
static void iram_cpy(void *dst, const void *src, size_t len)
{
    uint32_t *d = (uint32_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;

    /* Full 32-bit words */
    for (i = 0; i + 4 <= len; i += 4) {
        uint32_t w;
        memcpy(&w, s + i, 4);
        d[i / 4] = w;
    }

    /* Remaining 1-3 bytes (pad with zeros) */
    if (i < len) {
        uint32_t w = 0;
        memcpy(&w, s + i, len - i);
        d[i / 4] = w;
    }
}

/* Word-aligned zero for IRAM - same constraint as iram_cpy */
static void iram_zero(void *dst, size_t len)
{
    uint32_t *d = (uint32_t *)dst;
    size_t words = len / 4;
    for (size_t i = 0; i < words; i++) d[i] = 0;
    if (len & 3) d[words] = 0;
}

/* Sync instruction cache after writing code to IRAM */
static inline void sync_icache(void)
{
#if CONFIG_IDF_TARGET_ARCH_RISCV
    __asm__ volatile ("fence.i" ::: "memory");
#else
    __asm__ volatile ("dsync" ::: "memory");
    __asm__ volatile ("isync" ::: "memory");
#endif
}

/* ── Loader ──────────────────────────────────────────────── */

espm_err_t espm_load(const void *elf_data, size_t elf_size,
                     espm_resolver_fn resolver,
                     espm_module_t *mod)
{
    memset(mod, 0, sizeof(*mod));

    /* ── 1. Validate ELF ─────────────────────────────────── */
    espm_err_t err = espm_validate(elf_data, elf_size);
    if (err != ESPM_OK) return err;

    const Elf32_Ehdr *eh = (const Elf32_Ehdr *)elf_data;

    /* ── 2. Scan sections - compute memory requirements ──── */
    void *sec_base[ESPM_MAX_SECTIONS];
    memset(sec_base, 0, sizeof(sec_base));

    int symtab_idx = -1;
    espm_layout_t lay = { 0, 0 };

    for (int i = 0; i < eh->e_shnum; i++) {
        const Elf32_Shdr *sh = get_shdr(elf_data, elf_size, eh, i);
        if (!sh) return ESPM_ERR_INVALID;

        if (sh->sh_type == SHT_SYMTAB) symtab_idx = i;

        /* Which sections are loaded, where, and how big the two blocks must
         * be is decided by ONE function (espm_layout.h). espm_validate() and
         * step 4 below ask it too, so whether a section is counted here and
         * whether it is copied there cannot disagree. Every size, alignment
         * and running sum is bounded against the limits; NOBITS included. */
        size_t off;
        int where = espm_layout_place(&lay, sh, &off);
        if (where < 0) {
            ESP_LOGE(TAG, "Section [%d] cannot be loaded: %s", i, espm_layout_why(where));
            return ESPM_ERR_INVALID;
        }
        if (where == ESPM_PLACE_NONE) continue;

        const char *name = get_sh_name(elf_data, elf_size, eh, sh);

        /*
         * Xtensa-only: reject modules with separate .literal sections.
         *
         * With -mtext-section-literals, literals are embedded in .text
         * (reaching symbols via R_XTENSA_32, which we patch).
         * Without that flag, the compiler emits stand-alone ".literal" or
         * ".literal.func" sections - calls then use R_XTENSA_SLOT0_OP with
         * a direct offset that we cannot patch, silently jumping to the
         * wrong address.
         *
         * Presence of any ".literal" section is a reliable build-flag
         * violation: reject the module immediately with a clear message.
         */
        if (eh->e_machine == EM_XTENSA) {
            if (strcmp(name, ".literal") == 0 ||
                strncmp(name, ".literal.", 9) == 0) {
                /* Allow zero-size .literal sections - the compiler emits
                 * an empty one even with -mtext-section-literals. Only
                 * non-empty .literal sections indicate a missing flag. */
                if (sh->sh_size > 0) {
                    ESP_LOGE(TAG,
                        "Module rejected: non-empty Xtensa literal section '%s' (%"PRIu32" bytes).\n"
                        "Recompile with: -mlongcalls -mtext-section-literals",
                        name, sh->sh_size);
                    return ESPM_ERR_RELOC;
                }
            }
        }

        ESP_LOGD(TAG, "  [%d] %-20s %s  %" PRIu32 " bytes",
                 i, name, where == ESPM_PLACE_CODE ? "IRAM" : "DRAM", sh->sh_size);
    }

    if (symtab_idx < 0) {
        ESP_LOGE(TAG, "No symbol table");
        return ESPM_ERR_INVALID;
    }

    /* IRAM is rounded up to 4 bytes for safe 32-bit word writes */
    size_t iram_need = espm_layout_code_size(&lay);
    size_t dram_need = lay.data;

    ESP_LOGI(TAG, "Memory: IRAM=%u DRAM=%u",
             (unsigned)iram_need, (unsigned)dram_need);

    /* ── 3. Allocate IRAM and DRAM ───────────────────────── */
    void *iram = NULL;
    void *dram = NULL;

    if (iram_need > 0) {
        /* Try EXEC first (IRAM on most chips) */
        iram = heap_caps_malloc(iram_need, MALLOC_CAP_EXEC);

#if CONFIG_IDF_TARGET_ESP32S3
        /* Only the S3 can execute from PSRAM (through the instruction-bus
         * alias handled below). On the other chips a block in PSRAM is data
         * only: the load would succeed and the first jump into it would fault,
         * so they refuse here instead. */
        if (!iram) {
            iram = heap_caps_malloc(iram_need, MALLOC_CAP_SPIRAM);
        }
#endif

        if (!iram) {
            /* Quantified refusal: a module needs one CONTIGUOUS run, so report
             * the largest block per capability, not just total free - that is
             * the number that explains the failure and that a preflight checks
             * against before ever sending the module over the wire. */
            ESP_LOGE(TAG,
                "IRAM alloc failed: need %u B contiguous; largest EXEC=%u B, largest SPIRAM=%u B",
                (unsigned)iram_need,
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_EXEC),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
            return ESPM_ERR_ALLOC;
        }

        /* heap_caps_malloc() does not clear memory. Code is copied over the
         * block, but a SHT_NOBITS section flagged executable is not copied: it
         * would keep whatever the heap held before, as executable bytes. The
         * data block is cleared below; clear this one the same way. */
        iram_zero(iram, iram_need);
    }

    /* On S3, PSRAM code must be fetched via the instruction-bus alias.
     * Data bus: 0x3C000000, instruction bus: +0x06000000 = 0x42000000.
     * When iram is in PSRAM, all symbol addresses for text sections must
     * use the alias so the literal pool encodes executable addresses. */
#if CONFIG_IDF_TARGET_ESP32S3
    uint32_t iram_alias_offset =
        ((uintptr_t)iram >= SOC_EXTRAM_DATA_LOW &&
         (uintptr_t)iram <  SOC_EXTRAM_DATA_HIGH) ? 0x06000000u : 0u;
    if (iram_alias_offset)
        ESP_LOGI(TAG, "PSRAM alloc: applying alias offset +0x%06" PRIx32, iram_alias_offset);
#else
    const uint32_t iram_alias_offset = 0u;
#endif
    if (dram_need > 0) {
        dram = heap_caps_malloc(dram_need, MALLOC_CAP_8BIT);
        if (!dram) {
            ESP_LOGE(TAG,
                "DRAM alloc failed: need %u B contiguous; largest 8BIT=%u B",
                (unsigned)dram_need,
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            heap_caps_free(iram);
            return ESPM_ERR_ALLOC;
        }
        memset(dram, 0, dram_need);     /* zero BSS + padding */
    }

    /* ── 4. Copy sections to target memory ───────────────── */
    /* Same function, same inputs as step 2: the same answers. The offsets it
     * returns were counted into the blocks allocated above. */
    espm_layout_t pl = { 0, 0 };

    for (int i = 0; i < eh->e_shnum; i++) {
        const Elf32_Shdr *sh = get_shdr(elf_data, elf_size, eh, i);
        if (!sh) goto fail;

        size_t off;
        int where = espm_layout_place(&pl, sh, &off);
        if (where < 0) goto fail;            /* cannot happen after step 2; never place on a doubt */
        if (where == ESPM_PLACE_NONE) continue;

        uint8_t *blk     = (uint8_t *)(where == ESPM_PLACE_CODE ? iram : dram);
        size_t   blk_len = where == ESPM_PLACE_CODE ? iram_need : dram_need;

        if (!blk) {
            /* No block of this class was allocated. That is only consistent
             * with sections that hold nothing: never make a pointer from a
             * NULL base, and never copy to one. */
            if (sh->sh_size > 0) goto fail;
            continue;                        /* sec_base[i] stays NULL: not addressable */
        }
        if (off > blk_len || sh->sh_size > blk_len - off) goto fail;

        sec_base[i] = blk + off;
        if (sh->sh_type == SHT_NOBITS || sh->sh_size == 0) continue;   /* .bss is zeroed already */

        const void *src = elf_ptr(elf_data, elf_size, sh->sh_offset, sh->sh_size);
        if (!src) goto fail;
        if (where == ESPM_PLACE_CODE) iram_cpy(sec_base[i], src, sh->sh_size);
        else                          memcpy(sec_base[i], src, sh->sh_size);
    }

    /* ── 5. Build symbol address table ───────────────────── */
    const Elf32_Shdr *sym_sh = get_shdr(elf_data, elf_size, eh, symtab_idx);
    if (!sym_sh) goto fail;

    const Elf32_Shdr *str_sh = get_shdr(elf_data, elf_size, eh, sym_sh->sh_link);
    if (!str_sh) goto fail;

    const char *strtab = elf_ptr(elf_data, elf_size,
                                 str_sh->sh_offset, str_sh->sh_size);
    if (!strtab) goto fail;

    if (sym_sh->sh_entsize != sizeof(Elf32_Sym)) {
        ESP_LOGE(TAG, "unexpected symtab entsize %" PRIu32 " (expected %u)",
                 sym_sh->sh_entsize, (unsigned)sizeof(Elf32_Sym));
        goto fail;
    }
    int nsyms = (int)(sym_sh->sh_size / sizeof(Elf32_Sym));
    const Elf32_Sym *syms = elf_ptr(elf_data, elf_size,
                                    sym_sh->sh_offset, sym_sh->sh_size);
    if (!syms) goto fail;

    uint32_t *sym_addr = calloc(nsyms, sizeof(uint32_t));
    if (!sym_addr) goto fail;

    void *entry = NULL;
    uint32_t required_api = 0;   /* 0 = module did not declare one */

    for (int i = 0; i < nsyms; i++) {
        const Elf32_Sym *s = &syms[i];
        const char *name = (s->st_name < str_sh->sh_size)
                           ? strtab + s->st_name : "";

        if (s->st_shndx == SHN_UNDEF) {
            if (i == 0) continue;   /* null symbol */

            void *resolved = resolver ? resolver(name) : NULL;
            if (resolved) {
                sym_addr[i] = (uint32_t)(uintptr_t)resolved;
                ESP_LOGD(TAG, "  Resolved: %s -> %p", name, resolved);
            } else if (ELF32_ST_BIND(s->st_info) == STB_WEAK) {
                sym_addr[i] = 0;
            } else {
                ESP_LOGE(TAG, "Unresolved symbol: %s", name);
                free(sym_addr);
                goto fail;
            }
        } else if (s->st_shndx == SHN_ABS) {
            sym_addr[i] = s->st_value;
        } else if (s->st_shndx >= eh->e_shnum || s->st_shndx >= ESPM_MAX_SECTIONS) {
            /* SHN_COMMON (a module built without -fno-common), SHN_XINDEX, the
             * processor and OS ranges, or an index past the section table:
             * none of these has an address here. They used to fall through
             * every branch and resolve to 0, so the module loaded and then
             * read and wrote 0 + addend at run time. Local symbols included. */
            ESP_LOGE(TAG, "symbol '%s' has unsupported section index 0x%x",
                     name, (unsigned)s->st_shndx);
            free(sym_addr);
            goto fail;
        } else {
            if (!sec_base[s->st_shndx]) {
                /* Non-allocatable section - only valid for LOCAL symbols */
                if (ELF32_ST_BIND(s->st_info) != STB_LOCAL) {
                    ESP_LOGE(TAG, "GLOBAL symbol '%s' in non-allocatable sect[%u]",
                             name, (unsigned)s->st_shndx);
                    free(sym_addr);
                    goto fail;
                }
                sym_addr[i] = 0;
            } else {
                uint32_t base = (uint32_t)(uintptr_t)sec_base[s->st_shndx];

                /* Text sections on PSRAM must use the instruction-bus alias so
                 * the literal pool encodes executable addresses (0x42...). */
                uintptr_t sec_ptr = (uintptr_t)sec_base[s->st_shndx];
                uintptr_t iram_ptr = (uintptr_t)iram;
                if (iram_alias_offset &&
                    sec_ptr >= iram_ptr && sec_ptr < iram_ptr + iram_need) {
                    base += iram_alias_offset;
                }

                /* The section's header size is what was allocated for it (one
                 * layout function sized it). A symbol past its end - one past
                 * is the usual end-of-section label and stays legal - names
                 * memory that belongs to something else. */
                const Elf32_Shdr *ssh = get_shdr(elf_data, elf_size, eh, s->st_shndx);
                if (!ssh || s->st_value > ssh->sh_size) {
                    ESP_LOGE(TAG, "symbol '%s' lies outside sect[%u] (+0x%" PRIx32
                             ", size 0x%" PRIx32 ")", name, (unsigned)s->st_shndx,
                             s->st_value, ssh ? ssh->sh_size : 0);
                    free(sym_addr);
                    goto fail;
                }

                sym_addr[i] = base + s->st_value;

                if (ELF32_ST_BIND(s->st_info) >= STB_GLOBAL &&
                    strcmp(name, "module_entry") == 0) {
                    /* The entry is jumped to, so it must be an instruction:
                     * inside an executable section, strictly before its end. */
                    if (!(ssh->sh_flags & SHF_EXECINSTR) || s->st_value >= ssh->sh_size) {
                        ESP_LOGE(TAG, "module_entry is not inside an executable section"
                                 " (sect[%u]+0x%" PRIx32 ")", (unsigned)s->st_shndx, s->st_value);
                        free(sym_addr);
                        goto fail;
                    }
                    entry = (void *)(uintptr_t)sym_addr[i];
                    ESP_LOGI(TAG, "Entry: module_entry @ %p", entry);
                }

                /* Optional: a module may declare the syscall table version it
                 * was built against. The table only ever grows, so an older
                 * module runs fine on newer firmware - the dangerous direction
                 * is a module built against entries this firmware does not
                 * implement, which would call past the end of what was filled
                 * in and jump into nothing. Refuse that at load time rather
                 * than at the first call. */
                if (ELF32_ST_BIND(s->st_info) >= STB_GLOBAL &&
                    strcmp(name, "espm_required_api") == 0 &&
                    s->st_size >= sizeof(uint32_t)) {
                    /* st_value comes from the ELF: the 4 bytes must lie wholly
                     * inside the symbol's own section. The value is read from
                     * the ELF image, where a constant lives (it has no
                     * relocation), not from the loaded copy: that copy may be
                     * in executable memory, which takes aligned 32-bit
                     * accesses only, or in PSRAM behind another bus. */
                    if (ssh->sh_size - s->st_value < sizeof(uint32_t)) {   /* st_value <= sh_size: checked above */
                        ESP_LOGE(TAG, "espm_required_api lies outside sect[%u] (+0x%" PRIx32 ")",
                                 (unsigned)s->st_shndx, s->st_value);
                        free(sym_addr);
                        goto fail;
                    }
                    if (ssh->sh_type == SHT_NOBITS) {
                        required_api = 0;       /* .bss reads as zero: none declared */
                    } else {
                        const void *p = elf_ptr(elf_data, elf_size,
                                                ssh->sh_offset + s->st_value,
                                                sizeof(uint32_t));
                        if (!p) { free(sym_addr); goto fail; }
                        memcpy(&required_api, p, sizeof(required_api));
                    }
                }
            }
        }
    }

    if (required_api > ESPM_API_VERSION) {
        ESP_LOGE(TAG, "module needs syscall table v%u, this firmware provides v%u",
                 (unsigned)required_api, (unsigned)ESPM_API_VERSION);
        free(sym_addr);
        goto fail;
    }

    if (!entry) {
        ESP_LOGE(TAG, "No module_entry symbol found");
        free(sym_addr);
        goto fail;
    }

    /* ── 6. Apply relocations ────────────────────────────── */
    int reloc_count = 0;

    for (int i = 0; i < eh->e_shnum; i++) {
        const Elf32_Shdr *rsh = get_shdr(elf_data, elf_size, eh, i);
        if (!rsh) { free(sym_addr); goto fail; }
        if (rsh->sh_type != SHT_RELA && rsh->sh_type != SHT_REL) continue;

        uint32_t target_sec = rsh->sh_info;
        if (target_sec >= ESPM_MAX_SECTIONS || !sec_base[target_sec]) continue;

        /* The relocation engines implement RELA only (the addend is in the
         * entry). A REL section aimed at a loaded section used to be skipped
         * without a word: the module loaded with its relocations undone. */
        if (rsh->sh_type == SHT_REL) {
            ESP_LOGE(TAG, "REL relocations are not supported (section [%d] -> sect[%u]); build for RELA",
                     i, (unsigned)target_sec);
            free(sym_addr);
            goto fail;
        }

        int nrels = rsh->sh_size / sizeof(Elf32_Rela);
        const Elf32_Rela *rels = elf_ptr(elf_data, elf_size,
                                         rsh->sh_offset, rsh->sh_size);
        if (!rels) {
            /* validate bounded every non-NOBITS section, so this is not
             * reachable; if it ever is, a section of relocations must not be
             * skipped in silence. */
            ESP_LOGE(TAG, "relocation section [%d] lies outside the image", i);
            free(sym_addr);
            goto fail;
        }

        for (int j = 0; j < nrels; j++) {
            const Elf32_Rela *r = &rels[j];
            int rtype = ELF32_R_TYPE(r->r_info);
            int rsym  = ELF32_R_SYM(r->r_info);

            /* bound rsym against symbol table */
            if (rsym < 0 || rsym >= nsyms) {
                ESP_LOGE(TAG, "reloc sym %d OOB [0,%d) at sect[%u]+0x%" PRIx32,
                         rsym, nsyms, (unsigned)target_sec, r->r_offset);
                free(sym_addr);
                goto fail;
            }

            /* bound r_offset within the target section, by the number of
             * bytes the relocation reads or writes (reloc_min_size).
             * The bound is the size the header ANNOUNCES. It only means
             * something if that is what was ALLOCATED: the target section must
             * lie wholly inside the block the loader actually obtained (sizes
             * and block come from the same layout function, but a bound that
             * is checked against the block does not depend on that staying
             * true). */
            const Elf32_Shdr *tsh = get_shdr(elf_data, elf_size, eh, target_sec);
            uint32_t min_sz = reloc_min_size(rtype);
            const uint8_t *tbase = (const uint8_t *)sec_base[target_sec];
            if (!tsh ||
                !(in_block(tbase, tsh->sh_size, iram, iram_need) ||
                  in_block(tbase, tsh->sh_size, dram, dram_need)) ||
                r->r_offset > tsh->sh_size ||
                tsh->sh_size - r->r_offset < min_sz) {
                ESP_LOGE(TAG, "reloc offset 0x%" PRIx32 " OOB sect[%u] size=%" PRIu32,
                         r->r_offset, (unsigned)target_sec, tsh ? tsh->sh_size : 0);
                free(sym_addr);
                goto fail;
            }

#if !CONFIG_IDF_TARGET_ARCH_RISCV
            /* The Xtensa engine leaves a SLOT0_OP operand untouched: that is
             * only right when the operand is PC-relative inside the section
             * that holds it. A target in another section (or undefined) would
             * be called through an immediate of 0. */
            if (rtype == R_XTENSA_SLOT0_OP &&
                syms[rsym].st_shndx != target_sec) {
                ESP_LOGE(TAG, "R_XTENSA_SLOT0_OP at sect[%u]+0x%" PRIx32
                         " targets another section (build with -mlongcalls)",
                         (unsigned)target_sec, r->r_offset);
                free(sym_addr);
                goto fail;
            }
#endif

            void *target = (uint8_t *)sec_base[target_sec] + r->r_offset;

            int rc = espm_reloc_apply(target, rtype, sym_addr[rsym],
                                      r->r_addend);
            if (rc < 0) {
                ESP_LOGE(TAG,
                    "Reloc failed: type=%d sect[%u]+0x%" PRIx32
                    " sym=0x%08" PRIx32 " addend=%" PRId32
                    " (unknown type or offset out of range)",
                    rtype, (unsigned)target_sec, r->r_offset,
                    sym_addr[rsym], (int32_t)r->r_addend);
                free(sym_addr);
                goto fail;
            }

            /* Count non-skip relocations */
            if (rtype != R_XTENSA_NONE && rtype != R_RISCV_NONE)
                reloc_count++;
        }
    }

    free(sym_addr);

    ESP_LOGI(TAG, "Applied %d relocations", reloc_count);

    /* ── 7. Sync instruction cache ───────────────────────── */
    sync_icache();

#if CONFIG_IDF_TARGET_ESP32S3
    /* Code in PSRAM was written via the data bus (D-cache).  The instruction
     * bus fetches from physical PSRAM through a separate I-cache.  Flush
     * D-cache to PSRAM, then invalidate I-cache so the CPU fetches fresh code.
     * Only needed when the allocation fell back to SPIRAM (alias offset set). */
    if (iram_alias_offset) {
        Cache_WriteBack_All();
        Cache_Invalidate_ICache_All();
    }
#endif

    /* ── 8. Fill module handle ───────────────────────────── */
    mod->text      = iram;
    mod->data      = dram;
    mod->text_size = iram_need;
    mod->data_size = dram_need;
    mod->entry     = entry;

    ESP_LOGI(TAG, "Module loaded: text=%p[%u] data=%p[%u] entry=%p",
             iram, (unsigned)iram_need, dram, (unsigned)dram_need, entry);
    return ESPM_OK;

fail:
    if (iram) { iram_zero(iram, iram_need); heap_caps_free(iram); }
    if (dram) { memset(dram, 0, dram_need); heap_caps_free(dram); }
    return ESPM_ERR_RELOC;
}

void espm_unload(espm_module_t *mod)
{
    if (mod->text) {
        iram_zero(mod->text, mod->text_size);
        heap_caps_free(mod->text);
        mod->text = NULL;
    }
    if (mod->data) {
        memset(mod->data, 0, mod->data_size);
        heap_caps_free(mod->data);
        mod->data = NULL;
    }
    mod->entry     = NULL;
    mod->text_size = 0;
    mod->data_size = 0;
}
