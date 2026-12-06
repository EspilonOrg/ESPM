/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Hardened ELF Validation
 */
#include "espm_validate.h"
#include "espm_layout.h"
#include <inttypes.h>
#include "esp_log.h"

static const char *TAG = "espm";

/* sizeof(Elf32_Rel): espm_types.h defines Elf32_Rela only. */
#define ESPM_ELF32_REL_SIZE 8u

/* A string table the loader hands to strcmp() and the log: the right type,
 * not empty, wholly inside the image, NUL-terminated. */
static bool check_strtab(const uint8_t *base, size_t elf_size, const Elf32_Shdr *sh,
                         const char *what)
{
    if (sh->sh_type != SHT_STRTAB) {
        ESP_LOGE(TAG, "%s is not a STRTAB (type %" PRIu32 ")", what, sh->sh_type);
        return false;
    }
    if (sh->sh_size == 0) {
        ESP_LOGE(TAG, "%s is empty", what);
        return false;
    }
    if (sh->sh_offset > elf_size || sh->sh_size > elf_size - sh->sh_offset) {
        ESP_LOGE(TAG, "%s out of bounds", what);
        return false;
    }
    if (base[sh->sh_offset + sh->sh_size - 1] != '\0') {
        ESP_LOGE(TAG, "%s not NUL-terminated", what);
        return false;
    }
    return true;
}

/* Say why a section cannot be loaded. Keeps the "Code too large" /
 * "Data too large" wording operators and tests already know. */
static void log_unloadable(int i, const Elf32_Shdr *sh, int why)
{
    if (why == ESPM_PLACE_TOO_BIG) {
        ESP_LOGE(TAG, "%s too large: section [%d] size=0x%" PRIx32 " does not fit under the limit",
                 (sh->sh_flags & SHF_EXECINSTR) ? "Code" : "Data", i, sh->sh_size);
    } else {
        ESP_LOGE(TAG, "Section [%d] cannot be loaded: %s (type=0x%" PRIx32 " flags=0x%" PRIx32
                 " align=0x%" PRIx32 ")", i, espm_layout_why(why),
                 sh->sh_type, sh->sh_flags, sh->sh_addralign);
    }
}

espm_err_t espm_validate(const void *elf_data, size_t elf_size)
{
    /* ── Total size check ────────────────────────────────── */
    if (elf_size > ESPM_MAX_TOTAL_SIZE) {
        ESP_LOGE(TAG, "ELF too large: %u > %u",
                 (unsigned)elf_size, (unsigned)ESPM_MAX_TOTAL_SIZE);
        return ESPM_ERR_INVALID;
    }

    if (elf_size < sizeof(Elf32_Ehdr)) {
        ESP_LOGE(TAG, "Too small for ELF header");
        return ESPM_ERR_INVALID;
    }

    const Elf32_Ehdr *eh = (const Elf32_Ehdr *)elf_data;

    /* ── Magic ───────────────────────────────────────────── */
    if (eh->e_ident[0] != ELFMAG0 || eh->e_ident[1] != ELFMAG1 ||
        eh->e_ident[2] != ELFMAG2 || eh->e_ident[3] != ELFMAG3) {
        ESP_LOGE(TAG, "Bad ELF magic");
        return ESPM_ERR_INVALID;
    }

    /* ── Class (32-bit) ──────────────────────────────────── */
    if (eh->e_ident[4] != ELFCLASS32) {
        ESP_LOGE(TAG, "Not ELF32 (class=%" PRIu8 ")", eh->e_ident[4]);
        return ESPM_ERR_INVALID;
    }

    /* ── Endianness (little-endian) ──────────────────────── */
    if (eh->e_ident[5] != ELFDATA2LSB) {
        ESP_LOGE(TAG, "Not little-endian (data=%" PRIu8 ")", eh->e_ident[5]);
        return ESPM_ERR_INVALID;
    }

    /* ── Type (relocatable) ──────────────────────────────── */
    if (eh->e_type != ET_REL) {
        ESP_LOGE(TAG, "Not relocatable (type=%" PRIu16 ")", eh->e_type);
        return ESPM_ERR_INVALID;
    }

    /* ── Machine ─────────────────────────────────────────── */
#if CONFIG_IDF_TARGET_ARCH_RISCV
    if (eh->e_machine != EM_RISCV) {
        ESP_LOGE(TAG, "Not RISC-V ELF (machine=%" PRIu16 ")", eh->e_machine);
        return ESPM_ERR_INVALID;
    }
#else
    if (eh->e_machine != EM_XTENSA) {
        ESP_LOGE(TAG, "Not Xtensa ELF (machine=%" PRIu16 ")", eh->e_machine);
        return ESPM_ERR_INVALID;
    }
#endif

    /* ── Section count ───────────────────────────────────── */
    if (eh->e_shnum > ESPM_MAX_SECTIONS) {
        ESP_LOGE(TAG, "Too many sections (%" PRIu16 " > %d)",
                 eh->e_shnum, ESPM_MAX_SECTIONS);
        return ESPM_ERR_INVALID;
    }

    /* ── Section header entry size and alignment ────────────*/
    /* Exactly one Elf32_Shdr per entry: no toolchain pads them, and an
     * arbitrary stride puts headers at unaligned addresses. */
    if (eh->e_shentsize != sizeof(Elf32_Shdr)) {
        ESP_LOGE(TAG, "Section header entry size %" PRIu16 " (expected %u)",
                 eh->e_shentsize, (unsigned)sizeof(Elf32_Shdr));
        return ESPM_ERR_INVALID;
    }
    /* The headers are read as 32-bit structures: on the cores this runs on a
     * load at an odd address is a fault, not a parse error. */
    if (eh->e_shoff & 3u) {
        ESP_LOGE(TAG, "Section header table misaligned (e_shoff=0x%" PRIx32 ")", eh->e_shoff);
        return ESPM_ERR_INVALID;
    }

    /* ── Section header table bounds ─────────────────────── */
    /* Check multiplication overflow before bounds test.
     * e_shnum <= ESPM_MAX_SECTIONS (32) so product fits in uint32_t,
     * but guard explicitly for future limit changes. */
    if (eh->e_shnum > 0 &&
        eh->e_shentsize > (elf_size / eh->e_shnum)) {
        ESP_LOGE(TAG, "Section header table size overflow");
        return ESPM_ERR_INVALID;
    }
    if (eh->e_shoff > elf_size ||
        (size_t)eh->e_shnum * eh->e_shentsize > elf_size - eh->e_shoff) {
        ESP_LOGE(TAG, "Section header table out of bounds");
        return ESPM_ERR_INVALID;
    }

    /* ── Per-section validation + layout ─────────────────── */
    const uint8_t *base = (const uint8_t *)elf_data;
    espm_layout_t lay = { 0, 0 };
    bool found_symtab = false;
    int strtab_link = -1;

    for (int i = 0; i < eh->e_shnum; i++) {
        const Elf32_Shdr *sh = (const Elf32_Shdr *)
            (base + eh->e_shoff + (size_t)i * eh->e_shentsize);

        /* Bounds check: offset + size must fit within ELF */
        if (sh->sh_type != SHT_NOBITS && sh->sh_size > 0) {
            if (sh->sh_offset > elf_size ||
                sh->sh_size > elf_size - sh->sh_offset) {
                ESP_LOGE(TAG, "Section [%d] out of bounds: offset=0x%" PRIx32
                         " size=0x%" PRIx32, i, sh->sh_offset, sh->sh_size);
                return ESPM_ERR_INVALID;
            }
        }

        /* Tables the loader reads as arrays of structures: the exact entry
         * size, whole entries only, and 4-aligned (a 32-bit load at an odd
         * address faults). */
        if (sh->sh_type == SHT_SYMTAB || sh->sh_type == SHT_RELA || sh->sh_type == SHT_REL) {
            uint32_t want = sh->sh_type == SHT_SYMTAB ? (uint32_t)sizeof(Elf32_Sym)
                          : sh->sh_type == SHT_RELA   ? (uint32_t)sizeof(Elf32_Rela)
                          :                             ESPM_ELF32_REL_SIZE;
            if (sh->sh_entsize != want || sh->sh_size % want != 0 ||
                (sh->sh_size > 0 && (sh->sh_offset & 3u))) {
                ESP_LOGE(TAG, "Section [%d] (type %" PRIu32 "): bad table, entsize=%" PRIu32
                         " (expected %" PRIu32 ") size=0x%" PRIx32 " offset=0x%" PRIx32,
                         i, sh->sh_type, sh->sh_entsize, want, sh->sh_size, sh->sh_offset);
                return ESPM_ERR_INVALID;
            }
        }

        if (sh->sh_type == SHT_SYMTAB) {
            found_symtab = true;
            strtab_link = (int)sh->sh_link;
        }

        /* Where does the loader put this section, if it loads it at all?
         * espm_load() asks the same function (espm_layout.h), so what is
         * sized here is what gets allocated there. Every size, alignment and
         * running sum is bounded against the code and data limits, NOBITS
         * sections included, and SHF_ALLOC is refused on any section that
         * holds nothing to load. A sum that wraps lands in TOO_BIG. */
        size_t off;
        int where = espm_layout_place(&lay, sh, &off);
        if (where < 0) {
            log_unloadable(i, sh, where);
            return ESPM_ERR_INVALID;
        }
    }

    /* ── Symtab exists ───────────────────────────────────── */
    if (!found_symtab) {
        ESP_LOGE(TAG, "No symbol table found");
        return ESPM_ERR_INVALID;
    }

    /* ── Strtab integrity ────────────────────────────────── */
    if (strtab_link < 0 || strtab_link >= eh->e_shnum) {
        ESP_LOGE(TAG, "Invalid strtab link index: %d", strtab_link);
        return ESPM_ERR_INVALID;
    }

    const Elf32_Shdr *str_sh = (const Elf32_Shdr *)
        (base + eh->e_shoff + (size_t)strtab_link * eh->e_shentsize);

    if (!check_strtab(base, elf_size, str_sh, "Symbol string table"))
        return ESPM_ERR_INVALID;

    /* ── Section name table ──────────────────────────────── */
    /* The loader reads section names (Xtensa .literal check, logs). Same
     * rules as the symbol string table, and it must exist: an ELF without
     * names is not something a toolchain produces. */
    if (eh->e_shstrndx == SHN_UNDEF || eh->e_shstrndx >= eh->e_shnum) {
        ESP_LOGE(TAG, "Invalid e_shstrndx %" PRIu16 " (e_shnum %" PRIu16 ")",
                 eh->e_shstrndx, eh->e_shnum);
        return ESPM_ERR_INVALID;
    }
    const Elf32_Shdr *shstr = (const Elf32_Shdr *)
        (base + eh->e_shoff + (size_t)eh->e_shstrndx * eh->e_shentsize);
    if (!check_strtab(base, elf_size, shstr, "Section name table"))
        return ESPM_ERR_INVALID;

    return ESPM_OK;
}
