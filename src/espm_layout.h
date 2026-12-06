/* SPDX-License-Identifier: MIT */
/*
 * ESPM - section layout (private to src/)
 *
 * ONE function decides which sections of a module are loaded, which block
 * (executable or data) each one goes to, and at what offset inside it.
 * espm_validate() runs it to size the module; espm_load() runs it again to
 * size the blocks it allocates, and once more to place the sections in them.
 * All three get the same answer because they ask the same function: the size
 * that was validated is the size that is allocated, and the offsets that were
 * counted are the offsets that get written.
 *
 * That was not true before this file. The sizing skipped a SHT_SYMTAB section
 * before looking at SHF_ALLOC, the copy did not, so a symbol table flagged
 * SHF_ALLOC was copied past the end of a block that had never been sized for
 * it. Two predicates that must agree will, one day, not.
 *
 * Every number fed to this function comes from the ELF and is hostile.
 * Nothing here adds two of them without first comparing against what is left
 * under the limit, so no sum, round-up or alignment can wrap on a 32-bit
 * size_t. NOBITS sections are counted like any other: they are exactly the
 * ones that have no bytes in the file for anything else to bound them by.
 */
#ifndef ESPM_LAYOUT_H
#define ESPM_LAYOUT_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "espm_types.h"

/* Largest sh_addralign accepted on a loaded section. Compilers emit 1..16 for
 * module sections; 4096 leaves room for page-aligned buffers and keeps every
 * round-up far from wrapping. */
#define ESPM_MAX_SECTION_ALIGN 4096u

/* The round-ups below add at most 4095 to a value already at or under the
 * limit: the limits must leave that much room under 2^32. */
_Static_assert(ESPM_MAX_CODE_SIZE > 0 && ESPM_MAX_CODE_SIZE <= 0x10000000,
               "ESPM_MAX_CODE_SIZE out of range");
_Static_assert(ESPM_MAX_DATA_SIZE > 0 && ESPM_MAX_DATA_SIZE <= 0x10000000,
               "ESPM_MAX_DATA_SIZE out of range");

typedef struct {
    size_t code;    /* bytes used so far in the executable block */
    size_t data;    /* bytes used so far in the data block */
} espm_layout_t;

/* Result of espm_layout_place(). Negative: the module must be refused. */
enum {
    ESPM_PLACE_NO_TYPE  = -3,   /* SHF_ALLOC on a type that holds no loadable bytes */
    ESPM_PLACE_NO_ALIGN = -2,   /* sh_addralign not a power of two, or above the cap */
    ESPM_PLACE_TOO_BIG  = -1,   /* size or padding does not fit under the limit (a wrap lands here) */
    ESPM_PLACE_NONE     =  0,   /* not loaded: nothing placed */
    ESPM_PLACE_CODE     =  1,   /* placed in the executable block */
    ESPM_PLACE_DATA     =  2,   /* placed in the data block */
};

static inline const char *espm_layout_why(int r)
{
    switch (r) {
    case ESPM_PLACE_TOO_BIG:  return "does not fit under the size limit";
    case ESPM_PLACE_NO_ALIGN: return "sh_addralign is not a power of two <= 4096";
    case ESPM_PLACE_NO_TYPE:  return "SHF_ALLOC on a section type that holds no loadable bytes";
    default:                  return "ok";
    }
}

/* THE predicate: a section is loaded if and only if it is flagged SHF_ALLOC.
 * Whatever its type, a section the loader would load must be one it knows how
 * to load (see espm_layout_place). */
static inline bool espm_section_loaded(const Elf32_Shdr *sh)
{
    return (sh->sh_flags & SHF_ALLOC) != 0;
}

/*
 * Place one section after what has been placed so far.
 *
 * Returns ESPM_PLACE_CODE / ESPM_PLACE_DATA and sets *off to the offset of the
 * section inside that block (and advances the cursor past it), or
 * ESPM_PLACE_NONE if the section is not loaded, or a negative reason.
 *
 * Executable sections are 4-aligned whatever they ask for (code is copied to
 * IRAM in 32-bit words); data sections get max(sh_addralign, 4), with a
 * sh_addralign of 2 kept as 2 as it always was.
 */
static inline int espm_layout_place(espm_layout_t *lay, const Elf32_Shdr *sh, size_t *off)
{
    if (!espm_section_loaded(sh)) return ESPM_PLACE_NONE;

    /* Only PROGBITS (bytes in the file) and NOBITS (zero-filled) carry
     * something to load. SHF_ALLOC on a NULL, SYMTAB, STRTAB, RELA or REL
     * section, or on a type nobody defined, is a malformed or forged ELF. */
    if (sh->sh_type != SHT_PROGBITS && sh->sh_type != SHT_NOBITS)
        return ESPM_PLACE_NO_TYPE;

    uint32_t al = sh->sh_addralign;
    if (al != 0 && ((al & (al - 1u)) != 0 || al > ESPM_MAX_SECTION_ALIGN))
        return ESPM_PLACE_NO_ALIGN;

    size_t *cur, limit, align;
    int where;
    if (sh->sh_flags & SHF_EXECINSTR) {
        cur = &lay->code; limit = ESPM_MAX_CODE_SIZE; align = 4u; where = ESPM_PLACE_CODE;
    } else {
        cur = &lay->data; limit = ESPM_MAX_DATA_SIZE; align = (al > 1u) ? al : 4u; where = ESPM_PLACE_DATA;
    }

    /* Invariant: *cur <= limit. Compare before every addition. */
    size_t c = *cur;
    if (c > limit) return ESPM_PLACE_TOO_BIG;
    size_t pad = (align - (c & (align - 1u))) & (align - 1u);
    if (pad > limit - c) return ESPM_PLACE_TOO_BIG;
    c += pad;
    if (sh->sh_size > limit - c) return ESPM_PLACE_TOO_BIG;

    *off = c;
    *cur = c + sh->sh_size;
    return where;
}

/* Size of the executable block: the cursor rounded up to a whole word, since
 * code is copied to IRAM 32 bits at a time. The cursor never exceeds
 * ESPM_MAX_CODE_SIZE, so the +3 cannot wrap. */
static inline size_t espm_layout_code_size(const espm_layout_t *lay)
{
    return (lay->code + 3u) & ~(size_t)3u;
}

#endif /* ESPM_LAYOUT_H */
