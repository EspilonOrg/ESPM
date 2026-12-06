/* SPDX-License-Identifier: MIT */
/*
 * ESPM - Shared Types & ELF Definitions
 */
#ifndef ESPM_TYPES_H
#define ESPM_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ── Error codes ─────────────────────────────────────────── */
typedef enum {
    ESPM_OK              =  0,
    ESPM_ERR_INVALID     = -1,
    ESPM_ERR_SIGNATURE   = -2,
    ESPM_ERR_ALLOC       = -3,
    ESPM_ERR_RELOC       = -4,
    ESPM_ERR_SYMBOL      = -5,
    ESPM_ERR_REGISTRY    = -6,
    ESPM_ERR_TIMEOUT     = -7,
    ESPM_ERR_DECOMPRESS  = -8,   /* reserved: no ESPM function returns it in 1.0 */
    ESPM_ERR_NET         = -9,
    ESPM_ERR_PERSIST     = -10,
    ESPM_ERR_NOT_FOUND   = -11,
    ESPM_ERR_STORE       = -12,
    /* Nothing was done and the call can be made again later: espm_registry_unload() of a module that mod_load has not finished with.
     * Also the answer of espm_registry_unload(), espm_registry_recycle_borrower() and espm_registry_delete_host_task() while a task is
     * inside a call that must not be interrupted (a region). The calls modem_at, modem_signal, modem_sms_send, nvs_set, nvs_get and
     * nvs_del open one, for at most 300 s (see espm_registry_priv.h, in the src/ of the component). */
    ESPM_ERR_BUSY        = -13,
} espm_err_t;

/* ── Module states ───────────────────────────────────────── */
typedef enum {
    ESPM_STATE_EMPTY   = 0,
    ESPM_STATE_LOADED  = 1,
    ESPM_STATE_RUNNING = 2,
    ESPM_STATE_STOPPED = 3,
    /*
     * Teardown waited for this module's child tasks to leave, they did not, and
     * the wait hit its cap. The slot is deliberately NOT freed: the alternative
     * is freeing text under a live task, which is the crash this whole
     * mechanism exists to prevent. The module is inert - its commands were
     * unregistered before the wait - but its memory is never reclaimed, so the
     * slot is lost until reboot. Visible in mod_list so the leak is not silent.
     */
    ESPM_STATE_ORPHANED = 4,
} espm_state_t;

/* ── Core pinning ────────────────────────────────────────── */
#define ESPM_CORE_ANY  (-1)
#define ESPM_CORE_0     0
#define ESPM_CORE_1     1

/* ── Limits ──────────────────────────────────────────────── */
#define ESPM_NAME_MAX       16
#define ESPM_MAX_SECTIONS   32
#define ESPM_HMAC_LEN       32

/* Kconfig-driven limits - fall back to defaults outside ESP-IDF build */
#ifdef CONFIG_ESPM_MAX_MODULES
#define ESPM_REGISTRY_MAX   CONFIG_ESPM_MAX_MODULES
#else
#define ESPM_REGISTRY_MAX   8
#endif

#ifdef CONFIG_ESPM_MAX_CODE_SIZE
#define ESPM_MAX_CODE_SIZE  CONFIG_ESPM_MAX_CODE_SIZE
#else
#define ESPM_MAX_CODE_SIZE  (64 * 1024)
#endif

#ifdef CONFIG_ESPM_MAX_DATA_SIZE
#define ESPM_MAX_DATA_SIZE  CONFIG_ESPM_MAX_DATA_SIZE
#else
#define ESPM_MAX_DATA_SIZE  (32 * 1024)
#endif

#define ESPM_MAX_TOTAL_SIZE (ESPM_MAX_CODE_SIZE + ESPM_MAX_DATA_SIZE)

/* ── Module handle ───────────────────────────────────────── */
typedef struct {
    void   *text;
    void   *data;
    size_t  text_size;
    size_t  data_size;
    void   *entry;
} espm_module_t;

/* ── ELF32 type definitions ─────────────────────────────── */
typedef uint32_t Elf32_Addr;
typedef uint16_t Elf32_Half;
typedef uint32_t Elf32_Off;
typedef int32_t  Elf32_Sword;
typedef uint32_t Elf32_Word;

typedef struct {
    unsigned char e_ident[16];
    Elf32_Half e_type;      Elf32_Half e_machine;
    Elf32_Word e_version;   Elf32_Addr e_entry;
    Elf32_Off  e_phoff;     Elf32_Off  e_shoff;
    Elf32_Word e_flags;     Elf32_Half e_ehsize;
    Elf32_Half e_phentsize; Elf32_Half e_phnum;
    Elf32_Half e_shentsize; Elf32_Half e_shnum;
    Elf32_Half e_shstrndx;
} Elf32_Ehdr;

typedef struct {
    Elf32_Word sh_name;      Elf32_Word sh_type;
    Elf32_Word sh_flags;     Elf32_Addr sh_addr;
    Elf32_Off  sh_offset;    Elf32_Word sh_size;
    Elf32_Word sh_link;      Elf32_Word sh_info;
    Elf32_Word sh_addralign; Elf32_Word sh_entsize;
} Elf32_Shdr;

typedef struct {
    Elf32_Word    st_name;   Elf32_Addr    st_value;
    Elf32_Word    st_size;   unsigned char st_info;
    unsigned char st_other;  Elf32_Half    st_shndx;
} Elf32_Sym;

typedef struct {
    Elf32_Addr  r_offset;
    Elf32_Word  r_info;
    Elf32_Sword r_addend;
} Elf32_Rela;

/* ELF macros */
#define ELF32_R_SYM(i)    ((i) >> 8)
#define ELF32_R_TYPE(i)   ((unsigned char)(i))
#define ELF32_ST_BIND(i)  ((i) >> 4)
#define ELF32_ST_TYPE(i)  ((i) & 0xf)

/* ELF constants */
#define ELFMAG0     0x7f
#define ELFMAG1     'E'
#define ELFMAG2     'L'
#define ELFMAG3     'F'
#define ELFCLASS32  1
#define ELFDATA2LSB 1
#define ET_REL      1
#define EM_XTENSA   94
#define EM_RISCV    243

#define SHT_NULL     0
#define SHT_PROGBITS 1
#define SHT_SYMTAB   2
#define SHT_STRTAB   3
#define SHT_RELA     4
#define SHT_NOBITS   8
#define SHT_REL      9

#define SHF_WRITE     0x1
#define SHF_ALLOC     0x2
#define SHF_EXECINSTR 0x4

#define SHN_UNDEF   0
#define SHN_ABS     0xFFF1

#define STB_LOCAL   0
#define STB_GLOBAL  1
#define STB_WEAK    2

#define STT_NOTYPE  0
#define STT_OBJECT  1
#define STT_FUNC    2
#define STT_SECTION 3

/* Xtensa relocation types */
#define R_XTENSA_NONE       0
#define R_XTENSA_32         1
#define R_XTENSA_ASM_EXPAND 11
#define R_XTENSA_SLOT0_OP   20

/* RISC-V relocation types */
#define R_RISCV_NONE        0
#define R_RISCV_32          1
#define R_RISCV_BRANCH      16
#define R_RISCV_CALL        18
#define R_RISCV_CALL_PLT    19   /* same encoding as R_RISCV_CALL */
#define R_RISCV_HI20        26
#define R_RISCV_LO12_I      27
#define R_RISCV_LO12_S      28
#define R_RISCV_RVC_BRANCH  44   /* C.BEQZ / C.BNEZ - 16-bit compressed */
#define R_RISCV_RVC_JUMP    45   /* C.J / C.JAL     - 16-bit compressed */
#define R_RISCV_RELAX       51   /* linker relaxation hint - ignore */

/* Utility */
#define ESPM_ALIGN_UP(x, a) (((x) + (a) - 1) & ~((a) - 1))

#ifdef __cplusplus
}
#endif

#endif /* ESPM_TYPES_H */
