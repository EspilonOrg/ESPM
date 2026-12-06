/* SPDX-License-Identifier: MIT */
/*
 * harness.h - arenas, ELF builder and per-case runner for the loader tests.
 *
 * Included by main.c AFTER the sources under test, so the cases call
 * espm_load() / espm_validate() directly and share their types.
 *
 * What the harness gives a case:
 *  - a hand-built ELF (base() + add() + sym() + finish()), copied into a page
 *    that has a PROT_NONE page on each side: any read before or after the
 *    image faults;
 *  - two arenas standing in for the executable and data heaps, pre-filled with
 *    a canary. After every case the arenas are scanned: a byte that changed
 *    outside every block the loader was handed is a write the loader had no
 *    right to make, whatever the loader returned;
 *  - one fork() per case, so a crash is a FAIL line, not the end of the run.
 *
 * size_t is 32 bits while the sources under test are compiled (main.c), as on
 * the device (ILP32): the wrap-arounds in the findings only exist there.
 */

#define ARENA_LEN   0x200000u     /* 2 MB used out of a 3 MB mapping, 1 MB aligned */
#define CANARY_LEN  0x90000u      /* scanned after each case: [0, 0x90000)          */
#define ALLOC_LIMIT 0x70000u      /* blocks live below this; the rest is pure canary */
#define CANARY      0x55

static uint8_t *g_iram, *g_dram, *g_elf;
static uint32_t g_ioff, g_doff;
static struct { uint8_t *base; uint32_t off, n; } g_live[32];
static int g_nlive;

static uint8_t *map_low(size_t len)
{
    uint8_t *p = mmap(NULL, len, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
    if (p == MAP_FAILED) { perror("mmap"); exit(3); }
    return p;
}

static uint8_t *arena(void)
{
    uint8_t *p = map_low(3u << 20);
    return (uint8_t *)(((uintptr_t)p + (1u << 20) - 1) & ~(uintptr_t)((1u << 20) - 1));
}

static uint8_t *elf_page(void)
{
    uint8_t *p = map_low(3 * 4096);
    mprotect(p, 4096, PROT_NONE);
    mprotect(p + 2 * 4096, 4096, PROT_NONE);
    return p + 4096;
}

/* ── Heap model ──────────────────────────────────────────── */

static void note_block(uint8_t *base, uint32_t off, uint32_t n)
{
    if (g_nlive < 32) { g_live[g_nlive].base = base; g_live[g_nlive].off = off; g_live[g_nlive].n = n; g_nlive++; }
}

/* A case that writes into an arena itself declares the bytes as its own. */
static void own(uint8_t *base, uint32_t off, uint32_t n) { note_block(base, off, n); }

/* A case may model a chip whose executable heap is exhausted but whose PSRAM
 * still has room: the PSRAM request is then served from the code arena. */
static bool g_exec_exhausted, g_psram_present;

void *heap_caps_malloc(uint32_t n, unsigned caps)
{
    uint8_t *base; uint32_t *cur;
    if (caps & MALLOC_CAP_SPIRAM) {
        if (!g_psram_present) return NULL;                  /* chip without PSRAM */
        base = g_iram; cur = &g_ioff;
    } else if (caps & MALLOC_CAP_EXEC) {
        if (g_exec_exhausted) return NULL;
        base = g_iram; cur = &g_ioff;
    }
    else                        { base = g_dram; cur = &g_doff; }
    if (n == 0 || n > ALLOC_LIMIT || *cur > ALLOC_LIMIT - n) return NULL;   /* heap exhausted */
    uint32_t off = *cur;
    *cur += (n + 15u) & ~15u;
    note_block(base, off, n);       /* freed blocks stay noted: writing into one is the loader's own business */
    return base + off;
}
void heap_caps_free(void *p) { (void)p; }
uint32_t heap_caps_get_largest_free_block(unsigned c) { (void)c; return 0; }

static bool canary_ok(void)
{
    int bad = 0;
    for (int a = 0; a < 2; a++) {
        uint8_t *base = a ? g_dram : g_iram;
        for (uint32_t i = 0; i < CANARY_LEN; i++) {
            if (base[i] == CANARY) continue;
            bool owned = false;
            for (int k = 0; k < g_nlive; k++)
                if (g_live[k].base == base && i >= g_live[k].off && i - g_live[k].off < g_live[k].n) { owned = true; break; }
            if (owned) continue;
            fprintf(stderr, "  WRITE OUTSIDE EVERY BLOCK: %s+0x%x = 0x%02x\n", a ? "dram" : "iram", i, base[i]);
            if (++bad >= 4) return false;
        }
    }
    return bad == 0;
}

/* ── ELF builder ─────────────────────────────────────────── */

#define SHOFF 0x600
static uint8_t E[0x1000];
static int nsh, nsym;

static Elf32_Shdr *SH(int i)   { return (Elf32_Shdr *)(E + SHOFF + i * sizeof(Elf32_Shdr)); }
static Elf32_Sym  *SYM(int i)  { return (Elf32_Sym *)(E + 0x200 + i * 16); }
static Elf32_Rela *RELA(int i) { return (Elf32_Rela *)(E + 0x280 + i * 12); }

static const char SHSTR[] = "\0.text\0.symtab\0.strtab\0.shstrtab\0.data\0.bss\0.rela\0";
enum { N_TEXT = 1, N_SYMTAB = 7, N_STRTAB = 15, N_SHSTR = 23, N_DATA = 33, N_BSS = 39, N_RELA = 44 };
static const char STR[] = "\0module_entry\0espm_required_api\0foo\0";
enum { S_ENTRY = 1, S_REQAPI = 14, S_FOO = 32 };
/* Section indices of the base module. */
enum { I_TEXT = 1, I_SYMTAB = 2, I_STRTAB = 3, I_SHSTR = 4, I_DATA = 5 };

static int add(uint32_t name, uint32_t type, uint32_t flags, uint32_t off, uint32_t size,
               uint32_t link, uint32_t info, uint32_t align, uint32_t ent)
{
    Elf32_Shdr *s = SH(nsh);
    s->sh_name = name; s->sh_type = type; s->sh_flags = flags; s->sh_offset = off; s->sh_size = size;
    s->sh_link = link; s->sh_info = info; s->sh_addralign = align; s->sh_entsize = ent;
    return nsh++;
}

static void sym(uint32_t name, uint8_t info, uint16_t shndx, uint32_t val, uint32_t size)
{
    Elf32_Sym *s = SYM(nsym++);
    s->st_name = name; s->st_info = info; s->st_shndx = shndx; s->st_value = val; s->st_size = size;
}
#define GLOBAL(t) (uint8_t)((1 << 4) | (t))
#define LOCALSYM(t) (uint8_t)(t)

#ifdef CONFIG_IDF_TARGET_ARCH_RISCV
#define MACH EM_RISCV
#define R32  R_RISCV_32
#else
#define MACH EM_XTENSA
#define R32  R_XTENSA_32
#endif

/* Base module: .text(1, 16 B exec) .symtab(2) .strtab(3) .shstrtab(4) .data(5, 4 B = 1).
 * Symbols: null, module_entry (GLOBAL FUNC in .text at 0). */
static void base(uint16_t machine)
{
    memset(E, 0, sizeof(E)); nsh = 0; nsym = 0;
    Elf32_Ehdr *eh = (Elf32_Ehdr *)E;
    memcpy(eh->e_ident, "\x7f" "ELF", 4); eh->e_ident[4] = 1; eh->e_ident[5] = 1;
    eh->e_type = 1; eh->e_machine = machine; eh->e_shoff = SHOFF; eh->e_shentsize = sizeof(Elf32_Shdr);
    eh->e_shstrndx = I_SHSTR;
    add(0, 0, 0, 0, 0, 0, 0, 0, 0);
    add(N_TEXT, SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, 0x100, 16, 0, 0, 4, 0);
    add(N_SYMTAB, SHT_SYMTAB, 0, 0x200, 0, I_STRTAB, 0, 4, 16);
    memcpy(E + 0x380, STR, sizeof(STR));     add(N_STRTAB, SHT_STRTAB, 0, 0x380, sizeof(STR), 0, 0, 1, 0);
    memcpy(E + 0x3C0, SHSTR, sizeof(SHSTR)); add(N_SHSTR, SHT_STRTAB, 0, 0x3C0, sizeof(SHSTR), 0, 0, 1, 0);
    E[0x2F0] = 1; add(N_DATA, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, 0x2F0, 4, 0, 0, 4, 0);
    sym(0, 0, 0, 0, 0);
    sym(S_ENTRY, GLOBAL(STT_FUNC), I_TEXT, 0, 16);
}

static uint32_t finish(void)
{
    Elf32_Ehdr *eh = (Elf32_Ehdr *)E;
    eh->e_shnum = (uint16_t)nsh;
    SH(I_SYMTAB)->sh_size = nsym * 16;
    return sizeof(E);
}

static int do_load(uint32_t sz, espm_module_t *m)
{
    memcpy(g_elf, E, sz);
    memset(m, 0, sizeof(*m));
    int rc = espm_load(g_elf, sz, NULL, m);
    fprintf(stderr, "  espm_load rc=%d\n", rc);
    return rc;
}

/* A well-formed relocation into .data: word += &module_entry. */
static void benign_rela(uint32_t file_off)
{
    Elf32_Rela r;
    memset(&r, 0, sizeof(r));
    r.r_offset = 0; r.r_info = (1u << 8) | R32; r.r_addend = 0;
    memcpy(E + file_off, &r, sizeof(r));
}

/* ── Cases ───────────────────────────────────────────────── */

typedef int (*case_fn)(void);
static struct { const char *name; case_fn fn; } g_cases[96];
static int g_ncases;

#define CASE(n)                                                                \
    static int c_##n(void);                                                    \
    __attribute__((constructor)) static void reg_##n(void)                     \
    { g_cases[g_ncases].name = #n; g_cases[g_ncases].fn = c_##n; g_ncases++; } \
    static int c_##n(void)

#define EXPECT(cond, ...)                                                      \
    do { if (!(cond)) { fprintf(stderr, "  EXPECT: " __VA_ARGS__);             \
                        fputc('\n', stderr); return 1; } } while (0)

static int run_case(int i, bool verbose)
{
    FILE *log = tmpfile();
    fflush(stdout); fflush(stderr);
    pid_t p = fork();
    if (p == 0) {
        dup2(fileno(log), 2);
        g_ioff = g_doff = 0; g_nlive = 0;
        memset(g_iram, CANARY, CANARY_LEN);
        memset(g_dram, CANARY, CANARY_LEN);
        int r = g_cases[i].fn();
        if (r == 0 && !canary_ok()) r = 1;
        fflush(stderr);
        _exit(r ? 1 : 0);
    }
    int st = 0;
    waitpid(p, &st, 0);
    bool ok = WIFEXITED(st) && WEXITSTATUS(st) == 0;
    if (WIFSIGNALED(st)) printf("FAIL %-34s killed by signal %d\n", g_cases[i].name, WTERMSIG(st));
    else                 printf("%s %-34s\n", ok ? "PASS" : "FAIL", g_cases[i].name);
    if (!ok || verbose) {
        char line[512];
        rewind(log);
        while (fgets(line, sizeof(line), log)) printf("       | %s", line);
    }
    fclose(log);
    return ok ? 0 : 1;
}

static int run_all(int argc, char **argv)
{
    g_iram = arena(); g_dram = arena(); g_elf = elf_page();
    const char *only = (argc > 1 && argv[1][0] != '-') ? argv[1] : NULL;
    bool verbose = getenv("V") != NULL;
    int ran = 0, failed = 0;
    for (int i = 0; i < g_ncases; i++) {
        if (only && strcmp(only, g_cases[i].name)) continue;
        ran++; failed += run_case(i, verbose);
    }
    printf("# %s: %d case(s), %d failed\n", ESPM_ARCH_NAME, ran, failed);
    return failed != 0;
}
