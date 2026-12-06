/* SPDX-License-Identifier: MIT */
/*
 * espm_panic.c - Module-aware exception handler (Xtensa + RISC-V)
 *
 * Intercepts user exceptions caused by buggy module code.  When the
 * faulting PC lies within a loaded module's IRAM region, only that module
 * is killed and the device keeps running. Kernel/app faults (PC not in any
 * module) fall through to the normal ESP-IDF panic path (reset).
 *
 * Xtensa: hooks xt_set_exception_handler() per cause (a real per-cause
 * table ESP-IDF exposes there). RISC-V has no equivalent hook, so the
 * redirect happens one level up, in vectors.S itself - see
 * patches/riscv-vectors-espm-panic.patch. Both archs use the same
 * "redirect the return PC to a trampoline, let the CPU's own exception
 * return instruction (rfe/mret) resume there in a fully-restored context"
 * trick, since neither exception context is safe for FreeRTOS/blocking
 * calls directly.
 *
 * Exception handler constraints (both archs):
 *   - Runs with interrupts masked, no blocking calls (mutex, semaphore,
 *     delay), no dynamic allocation, IRAM-safe code paths only.
 */
#include "espm_panic.h"
#include "espm_registry.h"
#include "espm_registry_priv.h"   /* espm_registry_fault_exit: notes the faulting task, wakes espm_reap and suspends the task */
#include "espm_types.h"

#include "esp_log.h"
#include "esp_private/system_internal.h"
#include "esp_ipc.h"
#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef CONFIG_IDF_TARGET_ARCH_XTENSA

/* Use native xtensa_api.h when available (firmware/subcomponent builds).
 * Fall back to the public esp_cpu.h API for standalone external components. */
#if __has_include("xtensa_api.h")
#  include "xtensa_api.h"
#  include "xtensa/corebits.h"
#else
/* External component build: xtensa_api.h not in include path.
 * Use esp_cpu.h (public IDF ≥5.0) + toolchain core-isa.h for EXCCAUSE_*. */
#  include "esp_cpu.h"
#  include <xtensa/config/core-isa.h>

typedef void (*xt_exc_handler)(void *);
static inline void xt_set_exception_handler(int cause, xt_exc_handler h)
{
    esp_cpu_set_exception_handler(cause, (esp_cpu_exception_handler_t)h);
}

#  ifndef EXCCAUSE_ILLEGAL
#    define EXCCAUSE_ILLEGAL          0
#    define EXCCAUSE_INSTR_ERROR      2
#    define EXCCAUSE_LOAD_STORE_ERROR 3
#    define EXCCAUSE_DIVIDE_BY_ZERO   6
#    define EXCCAUSE_UNALIGNED        9
#    define EXCCAUSE_INSTR_PROHIBITED 20
#    define EXCCAUSE_LOAD_PROHIBITED  28
#    define EXCCAUSE_STORE_PROHIBITED 29
#  endif
#  include <xtensa/xtensa_context.h>
#endif

static const char *TAG = "espm_panic";

/* ── Per-core pending-kill name buffer ─────────────────────────────── */
/*
 * Written by ertos_exception_handler() while EXCM=1 (char-by-char, no
 * libc).  Read by ertos_exception_trampoline() after rfe restores normal
 * user-mode PS (interrupts re-enabled, windowed ABI back in force).
 *
 * The trampoline reads the case of the core it RUNS on, which is not always the core of the fault: with interrupts open again after the rfe, a task that is
 * not pinned can be scheduled on the other core before it reads. The name is a hint (empty, or the name of the last module that faulted on that core).
 * espm_reap takes over the module the registry knows the task under, by its handle, and believes this name only for a task the registry does not know
 * (the case it read can be that of the other core). Not measured on silicon.
 */
static char s_pending_kill[2][ESPM_NAME_MAX];

/* ── Trampoline ─────────────────────────────────────────────────────── */
/*
 * Executed by 'rfe' after the exception handler patches frame->pc.
 * At this point the CPU is back in user mode with normal Windowed ABI.
 * We may safely call any ertos/FreeRTOS functions from here.
 */
static void IRAM_ATTR ertos_exception_trampoline(void)
{
    int         core = esp_cpu_get_core_id();
    const char *name = s_pending_kill[core];

    if (name[0] != '\0') {
        ESP_EARLY_LOGW(TAG, "'%s' module self-purging after exception (faulting task on core %d)", name, core);
    }

    /* Notes this task, wakes espm_reap and suspends it: no lock, no wait, no delete. espm_reap takes the module over and deletes the
     * task, except a task the firmware lent to the module (the command worker), which the firmware's recycler removes. */
    espm_registry_fault_exit(name);
}

/* ── Exception handler ──────────────────────────────────────────────── */
/*
 * Called by xtensa_vectors.S for each user exception cause we hook.
 * EXCM=1: no blocking, no alloc, IRAM/ROM/DRAM reads only.
 */
static void IRAM_ATTR ertos_exception_handler(XtExcFrame *frame)
{
    const espm_registry_entry_t *entry =
        espm_registry_find_by_pc((const void *)frame->pc);

    if (entry) {
        int         core = esp_cpu_get_core_id();
        const char *src  = entry->name;
        char       *dst  = s_pending_kill[core];
        int         i;

        /* char-by-char copy - no libc calls in EXCM=1 context */
        for (i = 0; i < ESPM_NAME_MAX - 1 && src[i]; i++) {
            dst[i] = src[i];
        }
        dst[i] = '\0';

        ESP_EARLY_LOGE(TAG,
            "module '%s' fault pc=0x%08x cause=%lu - purging",
            dst, (unsigned)frame->pc, (unsigned long)frame->exccause);

        /* Redirect task to trampoline after rfe */
        frame->pc = (uint32_t)(uintptr_t)ertos_exception_trampoline;
        return;
    }

    /* Not a module fault - log full context then hard reset */
    ESP_EARLY_LOGE(TAG,
        "kernel fault pc=0x%08x a0=0x%08x a1=0x%08x cause=%lu vaddr=0x%08x",
        (unsigned)frame->pc,
        (unsigned)frame->a0,
        (unsigned)frame->a1,
        (unsigned long)frame->exccause,
        (unsigned)frame->excvaddr);

    esp_restart_noos();
}

/* Exception causes to intercept */
static const int s_hook_causes[] = {
    EXCCAUSE_ILLEGAL,           /* 0  - undefined / unimplemented instruction */
    EXCCAUSE_INSTR_ERROR,       /* 2  - instruction fetch bus error           */
    EXCCAUSE_LOAD_STORE_ERROR,  /* 3  - load/store bus error (e.g. NULL ptr)  */
    EXCCAUSE_DIVIDE_BY_ZERO,    /* 6  - integer divide by zero (quos/quou)    */
    EXCCAUSE_UNALIGNED,         /* 9  - unaligned load or store               */
    EXCCAUSE_INSTR_PROHIBITED,  /* 20 - cache attr: instruction fetch denied  */
    EXCCAUSE_LOAD_PROHIBITED,   /* 28 - cache attr: load denied               */
    EXCCAUSE_STORE_PROHIBITED,  /* 29 - cache attr: store denied              */
};
#define N_HOOK_CAUSES  ((int)(sizeof(s_hook_causes) / sizeof(s_hook_causes[0])))

/* Installs handlers on the calling core - usable as esp_ipc callback */
static void install_on_core(void *arg)
{
    (void)arg;
    for (int i = 0; i < N_HOOK_CAUSES; i++) {
        xt_set_exception_handler(s_hook_causes[i], ertos_exception_handler);
    }
    ESP_LOGD(TAG, "exception hooks installed on core %d", esp_cpu_get_core_id());
}

/* ── Public API ─────────────────────────────────────────────────────── */

void espm_panic_init(void)
{
    /* Core 0 - direct call */
    install_on_core(NULL);

#if !CONFIG_FREERTOS_UNICORE
    /* Core 1 - via IPC (requires scheduler + IPC tasks to be up) */
    esp_err_t err = esp_ipc_call_blocking(1, install_on_core, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "IPC install on core 1 failed: %d - core 1 unprotected", err);
    }
#endif

    ESP_LOGI(TAG, "module-aware exception handler ready (%d causes, %d core(s))",
             N_HOOK_CAUSES,
#if CONFIG_FREERTOS_UNICORE
             1
#else
             2
#endif
    );
}

#else  /* !CONFIG_IDF_TARGET_ARCH_XTENSA */

#include "riscv/rvruntime-frames.h"

static const char *TAG = "espm_panic";

/* Single-core on every RISC-V target this firmware ships for (C3/C6/H2 are
 * all "Unicore app") - no per-core array needed, unlike the Xtensa side. */
static char s_pending_kill[ESPM_NAME_MAX];

/* The real ESP-IDF panic entry point (esp_system/port/panic_handler.c).
 * Not weak/overridable - our fallback for anything that isn't a clean
 * module fault, so kernel/system panics behave exactly as before. */
extern void xt_unhandled_exception(void *frame);

/* mcause values we treat as "this looks like buggy module code", mirroring
 * the intent of Xtensa's EXCCAUSE_ILLEGAL/INSTR_ERROR/LOAD_STORE_ERROR set.
 * Standard RISC-V privileged spec encoding (confirmed against ESP-IDF's own
 * panic_arch_fill_info() reason table). */
#define RV_EXC_INSTR_ACCESS_FAULT  1
#define RV_EXC_ILLEGAL_INSTRUCTION 2
#define RV_EXC_BREAKPOINT          3   /* ebreak: __builtin_trap, abort, assert */
#define RV_EXC_LOAD_MISALIGNED     4
#define RV_EXC_LOAD_ACCESS_FAULT   5
#define RV_EXC_STORE_MISALIGNED    6
#define RV_EXC_STORE_ACCESS_FAULT  7

/* mstatus.MPIE (bit 7): the bit mret copies into MIE. */
#define ESPM_MSTATUS_MPIE  (1u << 7)

/* FreeRTOS' critical-section depth. Defined (non-static) in the RISC-V port,
 * not declared in portmacro.h. Single-core targets only, so index 0. */
extern volatile UBaseType_t port_uxCriticalNesting[];

/* Executed via mret after espm_riscv_exception_entry() patches frame->mepc
 * and returns. mret does NOT restore mstatus from the exception frame:
 * vectors.S:_return_from_exception leaves the CSR alone, so MIE after the mret
 * is whatever MPIE the trap left in the live CSR, i.e. the MIE the faulting
 * code was running with. The entry makes sure that is 1 before it returns
 * (see the MPIE handling there); with MIE = 0 the vTaskSuspend(NULL)
 * that espm_registry_fault_exit() ends with would spin in vPortYield with no tick and the
 * interrupt watchdog would reset the chip. FreeRTOS calls are safe here, unlike inside the entry itself. */
static void IRAM_ATTR espm_riscv_trampoline(void)
{
    if (s_pending_kill[0] != '\0') {
        ESP_EARLY_LOGW(TAG, "'%s' module self-purging after exception (faulting task on core %d)", s_pending_kill, (int)esp_cpu_get_core_id());
    }

    /* Notes this task, wakes espm_reap and suspends it: no lock, no wait, no delete. espm_reap takes the module over and deletes the
     * task, except a task the firmware lent to the module (the command worker), which the firmware's recycler removes. */
    espm_registry_fault_exit(s_pending_kill);
}

/* Called from vectors.S's _panic_handler for every genuine synchronous
 * exception (patches/riscv-vectors-espm-panic.patch redirects
 * panic_from_exception here instead of straight to xt_unhandled_exception).
 * May return normally - vectors.S then does _return_from_exception, which
 * rereads frame->mepc and mret's to it. */
void IRAM_ATTR espm_riscv_exception_entry(RvExcFrame *frame)
{
    uint32_t cause = frame->mcause;

    if (cause != RV_EXC_INSTR_ACCESS_FAULT && cause != RV_EXC_ILLEGAL_INSTRUCTION &&
        cause != RV_EXC_BREAKPOINT         && cause != RV_EXC_LOAD_MISALIGNED     &&
        cause != RV_EXC_LOAD_ACCESS_FAULT  && cause != RV_EXC_STORE_MISALIGNED    &&
        cause != RV_EXC_STORE_ACCESS_FAULT) {
        xt_unhandled_exception(frame);
        return;
    }

    const espm_registry_entry_t *entry =
        espm_registry_find_by_pc((const void *)frame->mepc);

    if (!entry) {
        xt_unhandled_exception(frame);
        return;
    }

    /* frame->mstatus is read after the trap: MIE is already 0 there, and MPIE
     * holds the MIE the faulting code had. Measured on ESP32-C3 (2026-10-29,
     * mod_crash): the module task faulted with MPIE = 0, so mret resumed the
     * trampoline with interrupts off. ESP32-C6 faults with MPIE = 1. Only the
     * MPIE = 0 case is touched, so the C6 path is unchanged. Reopen interrupts
     * only for plain task code; inside a FreeRTOS critical section or an ISR
     * a module cannot be unwound this way, so take the normal panic path. */
    const bool reopen_irq = !(frame->mstatus & ESPM_MSTATUS_MPIE);
    if (reopen_irq && (port_uxCriticalNesting[0] != 0 || xPortInIsrContext())) {
        xt_unhandled_exception(frame);
        return;
    }

    const char *src = entry->name;
    int i;
    for (i = 0; i < ESPM_NAME_MAX - 1 && src[i]; i++) {
        s_pending_kill[i] = src[i];
    }
    s_pending_kill[i] = '\0';

    ESP_EARLY_LOGE(TAG,
        "module '%s' fault mepc=0x%08x cause=%lu - purging",
        s_pending_kill, (unsigned)frame->mepc, (unsigned long)cause);

    if (reopen_irq) {
        /* _return_from_exception does not rewrite mstatus: the live CSR is what
         * mret uses. Set MPIE there (the frame copy is kept coherent only for
         * anything that dumps it). Nothing between here and mret can trap. */
        __asm__ volatile ("csrs mstatus, %0" :: "r"(ESPM_MSTATUS_MPIE) : "memory");
        frame->mstatus |= ESPM_MSTATUS_MPIE;
        ESP_EARLY_LOGW(TAG, "faulting task had interrupts masked (MPIE=0) - reopening for the purge");
    }

    frame->mepc = (uint32_t)(uintptr_t)espm_riscv_trampoline;
}

void espm_panic_init(void)
{
    ESP_LOGI(TAG, "module-aware exception handler ready (RISC-V, 7 causes)");
}

#endif /* CONFIG_IDF_TARGET_ARCH_XTENSA */
