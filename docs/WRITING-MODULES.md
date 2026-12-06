# Writing an ESPM module

A tutorial: write a module, compile it, and read four complete examples. The rules that a module lives under (lifecycle, watchdog, stopping, syscall contracts, limits, security) are in the reference, [ESPM.md](ESPM.md).

## The shape of a module

Include `espm.h`. It wraps the syscall table, so you write `msg_info(...)` instead of `sys->msg_info(...)`, and it provides `module_entry`, `<stdint.h>`, `<stddef.h>` and `<stdbool.h>`. A module defines only the callbacks it needs:

- `espm_init(void *arg)` runs once. Register commands and allocate state there, and keep it short ([Module lifecycle](ESPM.md#module-lifecycle)).
- `espm_exec(void)` is the daemon loop. If the module is loaded with a watchdog timeout, define it so that something feeds the watchdog.
- `espm_stop(void)` frees state when the module is stopped.

The smallest complete module is the one in the [README example](../README.md). Every command handler ends with `msg_result`: that is how the operator learns that the command is finished.

---

## Compile a module

An operator tool normally compiles, signs and delivers a module; for Espilon that is C3PO, which is not public yet (the blob format is in [Signing and delivery](INTEGRATION.md#signing-and-delivery)). To build by hand, compile against this repository's headers with the flags below; `-I` points at the `include/` directory of ESPM. The loader refuses a relocation type it does not know (`ESPM_ERR_RELOC`), so test every module on the target chip you build it for.

```bash
# Xtensa (ESP32, ESP32-S3)
# Both flags are REQUIRED: the loader rejects a module with a non-empty .literal section.
xtensa-esp32-elf-gcc \
    -c -Os -fno-common -mlongcalls -mtext-section-literals \
    -I /path/to/ESPM/include \
    -o mod_example.o mod_example.c

# RISC-V (ESP32-C3, ESP32-C6)
# -march and -mabi are REQUIRED: the toolchain's default (rv32imafdc) is wider than the chips.
riscv32-esp-elf-gcc \
    -c -Os -fno-common -march=rv32imc -mabi=ilp32 \
    -I /path/to/ESPM/include \
    -o mod_example.o mod_example.c
```

The output is a standard relocatable ELF object. The firmware must also let the loader allocate executable memory on RISC-V chips: see [Chip details](INTEGRATION.md#chip-details). A module may hold at most `ESPM_MAX_CODE_SIZE` bytes of code and `ESPM_MAX_DATA_SIZE` bytes of data (64 KB and 32 KB by default); the loader refuses a larger one.

Do not divide 64-bit values. A 64-bit division becomes a call to `__divdi3`, which the loader resolves only if the firmware linked it; otherwise the module fails to load with an unresolved symbol and nothing points at the division. Divide by a 32-bit value, or scale first. 64-bit add, subtract, compare and shift are inlined by both toolchains and are safe.

---

## Examples

Each example is a complete module; it builds with the compile commands above.

### Background task

A command starts a task and another stops it. The task also ends when the module is unloaded, whether or not it polls `should_exit()`.

```c
#include "espm.h"

static volatile int s_run;

static void work_task(void *arg)
{
    (void)arg;
    while (s_run && !should_exit()) {
        /* ... periodic work ... */
        delay_ms(500);
    }
    task_exit();                       /* mandatory: a task must never just return */
}

static int cmd_start(espm_cmd_ctx_t *ctx)
{
    if (!s_run) {
        s_run = 1;
        if (task_create(work_task, "work", 4096, NULL, 5) != 0) {
            s_run = 0;
            msg_error("work", "task_create refused", ctx->request_id);
            msg_result("work", "", ctx->request_id);
            return -1;
        }
    }
    msg_info("work", "started", ctx->request_id);
    msg_result("work", "", ctx->request_id);
    return 0;
}

static int cmd_stop(espm_cmd_ctx_t *ctx)
{
    s_run = 0;
    msg_info("work", "stopping", ctx->request_id);
    msg_result("work", "", ctx->request_id);
    return 0;
}

void espm_init(void *arg)
{
    cmd_register("work_start", cmd_start, NULL);
    cmd_register("work_stop",  cmd_stop,  NULL);
}

void espm_exec(void)
{
    while (!task_notify_wait(5000))
        watchdog_feed();
}

void espm_stop(void)
{
    s_run = 0;
}
```

### Promiscuous sniffer + queue

```c
#include "espm.h"

static void *s_queue;

void espm_init(void *arg)
{
    s_queue = queue_create(8, 128);       /* 8 frames of up to 128 bytes */
}

void espm_exec(void)
{
    uint8_t pkt[128];

    if (!s_queue || promisc_start() != 0)
        return;
    while (!task_notify_wait(1000)) {
        int len = promisc_read(pkt, sizeof(pkt));
        if (len > 0)
            queue_send(s_queue, pkt, 0);   /* hand the frame to whoever consumes it */
        watchdog_feed();
    }
    promisc_stop();
}

void espm_stop(void)
{
    if (s_queue) {
        queue_delete(s_queue);
        s_queue = NULL;
    }
}
```

### Persistent state (NVS)

`nvs_*` uses the name of the module as its namespace (see [Module-private NVS storage](ESPM.md#module-private-nvs-storage)), whatever task makes the call, so `espm_init`, a command handler and a task made with `task_create` all read and write the same values. This module counts how many times it was loaded:

```c
#include "espm.h"

static uint32_t s_loads;

static int cmd_loads(espm_cmd_ctx_t *ctx)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "loaded %u time(s)", s_loads);
    msg_info("count", buf, ctx->request_id);
    msg_result("count", "", ctx->request_id);
    return 0;
}

/* nvs_* works in this module's own namespace, from here as from a command handler. */
void espm_init(void *arg)
{
    size_t len = sizeof(s_loads);

    if (nvs_get("loads", &s_loads, &len) != 0 || len != sizeof(s_loads))
        s_loads = 0;
    s_loads++;
    nvs_set("loads", &s_loads, sizeof(s_loads));
    cmd_register("count_loads", cmd_loads, NULL);
}

void espm_exec(void)
{
    while (!task_notify_wait(5000))
        watchdog_feed();
}
```

### SoftAP with NAT

```c
#include "espm.h"

static int cmd_ap_start(espm_cmd_ctx_t *ctx)
{
    /* Say what you have to say BEFORE the switch: msg_* send nothing for 1.5 s after it. */
    msg_info("softap", "starting AP", ctx->request_id);
    if (ap_start("espm-demo", NULL, 6, 4) == 0) {
        napt_enable(ESPM_IP(192, 168, 4, 1), 1);
        delay_ms(1600);                        /* let the 1.5 s window close */
        msg_info("softap", "AP up", ctx->request_id);
    } else {
        delay_ms(1600);
        msg_error("softap", "ap_start failed", ctx->request_id);
    }
    msg_result("softap", "", ctx->request_id);
    return 0;
}

void espm_init(void *arg)
{
    cmd_register("softap_start", cmd_ap_start, NULL);
}

void espm_exec(void)
{
    while (!task_notify_wait(5000))
        watchdog_feed();
}
```
