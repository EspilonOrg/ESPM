# ESPM - Espilon Syscall & Payload Manager

![Release](https://img.shields.io/github/v/release/EspilonOrg/ESPM?label=release&color=blue)
![License](https://img.shields.io/badge/license-MIT-green)
![Platform](https://img.shields.io/badge/platform-ESP32%20%7C%20C3%20%7C%20C6%20%7C%20S3-lightgrey)

**Dynamic ELF module loader for ESP32.** An ESP-IDF component that verifies, relocates and runs signed ELF
modules from RAM, and gives them 192 syscalls through one table (`espm_sys_t`, ABI 2). Modules call the
firmware through one table instead of ESP-IDF. That is an interface, not a sandbox: a signed module is trusted
native code. A fault in module code stops that module and not the board (exceptions in
[Known limitations](docs/ESPM.md#known-limitations)); a stopped module's code and data are zeroed before they
are freed. Used by [Espilon-Firmware](https://github.com/EspilonOrg/Espilon-Firmware).

**Documentation: [docs.espilon.net/espm](https://docs.espilon.net/espm/)**

```c
#include "espm.h"

static int cmd_hello(espm_cmd_ctx_t *ctx)
{
    printf("hello, heap=%u\n", get_free_heap());
    msg_result("hello", "", ctx->request_id);   /* tells the operator the command is done */
    return 0;
}

void espm_init(void *arg) { (void)arg; cmd_register("hello", cmd_hello, NULL); }
void espm_exec(void)      { while (!task_notify_wait(1000)) watchdog_feed(); }
```

| | |
|---|---|
| What ESPM is, the loader and the module lifecycle | [docs.espilon.net/espm](https://docs.espilon.net/espm/) |
| The 192 syscalls, by family | [docs.espilon.net/espm/syscalls](https://docs.espilon.net/espm/syscalls/) |
| Write and compile a module | [docs.espilon.net/espm/writing](https://docs.espilon.net/espm/writing/) |

> Signing and delivering a module is done by C3PO, the Espilon operator server, which is not public yet. Until
> it is, a module compiles to a relocatable object and signing and delivery are yours to provide.

## Contributing and security

[Contributing](https://docs.espilon.net/about/contributing/) and [CONTRIBUTING.md](CONTRIBUTING.md). A change
to the shape of `espm_sys_t` bumps `ESPM_API_VERSION` (the host tests enforce it). Report vulnerabilities
privately as [SECURITY.md](SECURITY.md) says.

## License

MIT, see [LICENSE](LICENSE).
