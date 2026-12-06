/* SPDX-License-Identifier: MIT */
/*
 * What a module may count on after #include "espm.h" and nothing else: bool, size_t and the
 * fixed-width integer types. espm.h provides <stdint.h>, <stddef.h> and <stdbool.h> through
 * espm_module.h, and that is part of the 1.x contract: modules of the C3PO tree use bool without
 * including <stdbool.h> themselves. includes.sh compiles this file with the include directory as
 * the only include path, which is what the module compiler of C3PO passes.
 */
#include "espm.h"

size_t probe_espm_h(bool flag, uint8_t a, uint16_t b, uint32_t c, int32_t d)
{
    (void)sys;      /* the static every includer of espm.h gets */
    return flag ? (size_t)a + b + c + (size_t)d : 0;
}
