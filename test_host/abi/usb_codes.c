/* SPDX-License-Identifier: MIT */
/*
 * The USB_ERR_* codes of the public header, against the firmware that is built next to it. Built and run by abi/run.sh.
 *
 * components/espm_usb/espm_usb.c carries its own line, `#define USB_ERR_BUSY  -8`, written when the header had no such name.
 * While that line exists the header must define the macro with the SAME replacement: a macro may be defined twice only if both
 * definitions are the same, and `(-8)` after `-8` is "USB_ERR_BUSY redefined", an error the firmware build cannot get past.
 * So this file includes the header, checks that it defines the name and what it is worth, and only then repeats the firmware's
 * line verbatim: it stops compiling the day either side changes. At run time it then checks what a module relies on when it
 * compares a return value: every code is negative, no two are equal, USB_OK is 0.
 *
 * abi/run.sh passes USB_ERR_DEFINED, the number of `#define USB_ERR_*` lines the header holds, so that a code added to the
 * header and not to the table below fails here instead of going unchecked.
 */
#include <stdio.h>
#include "espm_module.h"

#ifndef USB_ERR_BUSY
#error "espm_module.h does not define USB_ERR_BUSY"
#endif
_Static_assert(USB_ERR_BUSY == -8, "USB_ERR_BUSY is -8, the value the firmware returns");

/* components/espm_usb/espm_usb.c:253, verbatim. */
#define USB_ERR_BUSY  -8

int main(void)
{
    static const struct { const char *name; int value; } codes[] = {
        { "USB_ERR_ALREADY",        USB_ERR_ALREADY },
        { "USB_ERR_NOT_CONFIGURED", USB_ERR_NOT_CONFIGURED },
        { "USB_ERR_PARAM",          USB_ERR_PARAM },
        { "USB_ERR_NOMEM",          USB_ERR_NOMEM },
        { "USB_ERR_NO_HARDWARE",    USB_ERR_NO_HARDWARE },
        { "USB_ERR_NOT_READY",      USB_ERR_NOT_READY },
        { "USB_ERR_TIMEOUT",        USB_ERR_TIMEOUT },
        { "USB_ERR_BUSY",           USB_ERR_BUSY },
    };
    const int n = (int)(sizeof(codes) / sizeof(codes[0]));
    int bad = 0;

    if (USB_OK != 0) {
        printf("  FAIL ABI: USB_OK is %d, not 0\n", USB_OK);
        bad = 1;
    }
#ifdef USB_ERR_DEFINED
    if (USB_ERR_DEFINED != n) {
        printf("  FAIL ABI: the header defines %d USB_ERR_* codes, usb_codes.c checks %d: add the new one to its table\n",
               USB_ERR_DEFINED, n);
        bad = 1;
    }
#endif
    for (int i = 0; i < n; i++) {
        if (codes[i].value >= 0) {
            printf("  FAIL ABI: %s is %d, a code must be negative\n", codes[i].name, codes[i].value);
            bad = 1;
        }
        for (int j = i + 1; j < n; j++) {
            if (codes[i].value == codes[j].value) {
                printf("  FAIL ABI: %s and %s are both %d, the codes must be distinct\n",
                       codes[i].name, codes[j].name, codes[i].value);
                bad = 1;
            }
        }
    }
    if (!bad) printf("  ok   ABI: USB_ERR_* codes: %d distinct, USB_ERR_BUSY == %d\n", n, USB_ERR_BUSY);
    return bad;
}
