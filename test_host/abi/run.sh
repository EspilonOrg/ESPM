#!/bin/bash
# SPDX-License-Identifier: MIT
# ABI shape guard for espm_sys_t. Usage: ./run.sh [outdir]
#   ESPM_MODULE_H=<path>   header to measure (default ../../include/espm_module.h)
#   ESPM_ABI_RECORD=1      write espm_sys_t.golden from the current header instead of checking it
# Host only: it compiles the header, it does not run anything on a board.
cd "$(dirname "$0")" || exit 2
OUT="${1:-../out}/abi"; mkdir -p "$OUT"
HDR="${ESPM_MODULE_H:-../../include/espm_module.h}"
INC="$(dirname "$HDR")"
python3 -I gen_layout.py gen "$HDR" "$OUT" >/dev/null || { echo "  FAIL ABI: cannot read the member list of $HDR"; exit 2; }
gcc -std=gnu11 -Wall -Werror -I"$INC" -o "$OUT/layout" "$OUT/layout_data.c" layout_main.c || { echo "  FAIL ABI: layout program does not build"; exit 2; }
"$OUT/layout" > "$OUT/layout.txt" || exit 2
rc=0
if [ -n "$ESPM_ABI_RECORD" ]; then
    python3 -I gen_layout.py record "$OUT/layout.txt" "$HDR" espm_sys_t.golden || exit 2
else
    python3 -I gen_layout.py check espm_sys_t.golden "$OUT/layout.txt" "$HDR" || rc=1
fi
# The USB_ERR_* codes: usb_codes.c says what it pins and why. The number of codes the header defines is passed in, so a code
# added to the header and not to the probe fails here.
n_usb=$(grep -cE '^#define[[:space:]]+USB_ERR_' "$HDR")
if gcc -std=gnu11 -Wall -Wextra -Werror -DUSB_ERR_DEFINED="$n_usb" -I"$INC" -o "$OUT/usb_codes" usb_codes.c 2>"$OUT/usb_codes.err"; then
    "$OUT/usb_codes" || rc=1
else
    echo "  FAIL ABI: usb_codes.c does not build against $HDR:"; head -5 "$OUT/usb_codes.err"; rc=1
fi
# 32-bit view (the shape every target of the table actually has): every member is a 4-byte pointer or
# api_version, so member i must sit at offset 4 * i. -ffreestanding: no 32-bit libc needed.
if echo 'int main(void){return 0;}' | gcc -m32 -ffreestanding -fsyntax-only -x c - 2>/dev/null; then
    if gcc -std=gnu11 -m32 -ffreestanding -fsyntax-only -I"$INC" "$OUT/layout_assert32.c" 2>"$OUT/assert32.err"; then
        echo "  ok   ABI 32-bit: every member is 4 bytes at offset 4 * index, sizeof is 4 * members"
    else
        echo "  FAIL ABI 32-bit: layout_assert32.c"; head -5 "$OUT/assert32.err"; rc=1
    fi
else
    echo "  SKIP ABI 32-bit: this gcc cannot target -m32 (the cross builds cover the real shape)"
fi
exit $rc
