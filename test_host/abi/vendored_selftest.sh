#!/bin/bash
# SPDX-License-Identifier: MIT
# The vendored-copy check, tested apart: abi/vendored.sh has to FAIL on every way a vendored copy can be out of step with the
# canonical headers (a header on one side only, in either direction, a header that differs, an empty or a missing directory,
# a variable that is set but empty), and to SKIP only when ESPM_VENDORED_DIR is not set at all.
# Usage: vendored_selftest.sh <outdir> [script under test, default abi/vendored.sh]
cd "$(dirname "$0")" || exit 2
mkdir -p "${1:?usage: vendored_selftest.sh <outdir> [script]}" || exit 2
OUT=$(cd "$1" && pwd)/vendored
rm -rf "$OUT"; mkdir -p "$OUT" || exit 2
T=${2:-./vendored.sh}; T="$(cd "$(dirname "$T")" && pwd)/$(basename "$T")"
CANON=$(cd ../../include && pwd)
total=0; failed=0

# expect <name> <wanted rc> <text the output must hold> -- <env command words>
expect() {
    local name=$1 want_rc=$2 want_text=$3 out rc
    shift 4
    out=$("$@" bash "$T" "$CANON" 2>&1); rc=$?
    total=$((total + 1))
    if [ "$rc" = "$want_rc" ] && printf '%s\n' "$out" | grep -qF -- "$want_text"; then
        echo "  ok   vendored check: $name"
    else
        failed=$((failed + 1)); echo "  FAIL vendored check: $name (rc=$rc, wanted rc=$want_rc with '$want_text')"
        printf '%s\n' "$out" | head -3 | sed 's/^/         | /'
    fi
}
copy() { rm -rf "$OUT/$1"; mkdir -p "$OUT/$1"; cp "$CANON"/*.h "$OUT/$1/"; }   # a fresh copy of the canonical headers

copy same
copy stale;   echo "/* a header the canonical directory no longer has */" > "$OUT/stale/espm_compress.h"
copy missing; rm -f "$OUT/missing/espm_reloc.h"
copy differs; echo "/* edited */" >> "$OUT/differs/espm_types.h"
mkdir -p "$OUT/emptydir"

expect "variable not set: SKIP, rc 0"                         0 "SKIP"                          -- env -u ESPM_VENDORED_DIR
expect "variable set but empty: FAIL"                         1 "set but empty"                 -- env ESPM_VENDORED_DIR=
expect "directory absent: FAIL"                               1 "not found"                     -- env ESPM_VENDORED_DIR="$OUT/absent"
expect "identical copy: ok"                                   0 "ok   vendored copy"            -- env ESPM_VENDORED_DIR="$OUT/same"
expect "a stale header only the copy holds: FAIL, named"      1 "espm_compress.h has no canonical" -- env ESPM_VENDORED_DIR="$OUT/stale"
expect "a header the copy lacks: FAIL, named"                 1 "espm_reloc.h is missing"       -- env ESPM_VENDORED_DIR="$OUT/missing"
expect "a header that differs: FAIL, named"                   1 "espm_types.h differs"          -- env ESPM_VENDORED_DIR="$OUT/differs"
expect "an empty directory: FAIL (every header missing)"      1 "is missing from the vendored copy" -- env ESPM_VENDORED_DIR="$OUT/emptydir"

echo "# vendored check: $total scenario(s), $failed failed"
[ "$failed" = 0 ]
