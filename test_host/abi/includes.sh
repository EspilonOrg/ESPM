#!/bin/bash
# SPDX-License-Identifier: MIT
# Include guards of the public headers. Usage: ./includes.sh [include_dir [outdir]]
#   ESPM_INCLUDES_RECORD=1   write includes.golden from the headers instead of checking it
# Host only: it compiles the headers, it does not run anything on a board.
#
# In the 1.x series the #include lines of a public header only grow. A line that goes breaks the build of an
# integrator that took a type from it, and the host suites cannot see that, because the sources they compile
# include what they need themselves: that is how espm_reloc.h lost "espm_types.h" once, and only the ESP-IDF
# builds said so. Three checks:
#   golden   the include list of every public header is the one recorded in includes.golden
#   alone    every public header compiles by itself (no exemption)
#   espm.h   a module that includes espm.h alone has bool, size_t and the fixed-width integer types: the three
#            #include lines of espm_module.h are the contract that protects the modules
HERE=$(cd "$(dirname "$0")" && pwd) || exit 2
INC=$(cd "${1:-$HERE/../../include}" && pwd) || { echo "  FAIL includes: no include directory"; exit 2; }
OUT="${2:-$HERE/../out}/includes"; mkdir -p "$OUT" || exit 2
cd "$HERE" || exit 2
export LC_ALL=C
rc=0

# One line per header, in name order: "name: <first include> <second include> ...".
list() {
    for h in "$INC"/*.h; do
        printf '%s:' "$(basename "$h")"
        sed -nE 's/^[[:space:]]*#[[:space:]]*include[[:space:]]*([<"][^>"]+[>"]).*/ \1/p' "$h" | tr -d '\n'
        echo
    done
}
list > "$OUT/includes.now"

if [ -n "$ESPM_INCLUDES_RECORD" ]; then
    cp "$OUT/includes.now" includes.golden || exit 2
    echo "  recorded includes.golden: $(wc -l < includes.golden) public headers"
    exit 0
fi

# 1. golden
if diff -u includes.golden "$OUT/includes.now" > "$OUT/includes.diff"; then
    echo "  ok   includes: the include lines of the $(wc -l < includes.golden) public headers are the recorded ones"
else
    echo "  FAIL includes: the include lines of a public header changed (a removed line breaks integrators in 1.x):"
    sed 's/^/       /' "$OUT/includes.diff" | head -20
    echo "       a meant change (an added include; a removal is for 2.0.0): re-record with ESPM_INCLUDES_RECORD=1 and review the golden"
    rc=1
fi

# 2. alone
n=0; bad=0
for h in "$INC"/*.h; do
    b=$(basename "$h"); n=$((n + 1))
    if ! printf '#include "%s"\n' "$b" | gcc -std=gnu11 -fsyntax-only -Wall -Werror -x c -I"$HERE/../stubs" -I"$INC" - 2> "$OUT/alone-$b.err"; then
        echo "  FAIL alone: $b does not compile by itself:"; head -3 "$OUT/alone-$b.err" | sed 's/^/       /'
        bad=$((bad + 1))
    fi
done
if [ "$bad" = 0 ]; then echo "  ok   alone: each of the $n public headers compiles by itself"; else rc=1; fi

# 3. espm.h alone, with the include directory as the only include path (as the module compiler of C3PO has it)
if gcc -std=gnu11 -fsyntax-only -Wall -Werror -I"$INC" probe_espm_h.c 2> "$OUT/probe.err"; then
    echo "  ok   espm.h: a module that includes espm.h alone has bool, size_t and the fixed-width integer types"
else
    echo "  FAIL espm.h: probe_espm_h.c does not compile with espm.h alone:"; head -4 "$OUT/probe.err" | sed 's/^/       /'
    rc=1
fi
exit $rc
