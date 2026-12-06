#!/bin/bash
# SPDX-License-Identifier: MIT
# Host tests for the store files of ESPM (buffer, persist, store wipe, certs).
# Each source is compiled verbatim into its own binary against fakes.c.
# Usage: ./run.sh [src-root]   (src-root: a copy of components/espm, for A/B runs)
cd "$(dirname "$0")" || exit 2
HERE=$PWD
ROOT="${1:-$(cd ../.. && pwd)}"
mkdir -p out
rc=0
for t in BUFFER PERSIST STORE CERTS; do
    gcc -std=gnu11 -Wall -Werror -g -D_GNU_SOURCE -DT_$t -DCONFIG_ESPM_BUF_MAX_ENTRIES=4 -DCONFIG_ESPM_BUF_MAX_PAYLOAD=64 -DCONFIG_ESPM_STORE_MAX_FILES=8 \
        -include ../stubs/hostcompat.h -Istubs -I../stubs -I"$ROOT/include" \
        -DSRC_ROOT="\"$ROOT\"" -o out/t_$t test_store.c fakes.c 2>&1 | head -30
    [ "${PIPESTATUS[0]}" = 0 ] || { echo "BUILD FAIL $t"; rc=2; continue; }
    echo "== $t"; (cd out && ./t_$t) || rc=1
done
exit $rc
