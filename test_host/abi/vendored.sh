#!/bin/bash
# SPDX-License-Identifier: MIT
# The vendored copy of the public headers (c3po compiles modules against it) against the canonical ones.
# Usage: ESPM_VENDORED_DIR=<dir> abi/vendored.sh <canonical include dir>
#
# The variable is the only switch. Not set at all: SKIP, rc 0 (this repository has no c3po next to it). Set to anything,
# empty included (ESPM_VENDORED_DIR=$NOT_DEFINED, an unset variable expanded by the caller), the check runs and the
# directory has to exist: a typo or an empty expansion must not turn the check off.
# The two directories must then hold the same set of *.h files, byte for byte. A header on ONE side only fails, as in the
# ABI guard of scripts/build_release.sh: a header removed here and still held by the copy, or added here and missing from it.
# One ok/FAIL line per problem. rc 0 or 1.
canon=${1:?usage: vendored.sh <canonical include dir>}
if [ -z "${ESPM_VENDORED_DIR+set}" ]; then
    echo "  SKIP vendored copy: ESPM_VENDORED_DIR is not set (no c3po next to this repository)"; exit 0
fi
vend=$ESPM_VENDORED_DIR
if [ -z "$vend" ]; then
    echo "  FAIL vendored copy: ESPM_VENDORED_DIR is set but empty (an unset variable expanded by the caller?)"; exit 1
fi
if [ ! -d "$vend" ]; then echo "  FAIL vendored header directory not found: $vend"; exit 1; fi

nh=0; nbad=0
for h in "$canon"/*.h; do
    [ -e "$h" ] || continue
    n=$(basename "$h")
    if [ ! -f "$vend/$n" ]; then echo "  FAIL vendored $n is missing from the vendored copy"; nbad=$((nbad + 1)); continue; fi
    nh=$((nh + 1))
    cmp -s "$h" "$vend/$n" || { echo "  FAIL vendored $n differs from the canonical one"; nbad=$((nbad + 1)); }
done
for v in "$vend"/*.h; do
    [ -e "$v" ] || continue
    n=$(basename "$v")
    [ -f "$canon/$n" ] || { echo "  FAIL vendored $n has no canonical counterpart (removed here, still held by the copy?)"; nbad=$((nbad + 1)); }
done
if [ "$nh" = 0 ] && [ "$nbad" = 0 ]; then echo "  FAIL vendored copy: no header found in $canon"; exit 1; fi
if [ "$nbad" = 0 ]; then echo "  ok   vendored copy: the same $nh header(s) on both sides, byte for byte"; exit 0; fi
exit 1
