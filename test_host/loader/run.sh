#!/bin/bash
# SPDX-License-Identifier: MIT
# Host regression tests for the ESPM ELF validator, loader and signature verifier.
# No board, no ESP-IDF. Usage: ./run.sh [outdir]
#
#   ESPM_SRC=dir      sources under test (default ../../src). Point it at an
#                     export of an older commit to watch the tests go red:
#                       git archive <old> src include | tar -x -C /tmp/old
#                       ESPM_SRC=/tmp/old/src ESPM_INC=/tmp/old/include ./run.sh
#   ESPM_INC=dir      public headers matching ESPM_SRC (default ../../include)
#   CASE_SETS="..."   groups to build (default: every group whose file exists):
#                     layout elf reqapi symbols rela zero reloc strtab limit verify
#                     ("limit" is built apart, with a data limit of 10000 bytes;
#                     "verify" is verify.c, a binary of its own)
#   V=1               print the log of passing cases too
#
# One binary per architecture: the loader picks its relocation engine and its
# machine check at compile time.
cd "$(dirname "$0")" || exit 2
SRC=$(cd "${ESPM_SRC:-../../src}" && pwd) || exit 2
INC=$(cd "${ESPM_INC:-../../include}" && pwd) || exit 2
OUT="${1:-./out}"; mkdir -p "$OUT"
SETS=${CASE_SETS:-"layout elf reqapi symbols rela zero reloc strtab limit verify"}
CC=${CC:-gcc}
CF="-std=gnu11 -g -O0 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable -Wno-pointer-sign -Istubs -I$INC -I$SRC -I."

DEFS=""; LIMIT=0; VERIFY=0
for s in $SETS; do
    if [ "$s" = verify ]; then [ -f verify.c ] && VERIFY=1; continue; fi
    if [ "$s" = limit ];  then [ -f cases_limit.inc ] && LIMIT=1; continue; fi
    [ -f "cases_$s.inc" ] && DEFS="$DEFS -DCASES_$(echo "$s" | tr a-z A-Z)"
done

rc=0
if [ -n "$DEFS" ]; then
    "$CC" $CF -DCONFIG_IDF_TARGET_ARCH_RISCV=1 -DESPM_ARCH_NAME='"riscv"' $DEFS main.c -o "$OUT/t_loader_riscv" || exit 2
    "$CC" $CF -DESPM_ARCH_NAME='"xtensa"' $DEFS main.c -o "$OUT/t_loader_xtensa" || exit 2
    for a in riscv xtensa; do
        echo "[loader/$a]"; "$OUT/t_loader_$a" || rc=1
    done
fi
if [ "$LIMIT" = 1 ]; then
    # A data limit that is not a multiple of 4096, so that an alignment pad can cross
    # it (cases_limit.inc). The layout does not depend on the architecture: one binary.
    "$CC" $CF -DCONFIG_IDF_TARGET_ARCH_RISCV=1 -DESPM_ARCH_NAME='"riscv, limit 10000"' \
        -DCONFIG_ESPM_MAX_DATA_SIZE=10000 -DCONFIG_ESPM_MAX_CODE_SIZE=10000 \
        -DCASES_LIMIT main.c -o "$OUT/t_loader_limit" || exit 2
    echo "[loader/limit]"; "$OUT/t_loader_limit" || rc=1
fi
if [ "$VERIFY" = 1 ]; then
    # espm_verify.c is included whole, against models of the three mbedTLS calls (stubs/mbedtls/).
    "$CC" $CF verify.c -o "$OUT/t_verify" || exit 2
    echo "[verify]"; "$OUT/t_verify" || rc=1
fi
exit $rc
