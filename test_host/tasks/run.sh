#!/bin/bash
# SPDX-License-Identifier: MIT
# Host regression tests for the ESPM task, watchdog and registry paths.
# No board, no ESP-IDF. Usage: ./run.sh [outdir] [case]
#
#   ESPM_SRC=dir      sources under test (default ../../src). Point it at an export
#                     of an older commit to watch the tests go red:
#                       git archive <old> src include | tar -x -C /some/dir
#                       ESPM_SRC=/some/dir/src ESPM_INC=/some/dir/include ./run.sh
#   ESPM_INC=dir      public headers matching ESPM_SRC (default ../../include)
#   CASE_SETS="..."   groups to build (default: every group whose file exists):
#                     r2h2 r2m4 r2m5 r3m1 children load wdgrace nvsns teardown lifecycle region ownres
#   V=1               print the log of passing cases too
#
# espm_registry.c and espm_watchdog.c are compiled UNCHANGED. wrap_task_create and
# wrap_task_exit are cut out of espm_syscall.c between the first line of their caps
# and the closing brace of wrap_task_exit, so the test follows the tree it is given.
# The NVS wrappers (group nvsns) are cut out the same way, from the title of their
# section to the closing brace of wrap_nvs_del, and run over the model of NVS in sim.c.
cd "$(dirname "$0")" || exit 2
SRC=$(cd "${ESPM_SRC:-../../src}" && pwd) || exit 2
INC=$(cd "${ESPM_INC:-../../include}" && pwd) || exit 2
OUT="${1:-./out}"; mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
SETS=${CASE_SETS:-"r2h2 r2m4 r2m5 r3m1 children load wdgrace nvsns teardown lifecycle region ownres"}

DEFS=""
for s in $SETS; do
    [ -f "cases_$s.inc" ] && DEFS="$DEFS -DCASES_$(echo "$s" | tr a-z A-Z)"
done

awk '/^#define ESPM_TASK_STACK_MAX/{on=1} on{print} on&&/^static void wrap_task_exit\(void\)/{ex=1} ex&&/^}/{exit}' \
    "$SRC/espm_syscall.c" > "$OUT/task_wrappers.inc"
if ! grep -q 'wrap_task_create' "$OUT/task_wrappers.inc" || ! grep -q 'wrap_task_exit' "$OUT/task_wrappers.inc"; then
    echo "FAIL: wrap_task_create / wrap_task_exit not found in $SRC/espm_syscall.c"; exit 2
fi

# What the section holds (the helper that names the namespace included) is what the cases run. A section that is not found
# would leave the cases running nothing of the tree under test: that is a failure of the script, not an empty group.
awk '/^\/\* .*Module-private NVS storage/{on=1} on{print} on&&/^static int wrap_nvs_del\(/{ex=1} ex&&/^}/{exit}' \
    "$SRC/espm_syscall.c" > "$OUT/nvs_wrappers.inc"
for f in wrap_nvs_set wrap_nvs_get wrap_nvs_del; do
    if ! grep -q "$f" "$OUT/nvs_wrappers.inc"; then
        echo "FAIL: $f not found in the 'Module-private NVS storage' section of $SRC/espm_syscall.c"; exit 2
    fi
done

# espm_hwguard.h wants the SoC capability macros it reads (soc_caps.h on the board). This
# binary exercises none of them: every one the header names is given a harmless value.
SOCDEFS=""
for m in $(grep -o 'SOC_[A-Z0-9_]*' "$SRC/espm_hwguard.h" | sort -u); do
    case $m in
        SOC_HP_I2C_NUM) v=2;; SOC_UART_HP_NUM) v=3;; SOC_PCNT_UNITS_PER_GROUP) v=8;; *) v=1;;
    esac
    SOCDEFS="$SOCDEFS -D$m=$v"
done

# espm_registry_child_born is gone: nothing called it, and it cannot be made safe (a task created elsewhere may have run to its
# end before it is recorded, and one that cannot be recorded is left running unfollowed: see espm_registry_child_create). The
# cases cannot call a function that is no longer there, so this is a check apart, like the static ones of test_host/run.sh.
# The cases run whatever it says; it fails the script at the end.
gone_rc=0
if grep -nE 'espm_registry_child_born' "$SRC"/*.c "$SRC"/*.h "$INC"/*.h; then
    echo "FAIL static: espm_registry_child_born is still defined or declared (lines above)"; gone_rc=1
else
    echo "ok   static: espm_registry_child_born is gone from src/ and include/"
fi

CF="-std=gnu11 -g -O0 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable"
CF="$CF -include stubs/compat.h -Istubs -I$INC -I$SRC -DESPM_HWGUARD_HOST=1 -DGPIO_NUM_MAX=40 -DCONFIG_IDF_TARGET_ESP32=1 $SOCDEFS"

gcc $CF -c "$SRC/espm_registry.c" -o "$OUT/registry.o" || exit 2
gcc $CF -c "$SRC/espm_watchdog.c" -o "$OUT/watchdog.o" || exit 2
gcc $CF -c sim.c -o "$OUT/sim.o" || exit 2
gcc $CF $DEFS -DTASK_WRAPPERS_INC="\"$OUT/task_wrappers.inc\"" -DNVS_WRAPPERS_INC="\"$OUT/nvs_wrappers.inc\"" main.c \
    "$OUT/sim.o" "$OUT/registry.o" "$OUT/watchdog.o" -o "$OUT/t_tasks" || exit 2
"$OUT/t_tasks" "${2:-}"; rc=$?
[ "$gone_rc" = 0 ] || rc=1
exit $rc
