#!/bin/bash
# SPDX-License-Identifier: MIT
# Host tests for ESPM. No board, no ESP-IDF. Usage: ./run.sh [outdir]
# One binary per target: the pin table is compile-time, per SoC.
cd "$(dirname "$0")" || exit 2
OUT="${1:-./out}"; mkdir -p "$OUT"
# ESPM_SYSCALL_SRC: run the whole battery against another copy of espm_syscall.c (mutation
# testing: a mutant is a copy with ONE guard removed, the test that must go red is named).
SRC="${ESPM_SYSCALL_SRC:-../src/espm_syscall.c}"
# The SPI block of src/espm_syscall.c, cut out between its SPI-CORE markers and
# compiled VERBATIM against a fake driver (test_spi_review.h). Empty => the
# markers are gone and the build fails loudly.
SPI_INC="$(cd "$OUT" && pwd)/spi_core.inc"
awk '/SPI-CORE-BEGIN/{on=1} on{print} /SPI-CORE-END/{on=0}' "$SRC" > "$SPI_INC"
[ -s "$SPI_INC" ] || { echo "FAIL: SPI-CORE markers missing in espm_syscall.c"; exit 2; }
# Same for the ADC block (ADC-CORE markers).
ADC_INC="$(cd "$OUT" && pwd)/adc_core.inc"
awk '/ADC-CORE-BEGIN/{on=1} on{print} /ADC-CORE-END/{on=0}' "$SRC" > "$ADC_INC"
[ -s "$ADC_INC" ] || { echo "FAIL: ADC-CORE markers missing in espm_syscall.c"; exit 2; }
# TWAI / RMT / 1-Wire blocks and the espm_bus_driver_delete dispatch.
# Called WITHOUT $(...): an exit inside a command substitution only leaves the
# subshell, run.sh would go on and die later on a compile error nobody can read.
# The result path is returned in EXTRACTED; a missing/empty block exits rc=2 HERE.
EXTRACTED=""
extract() { # marker
    local inc; inc="$(cd "$OUT" && pwd)/$(echo "$1" | tr 'A-Z' 'a-z' | tr '-' '_').inc"
    awk -v m="$1" 'index($0, m "-BEGIN"){on=1} on{print} index($0, m "-END"){on=0}' "$SRC" > "$inc"
    if [ ! -s "$inc" ]; then echo "FAIL: $1-BEGIN/$1-END markers missing or block empty in src/espm_syscall.c"; exit 2; fi
    EXTRACTED="$inc"
}
extract TWAI-CORE;   TWAI_INC="$EXTRACTED"
extract RMT-CORE;    RMT_INC="$EXTRACTED"
extract OW-CORE;     OW_INC="$EXTRACTED"
# DAC / PWM / PCNT blocks
extract DAC-CORE;    DAC_INC="$EXTRACTED"
extract PWM-CORE;    PWM_INC="$EXTRACTED"
extract PCNT-CORE;   PCNT_INC="$EXTRACTED"
extract DRVDEL-CORE; DRVDEL_INC="$EXTRACTED"
extract GPIO-CORE;   GPIO_INC="$EXTRACTED"
extract ERRMAP-CORE; ERRMAP_INC="$EXTRACTED"
# slave roles + UART framing (the UART / I2C master wrappers live in their blocks: the role guard is there)
extract SPIS-CORE;   SPIS_INC="$EXTRACTED"
extract UARTX-CORE;  UARTX_INC="$EXTRACTED"
extract I2CS-CORE;   I2CS_INC="$EXTRACTED"
# name  GPIO_NUM_MAX  defines  forbidden-pin list (the audit table, written
# out independently of espm_hwguard.h so a wrong table turns the test red)
run() {
    local name=$1 max=$2 defs=$3 forb=$4
    gcc -std=gnu11 -Wall -Werror -g -pthread -include stubs/hostcompat.h -Istubs -I../include -I../src \
        -DSPI_CORE_INC="\"$SPI_INC\"" -DADC_CORE_INC="\"$ADC_INC\"" -DTWAI_CORE_INC="\"$TWAI_INC\"" -DRMT_CORE_INC="\"$RMT_INC\"" -DOW_CORE_INC="\"$OW_INC\"" -DDRVDEL_CORE_INC="\"$DRVDEL_INC\"" -DGPIO_CORE_INC="\"$GPIO_INC\"" -DERRMAP_CORE_INC="\"$ERRMAP_INC\"" -DDAC_CORE_INC="\"$DAC_INC\"" -DPWM_CORE_INC="\"$PWM_INC\"" -DPCNT_CORE_INC="\"$PCNT_INC\"" -DSPIS_CORE_INC="\"$SPIS_INC\"" -DUARTX_CORE_INC="\"$UARTX_INC\"" -DI2CS_CORE_INC="\"$I2CS_INC\"" -DESPM_HWGUARD_HOST=1 -DESPM_CONSOLE_UART_NUM=0 -DGPIO_NUM_MAX=$max $defs -DTARGET_NAME="\"$name\"" \
        -DFORBIDDEN="(const int[]){$forb}" -o "$OUT/t_$name" test_hw_guard.c stubs_link.c || return 2
    "$OUT/t_$name" || return $?
    gcc -std=gnu11 -Wall -Werror -g -include stubs/hostcompat.h -Istubs -I../include -I../src -DESPM_HWGUARD_HOST=1 -DGPIO_NUM_MAX=$max $defs ${TPB_XTRA:-} \
        -DTARGET_NAME="\"$name\"" -o "$OUT/tpb_$name" test_port_bounds.c stubs_link.c || return 2
    "$OUT/tpb_$name"
}
rc=0
# Wiring: the wrappers themselves cannot be built on the host (lwip, nimble,
# mbedtls...), so check by source order that each init wrapper calls its gate
# BEFORE touching the peripheral. Weaker than executing it: labelled as such.
wiring() {
    awk -v fn="$1" -v gate="$2" -v first="$3" '
        $0 ~ "^static (inline )?int " fn "\\(" {infn=1}
        infn && index($0, gate) {g=NR}
        infn && index($0, first) {f=NR; exit}
        END {exit !(g && f && g < f)}' "${4:-$SRC}" \
    && echo "  ok   wiring: $1 calls $2 before $3" \
    || { echo "  FAIL wiring: $1 does not call $2 before $3"; rc=1; }
}
echo "[w] syscall wiring (source order)"
wiring wrap_uart_init espm_hw_gate_uart uart_bring_up
wiring wrap_i2c_init  espm_hw_gate_i2c  i2c_bring_up
# The bring-up result of each init wrapper must go through
# espm_hw_init_result (which drops a claim this call took when it failed).
routed() {
    awk -v fn="$1" '
        $0 ~ "^static int " fn "\\(" {infn=1}
        infn && index($0, "espm_hw_init_result(") {ok=1}
        infn && /^}/ {exit}
        END {exit !ok}' $SRC \
    && echo "  ok   wiring: $1 routes bring-up through espm_hw_init_result" \
    || { echo "  FAIL wiring: $1 does not use espm_hw_init_result"; rc=1; }
}
routed wrap_uart_init
routed wrap_i2c_init
# every transfer wrapper checks possession BEFORE touching the
# peripheral.
wiring wrap_uart_write espm_hw_io_check uart_write_bytes
wiring wrap_uart_read  espm_hw_io_check uart_read_bytes
wiring wrap_i2c_write  espm_hw_io_check i2c_cmd_link_create
wiring wrap_i2c_read   espm_hw_io_check i2c_cmd_link_create
# SPI master, UART write with timeout, I2C combined transfer. Same
# weak (source-order) proof: the real driver calls are not compiled here.
wiring wrap_spi_init            espm_hw_gate_spi           spi_bring_up
wiring wrap_spi_transfer        espm_hw_spi_check_transfer spi_device_queue_trans
wiring wrap_uart_write_timeout  espm_hw_io_check           uart_tx_chars
wiring wrap_i2c_xfer            espm_hw_i2c_check_xfer     i2c_cmd_link_create
routed wrap_spi_init
# Review fixes, source order (weak, the real driver is faked above): in
# wrap_spi_transfer the module's tx is copied BEFORE the lock is taken and
# rx AFTER it is released; possession is re-checked after the take.
wiring wrap_spi_transfer "memcpy(dma_tx, tx" "xSemaphoreTake(s_spi_lock"
wiring wrap_spi_transfer "xSemaphoreGive(s_spi_lock" "memcpy(rx, dma_rx"
wiring wrap_spi_transfer "locked = true" "spi_get_device("
# ADC. Source-order wiring (weak), the driver calls are faked above.
wiring wrap_adc_init        espm_hw_gate_adc_x         adc_bring_up
wiring adc_read_common      espm_hw_adc_check_read     adc_oneshot_read
wiring espm_hw_gate_adc_x   "espm_pin_allowed(espm_adc_pin" espm_registry_bus_claim ../src/espm_hwguard.h
routed wrap_adc_init
# espm_bus_driver_delete must route the ADC bus type to the unit teardown.
if awk '/^int espm_bus_driver_delete/{f=1} f&&/case ESPM_BUS_ADC:/{c=1} f&&c&&/return adc_bus_teardown\(index\)/{ok=1} f&&/^}/{exit} END{exit !ok}' "$SRC"
then echo "  ok   wiring: espm_bus_driver_delete routes ESPM_BUS_ADC to adc_bus_teardown"
else echo "  FAIL wiring: espm_bus_driver_delete does not route ESPM_BUS_ADC"; rc=1; fi
# same weak (source-order) proofs for the TWAI / RMT / 1-Wire wrappers.
wiring wrap_twai_init        espm_hw_gate_twai_x        twai_bring_up
wiring wrap_rmt_tx_init      espm_hw_gate_rmt_tx_x      rmt_tx_bring_up
wiring wrap_rmt_rx_init      espm_hw_gate_rmt_rx_x      rmt_rx_bring_up
wiring wrap_onewire_init     espm_hw_gate_onewire_x     onewire_bring_up
routed wrap_twai_init
routed wrap_rmt_tx_init
routed wrap_rmt_rx_init
routed wrap_onewire_init
wiring wrap_twai_send        espm_hw_io_check           twai_transmit_v2
wiring wrap_twai_recv        espm_hw_io_check           twai_receive_v2
wiring wrap_twai_get_status  espm_hw_io_check           twai_get_status_info_v2
wiring wrap_twai_recover     espm_hw_io_check           twai_initiate_recovery_v2
wiring wrap_rmt_tx_symbols   espm_hw_io_check           rmt_transmit
wiring wrap_rmt_rx_symbols   espm_hw_io_check           rmt_receive
wiring ow_enter              espm_hw_io_check           xSemaphoreTake
# possession is checked a SECOND time once the resource lock is ours
relock() {
    awk -v fn="$1" -v lk="$2" '
        $0 ~ "^static int " fn "\\(" {infn=1}
        infn && index($0, lk) && !l {l=NR}
        infn && l && NR > l && index($0, "espm_hw_io_check(") {ok=1}
        infn && /^}/ {exit}
        END {exit !ok}' $SRC \
    && echo "  ok   wiring: $1 re-checks possession after taking $2" \
    || { echo "  FAIL wiring: $1 does not re-check possession after $2"; rc=1; }
}
relock wrap_twai_send        s_twai_txl
relock wrap_twai_recv        s_twai_rxl
relock wrap_twai_get_status  s_twai_txl
relock wrap_twai_recover     s_twai_txl
relock wrap_rmt_tx_symbols   s_rmt_txl
relock wrap_rmt_rx_symbols   s_rmt_rxl
relock ow_enter              s_ow_lock
# espm_bus_driver_delete routes each TWAI/RMT/1-Wire type to its own teardown, and its default is an ERROR
for pair in ESPM_BUS_TWAI:twai_bus_teardown ESPM_BUS_RMT_TX:rmt_tx_bus_teardown ESPM_BUS_RMT_RX:rmt_rx_bus_teardown ESPM_BUS_ONEWIRE:onewire_bus_teardown; do
    ty=${pair%%:*}; fn=${pair##*:}
    if awk -v ty="$ty" -v fn="$fn" '/^int espm_bus_driver_delete/{f=1} f&&index($0,"case " ty ":"){c=1} f&&c&&index($0,"return " fn "(index)"){ok=1} f&&/^}/{exit} END{exit !ok}' "$SRC"
    then echo "  ok   wiring: espm_bus_driver_delete routes $ty to $fn"
    else echo "  FAIL wiring: espm_bus_driver_delete does not route $ty"; rc=1; fi
done
if awk '/^int espm_bus_driver_delete/{f=1} f&&/default:/{d=1; next} f&&d&&/return 0;/{bad=1} f&&d&&/return -EINVAL;/{good=1} f&&/^}/{exit} END{exit !(good && !bad)}' "$SRC"
then echo "  ok   static: espm_bus_driver_delete default is -EINVAL, not 0"
else echo "  FAIL static: espm_bus_driver_delete default is not an error"; rc=1; fi
# the defaults are installed BEFORE the real wrappers overwrite them, or a default would win silently
if awk '/espm_syscall_defaults_install\(sys\)/{s=NR} /sys->twai_init +=/{t=NR} /sys->onewire_search_rom +=/{o=NR} END{exit !(s && t && o && s < t && s < o)}' "$SRC"
then echo "  ok   wiring: espm_syscall_defaults_install runs before the 14 TWAI / RMT / 1-Wire slots are assigned"
else echo "  FAIL wiring: TWAI / RMT / 1-Wire slots assigned before the defaults are installed"; rc=1; fi
# Static: the driver-removal calls of this group live ONLY in teardown functions (or the RX timeout cancel)
bad=$(awk '
    /^[a-z].*\(.*[^;]$/ && !/^(static )?(const|typedef|extern)/ {fn=$0}
    { line=$0; sub(/^[ \t]+/, "", line) }
    line ~ /^(\/\*|\*|\/\/)/ {next}
    /twai_driver_uninstall|rmt_del_channel|rmt_disable/ { if (fn !~ /teardown|cancel|rmt_chan_drop/) print NR ": " fn " :: " $0 }' $SRC)
if [ -z "$bad" ]; then echo "  ok   static: twai_driver_uninstall / rmt_del_channel / rmt_disable only in teardown, cancel or rmt_chan_drop"
else echo "  FAIL static: driver removal outside a teardown function:"; echo "$bad"; rc=1; fi
# errno: no literal -1 returned from the TWAI/RMT/1-Wire blocks
for inc in "$TWAI_INC" "$RMT_INC" "$OW_INC"; do
    if grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc" >/dev/null; then echo "  FAIL static: literal -1/-2 in $(basename "$inc")"; grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc"; rc=1
    else echo "  ok   static errno: no literal -1/-2 returned in $(basename "$inc")"; fi
done
# GPIO ABI: the constants test_gpio.h restates must still be the ones in espm.h
if grep -qE '^#define GPIO_INPUT +0$' ../include/espm.h && grep -qE '^#define GPIO_OUTPUT +1$' ../include/espm.h
then echo "  ok   espm.h still defines GPIO_INPUT 0 / GPIO_OUTPUT 1 (as test_gpio.h assumes)"
else echo "  FAIL espm.h GPIO_INPUT/GPIO_OUTPUT changed: test_gpio.h and the wrapper map must follow"; rc=1; fi
# DAC / PWM / PCNT. Same weak (source-order) proofs as TWAI/RMT/1-Wire, labelled as such.
wiring wrap_dac_init   espm_hw_gate_dac_x   dac_bring_up
wiring wrap_pwm_init   espm_hw_gate_pwm_x   pwm_bring_up
wiring wrap_pcnt_init  espm_hw_gate_pcnt_x  pcnt_bring_up
routed wrap_dac_init
routed wrap_pwm_init
routed wrap_pcnt_init
wiring wrap_dac_write      espm_hw_dac_check   dac_oneshot_output_voltage
wiring wrap_pwm_set_duty   espm_hw_pwm_check   ledc_set_duty
wiring wrap_pwm_stop       espm_hw_pwm_check   ledc_stop
wiring wrap_pcnt_get_count espm_hw_pcnt_check  pcnt_unit_get_count
wiring wrap_pcnt_clear     espm_hw_pcnt_check  pcnt_unit_clear_count
# possession is checked a SECOND time once the resource lock is ours, in EVERY transfer syscall
relock wrap_dac_write      s_dac_lock
relock wrap_pwm_set_duty   s_pwm_lock
relock wrap_pwm_stop       s_pwm_lock
relock wrap_pcnt_get_count "s_pcnt_lock[unit]"
relock wrap_pcnt_clear     "s_pcnt_lock[unit]"
for pair in ESPM_BUS_DAC:dac_bus_teardown ESPM_BUS_PWM:pwm_bus_teardown ESPM_BUS_PCNT:pcnt_bus_teardown; do
    ty=${pair%%:*}; fn=${pair##*:}
    if awk -v ty="$ty" -v fn="$fn" '/^int espm_bus_driver_delete/{f=1} f&&index($0,"case " ty ":"){c=1} f&&c&&index($0,"return " fn "(index)"){ok=1} f&&/^}/{exit} END{exit !ok}' "$SRC"
    then echo "  ok   wiring: espm_bus_driver_delete routes $ty to $fn"
    else echo "  FAIL wiring: espm_bus_driver_delete does not route $ty"; rc=1; fi
done
if awk '/espm_syscall_defaults_install\(sys\)/{s=NR} /sys->dac_init +=/{d=NR} /sys->pcnt_clear +=/{p=NR} END{exit !(s && d && p && s < d && s < p)}' "$SRC"
then echo "  ok   wiring: espm_syscall_defaults_install runs before the 8 DAC / PWM / PCNT slots are assigned"
else echo "  FAIL wiring: DAC / PWM / PCNT slots assigned before the defaults are installed"; rc=1; fi
for slot in dac_init dac_write pwm_init pwm_set_duty pwm_stop pcnt_init pcnt_get_count pcnt_clear; do
    grep -qE "sys->$slot +=  *wrap_$slot;" $SRC || { echo "  FAIL wiring: sys->$slot is not wired to wrap_$slot"; rc=1; }
done
# Static: the driver-removal calls of this group live ONLY in teardown functions (ledc_stop also in wrap_pwm_stop, by design)
bad=$(awk '
    /^[a-z].*\(.*[^;]$/ && !/^(static )?(const|typedef|extern)/ {fn=$0}
    { line=$0; sub(/^[ \t]+/, "", line) }
    line ~ /^(\/\*|\*|\/\/)/ {next}
    /dac_oneshot_del_channel|ledc_timer_pause|pcnt_unit_stop|pcnt_unit_disable|pcnt_del_unit|pcnt_del_channel/ { if (fn !~ /teardown/) print NR ": " fn " :: " $0 }
    /ledc_stop\(/ { if (fn !~ /teardown|wrap_pwm_stop/) print NR ": " fn " :: " $0 }
    /ledc_timer_config\(&tc\)/ && /deconfigure/ { }' $SRC)
# dac_oneshot_del_channel is also the rollback of a failed first output in dac_bring_up (the claimer's task, a handle THIS call just made)
bad=$(printf '%s\n' "$bad" | grep -v "dac_bring_up" | sed '/^$/d')
if [ -z "$bad" ]; then echo "  ok   static: dac/ledc/pcnt removal calls only in teardown functions (+ ledc_stop in wrap_pwm_stop, + rollback of a handle made by the same dac_bring_up call)"
else echo "  FAIL static: DAC/PWM/PCNT driver removal outside a teardown function:"; echo "$bad"; rc=1; fi
# the deconfigure of a timer must come after a pause in the same function
if awk '/^static int pwm_timer_teardown_locked/{f=1} f&&/ledc_timer_pause/{p=NR} f&&/\.deconfigure *= *true/{d=NR} f&&/^}/{exit} END{exit !(p && d && p < d)}' "$SRC"
then echo "  ok   static: pwm_timer_teardown_locked pauses the timer BEFORE deconfiguring it"
else echo "  FAIL static: timer deconfigure is not preceded by a pause"; rc=1; fi
# the PWM pool never names LEDC timer 0 (reserved to the camera): only LEDC_TIMER_0 + 1 + i
if grep -nE 'LEDC_TIMER_0[^ ]' $SRC | grep -v 'LEDC_TIMER_0 + ' | grep -q .; then echo "  FAIL static: LEDC_TIMER_0 used directly"; rc=1
else echo "  ok   static: LEDC_TIMER_0 is only used as the base of the pool offset (timer 0 reserved to the camera)"; fi
if grep -nE 'LEDC_AUTO_CLK' $SRC | grep -vE '^[0-9]+:\s*(/\*|\*|//)|never LEDC_AUTO_CLK' | grep -q .; then echo "  FAIL static: LEDC_AUTO_CLK used"; rc=1
else echo "  ok   static: LEDC_AUTO_CLK is never used (one clock source for every timer)"; fi
# errno: no literal -1/-2 returned from the DAC/PWM/PCNT blocks
for inc in "$DAC_INC" "$PWM_INC" "$PCNT_INC"; do
    if grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc" >/dev/null; then echo "  FAIL static errno: literal -1/-2 in $(basename "$inc")"; grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc"; rc=1
    else echo "  ok   static errno: no literal -1/-2 returned in $(basename "$inc")"; fi
done
# the DAC / PCNT IDF calls are behind the capability macros (never a chip name)
if grep -nE 'CONFIG_IDF_TARGET' "$DAC_INC" "$PCNT_INC" | grep -q .; then echo "  FAIL static: a chip name guards the DAC/PCNT blocks (use SOC_*_SUPPORTED)"; rc=1
else echo "  ok   static: DAC/PCNT blocks are guarded by SOC_DAC_SUPPORTED / SOC_PCNT_SUPPORTED, no chip name"; fi
# The shape of espm_sys_t against the recorded golden (abi/espm_sys_t.golden). It replaces the TWAI-RMT-OW-FORM and
# DAC-PWM-PCNT-FORM checks, which compared the working tree with HEAD: they could only say "unchanged since the last
# commit", and went red on any comment edit of a header.
bash abi/run.sh "$(cd "$OUT" && pwd)" || rc=1
# The #include lines of the public headers only grow in 1.x (golden), each header compiles by itself, and espm.h alone
# gives a module bool and the fixed-width integer types (abi/includes.sh says why).
echo "[inc] public header includes"
bash abi/includes.sh "$(cd ../include && pwd)" "$(cd "$OUT" && pwd)" || rc=1
# ── same weak (source-order) proofs as for the TWAI/RMT/1-Wire and DAC/PWM/PCNT blocks, labelled as such. ──
wiring wrap_i2c_slave_init   espm_hw_gate_i2c_slave_x   i2c_slave_bring_up
wiring wrap_spi_slave_init   espm_hw_gate_spi_slave_x   spi_slave_bring_up
wiring wrap_uart_init_ex     espm_hw_gate_uart_ex_x     uart_ex_bring_up
routed wrap_i2c_slave_init
routed wrap_spi_slave_init
routed wrap_uart_init_ex
wiring wrap_i2c_slave_set_response  espm_hw_io_check  i2c_slave_write_buffer
wiring wrap_i2c_slave_poll_write    espm_hw_io_check  i2c_slave_read_buffer
wiring wrap_spi_slave_arm           espm_hw_io_check  spi_slave_queue_trans
wiring wrap_spi_slave_poll_result   espm_hw_io_check  spi_slave_get_trans_result
wiring wrap_uart_send_break         espm_hw_io_check  uart_write_bytes_with_break
wiring wrap_uart_poll_event         espm_hw_io_check  xQueueReceive
# the role of a master wrapper is checked right after possession, before the peripheral is touched
wiring wrap_i2c_write    i2c_master_role_check  i2c_cmd_link_create
wiring wrap_i2c_read     i2c_master_role_check  i2c_cmd_link_create
wiring wrap_i2c_xfer     i2c_master_role_check  i2c_cmd_link_create
# The module's pointer is read BEFORE the lock and written AFTER its release
wiring wrap_i2c_slave_set_response "memcpy(tmp, data"      "xSemaphoreTake(s_i2c_lock"
wiring wrap_uart_send_break        "memcpy(tmp, data"      "xSemaphoreTake(s_uart_lock"
wiring wrap_spi_slave_arm          "memcpy(dma_tx, tx"     "xSemaphoreTake(s_spi_lock"
wiring wrap_i2c_slave_poll_write   "xSemaphoreGive(s_i2c_lock" "memcpy(buf, tmp"
wiring wrap_spi_slave_poll_result  "xSemaphoreGive(s_spi_lock" "memcpy(rx_buf, tmp"
wiring wrap_uart_poll_event        "xSemaphoreGive(s_uart_lock" "*evt_type = got"
# the waits are OUTSIDE the lock: the driver wait comes after the first give
wiring wrap_spi_slave_poll_result  "xSemaphoreGive(s_spi_lock" "spi_slave_get_trans_result("
wiring wrap_i2c_slave_poll_write   "xSemaphoreGive(s_i2c_lock" "i2c_slave_read_buffer("
wiring wrap_uart_poll_event        "xSemaphoreGive(s_uart_lock" "xQueueReceive(q, &ev"
# possession is checked a SECOND time once the resource lock is ours, in EVERY slave transfer syscall
relock wrap_i2c_slave_set_response  "xSemaphoreTake(s_i2c_lock"
relock wrap_i2c_slave_poll_write    "xSemaphoreTake(s_i2c_lock"
relock wrap_spi_slave_arm           "xSemaphoreTake(s_spi_lock[host]"
relock wrap_spi_slave_poll_result   "xSemaphoreTake(s_spi_lock[host]"
relock wrap_uart_send_break         "xSemaphoreTake(s_uart_lock"
relock wrap_uart_poll_event         "xSemaphoreTake(s_uart_lock"
relock wrap_uart_read               "xSemaphoreTake(s_uart_lock"
# the defaults are installed BEFORE the 9 slave-role and UART-framing slots are assigned, and each slot is wired to its wrapper
if awk '/espm_syscall_defaults_install\(sys\)/{s=NR} /sys->i2c_slave_init +=/{a=NR} /sys->uart_poll_event +=/{z=NR} END{exit !(s && a && z && s < a && s < z)}' "$SRC"
then echo "  ok   wiring: espm_syscall_defaults_install runs before the 9 slave-role and UART-framing slots are assigned"
else echo "  FAIL wiring: slave-role and UART-framing slots assigned before the defaults are installed"; rc=1; fi
for slot in i2c_slave_init i2c_slave_set_response i2c_slave_poll_write spi_slave_init spi_slave_arm spi_slave_poll_result uart_init_ex uart_send_break uart_poll_event; do
    grep -qE "sys->$slot +=  *wrap_$slot;" "$SRC" || { echo "  FAIL wiring: sys->$slot is not wired to wrap_$slot"; rc=1; }
done
# espm_bus_driver_delete routes UART / I2C / SPI to the role-aware teardowns (which reset the role at success)
for pair in ESPM_BUS_UART:uart_bus_teardown ESPM_BUS_I2C:i2c_bus_teardown ESPM_BUS_SPI:spi_bus_teardown; do
    ty=${pair%%:*}; fn=${pair##*:}
    if awk -v ty="$ty" -v fn="$fn" '/^int espm_bus_driver_delete/{f=1} f&&index($0,"case " ty ":"){c=1} f&&c&&index($0,"return " fn "(index)"){ok=1} f&&/^}/{exit} END{exit !ok}' "$SRC"
    then echo "  ok   wiring: espm_bus_driver_delete routes $ty to $fn"
    else echo "  FAIL wiring: espm_bus_driver_delete does not route $ty to $fn"; rc=1; fi
done
# the 3 init pre-checks of the role guard exist in the master AND slave bring-ups, before the first configuration call
wiring uart_bring_up  "s_uart[port].role != ESPM_ROLE_MASTER" uart_param_config
wiring i2c_bring_up   "s_i2c[port].role != ESPM_ROLE_MASTER"  i2c_param_config
wiring spi_bring_up   "s_spi_role[host] != ESPM_ROLE_MASTER"  spi_bus_initialize
wiring spi_slave_bring_up "s_spi[host].active"                spi_slave_initialize
# Static: the driver-removal calls of this group live ONLY in teardown functions
bad=$(awk '
    /^[a-z].*\(.*[^;]$/ && !/^(static )?(const|typedef|extern)/ {fn=$0}
    { line=$0; sub(/^[ \t]+/, "", line) }
    line ~ /^(\/\*|\*|\/\/)/ {next}
    /uart_driver_delete|i2c_driver_delete|spi_slave_free|spi_bus_free/ { if (fn !~ /teardown/) print NR ": " fn " :: " $0 }' "$SRC")
if [ -z "$bad" ]; then echo "  ok   static: uart_driver_delete / i2c_driver_delete / spi_slave_free / spi_bus_free only in *teardown functions (reached from espm_bus_driver_delete)"
else echo "  FAIL static: driver removal outside a teardown function:"; echo "$bad"; rc=1; fi
# The slave roles raise no ESPM_RES_* bit
if grep -nE 'espm_registry_resource_set\([^)]*ESPM_RES_(UART|I2C|SPI)' "$SRC" | grep -q .; then echo "  FAIL static: a slave-role family raises an ESPM_RES_* bit"; rc=1
else echo "  ok   static: no ESPM_RES_UART/I2C/SPI bit is raised (the bus table carries the possession)"; fi
# errno: no literal -1/-2 returned from the slave-role blocks
for inc in "$SPIS_INC" "$UARTX_INC" "$I2CS_INC"; do
    if grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc" | grep -q .; then echo "  FAIL static errno: literal -1/-2 in $(basename "$inc")"; grep -nE 'return -[12];|\? -[12] :|= -[12];' "$inc"; rc=1
    else echo "  ok   static errno: no literal -1/-2 in $(basename "$inc")"; fi
done
# no semaphore / queue handle inside a state struct that is memset (the same defect as in the TWAI/RMT/1-Wire states)
if awk '/typedef struct \{/{b=""; inb=1} inb{b=b $0 "\n"} /^\} (uart_port_state_t|i2c_port_state_t|spi_slave_state_t);/{inb=0; if (b ~ /SemaphoreHandle_t|StaticSemaphore_t/) bad=1} END{exit bad}' "$UARTX_INC" "$I2CS_INC" "$SPIS_INC"
then echo "  ok   static: no semaphore handle lives in a slave-role state struct (QueueHandle_t is created by the driver install each time)"
else echo "  FAIL static: a semaphore handle sits in a state struct that teardown memsets"; rc=1; fi
# SLAVE-FORM: ESPM_API_VERSION is 2, espm_module.h only gained lines (TWAI-RMT-OW-FORM above), the 9 slot lines are textually intact
if grep -qE '^#define ESPM_API_VERSION 2$' ../include/espm_module.h; then echo "  ok   SLAVE-FORM: ESPM_API_VERSION is 2"; else echo "  FAIL SLAVE-FORM: ESPM_API_VERSION is not 2"; rc=1; fi
for sl in "int (*i2c_slave_init)(int port, uint8_t addr7, int sda_pin, int scl_pin);" "int (*i2c_slave_set_response)(int port, const void *data, size_t len);" "int (*i2c_slave_poll_write)(int port, void *buf, size_t max, uint32_t timeout_ms);" "int (*spi_slave_arm)(int host, const void *tx, size_t tx_len, size_t rx_capacity);" "int (*uart_send_break)(int port, const void *data, size_t len, int break_bits);" "int (*uart_poll_event)(int port, uint8_t *evt_type, uint32_t timeout_ms);"; do
    grep -qF "$sl" ../include/espm_module.h || { echo "  FAIL SLAVE-FORM: slot signature changed: $sl"; rc=1; }
done
# vendored copy (c3po compiles modules against it): the same headers on both sides, byte for byte, as the ABI guard of
# scripts/build_release.sh requires. abi/vendored.sh says when the check runs (ESPM_VENDORED_DIR set, empty included), what
# makes it fail (a header on ONE side only, a header that differs, a missing directory) and why only an unset variable is a
# SKIP. The check is itself tested apart, against copies that are out of step in each way.
bash abi/vendored.sh ../include || rc=1
bash abi/vendored_selftest.sh "$(cd "$OUT" && pwd)" || rc=1
if grep -qE '^#include "soc/soc_caps.h"' ../src/espm_hwguard.h; then echo "  ok   STRENGTHENED static: espm_hwguard.h includes soc/soc_caps.h (SOC_DAC/PCNT macros)"; else echo "  FAIL STRENGTHENED static: espm_hwguard.h no longer includes soc/soc_caps.h: ESP32 would answer -ENOTSUP"; rc=1; fi
# DAC/PWM/PCNT capability macros as soc_caps.h gives them (SOC_*), and, SEPARATELY, the independent
# per-target expectation (X_*) the tests compare espm_hwguard.h against. DAC: esp32, s2.
# PCNT: all but the c3. LEDC channels / resolution bits: 8/20 esp32, 8/14 s2+s3, 6/14 c3, 6/20 c6.
L5_ESP32="-DSOC_DAC_SUPPORTED=1 -DSOC_PCNT_SUPPORTED=1 -DSOC_PCNT_UNITS_PER_GROUP=8 -DX_DAC_N=2 -DX_PCNT_N=4 -DX_LEDC_CH=8 -DX_LEDC_BITS=20"
L5_S3="-DSOC_PCNT_SUPPORTED=1 -DSOC_PCNT_UNITS_PER_GROUP=4 -DX_DAC_N=0 -DX_PCNT_N=4 -DX_LEDC_CH=8 -DX_LEDC_BITS=14"
L5_S2="-DSOC_DAC_SUPPORTED=1 -DSOC_PCNT_SUPPORTED=1 -DSOC_PCNT_UNITS_PER_GROUP=4 -DX_DAC_N=2 -DX_PCNT_N=4 -DX_LEDC_CH=8 -DX_LEDC_BITS=14"
L5_C3="-DX_DAC_N=0 -DX_PCNT_N=0 -DX_LEDC_CH=6 -DX_LEDC_BITS=14"
L5_C6="-DSOC_PCNT_SUPPORTED=1 -DSOC_PCNT_UNITS_PER_GROUP=4 -DX_DAC_N=0 -DX_PCNT_N=4 -DX_LEDC_CH=6 -DX_LEDC_BITS=20"
# slave-role capability macros as soc_caps.h gives them (SOC_*), and, SEPARATELY, the independent per-target
# expectation (X_*): HP I2C ports, HP UART ports, SoC SPI peripherals (3 = SPI3 exists). C6: SOC_I2C_NUM 2 and
# SOC_UART_NUM 3 but the extra one is LP, which the drivers refuse: only the HP count is a port a module may open.
L4_ESP32="-DSOC_HP_I2C_NUM=2 -DSOC_UART_HP_NUM=3 -DX_I2C_N=2 -DX_UART_N=3 -DX_SPI_PERIPH=3"
L4_S3="-DSOC_HP_I2C_NUM=2 -DSOC_UART_HP_NUM=3 -DX_I2C_N=2 -DX_UART_N=3 -DX_SPI_PERIPH=3"
L4_S2="-DSOC_HP_I2C_NUM=2 -DSOC_UART_HP_NUM=2 -DX_I2C_N=2 -DX_UART_N=2 -DX_SPI_PERIPH=3"
L4_C3="-DSOC_HP_I2C_NUM=1 -DSOC_UART_HP_NUM=2 -DX_I2C_N=1 -DX_UART_N=2 -DX_SPI_PERIPH=2"
L4_C6="-DSOC_HP_I2C_NUM=1 -DSOC_UART_HP_NUM=2 -DX_I2C_N=1 -DX_UART_N=2 -DX_SPI_PERIPH=2"
TPB_XTRA="-DX_ESP32=1 -DESPM_CONSOLE_TX_PIN=1 -DESPM_CONSOLE_RX_PIN=3 -DX_FW_PINS=1 -DESPM_MODEM_UART_NUM=1 -DESPM_MODEM_PIN_A=27 -DESPM_MODEM_PIN_B=26 -DESPM_MODEM_PIN_C=4 -DESPM_MODEM_PIN_D=23 -DESPM_MODEM_PIN_E=5 " run esp32      40 "-DCONFIG_IDF_TARGET_ESP32=1 $L5_ESP32 $L4_ESP32"    "6,7,8,9,10,11,24,28,29,30,31" || rc=1
run esp32_psram 40 "-DCONFIG_IDF_TARGET_ESP32=1 -DCONFIG_SPIRAM=1 $L5_ESP32 $L4_ESP32" "6,7,8,9,10,11,16,17,24,28,29,30,31" || rc=1
run esp32s3    49 "-DCONFIG_IDF_TARGET_ESP32S3=1 -DCONFIG_SPIRAM_MODE_OCT=1 $L5_S3 $L4_S3" "22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37" || rc=1
run esp32s3_quad 49 "-DCONFIG_IDF_TARGET_ESP32S3=1 $L5_S3 $L4_S3" "22,23,24,25,26,27,28,29,30,31,32" || rc=1
run esp32s2    47 "-DCONFIG_IDF_TARGET_ESP32S2=1 $L5_S2 $L4_S2"  "22,23,24,25,26,27,28,29,30,31,32" || rc=1
TPB_XTRA="-DX_C3=1" run esp32c3    22 "-DCONFIG_IDF_TARGET_ESP32C3=1 $L5_C3 $L4_C3"  "11,12,13,14,15,16,17" || rc=1
run esp32c6    31 "-DCONFIG_IDF_TARGET_ESP32C6=1 $L5_C6 $L4_C6"  "24,25,26,27,28,29,30" || rc=1
# DAC-PWM-PCNT-LINK: no reference to the DAC driver on a chip without a DAC, none to pcnt on the C3 (symbols of the host binaries)
# A binary that was not built proves nothing: it is a failure here, not a pass (these checks used to say "ok"
# on a missing file, because nm printed nothing).
for t in esp32s3 esp32s3_quad esp32c3 esp32c6; do
    if [ ! -x "$OUT/t_$t" ]; then echo "  FAIL DAC-PWM-PCNT-LINK: $OUT/t_$t was not built"; rc=1
    elif nm "$OUT/t_$t" | grep -q "dac_oneshot_"; then echo "  FAIL DAC-PWM-PCNT-LINK: t_$t references dac_oneshot_*"; rc=1
    else echo "  ok   DAC-PWM-PCNT-LINK: t_$t has no dac_oneshot_* symbol"; fi
done
if [ ! -x "$OUT/t_esp32c3" ]; then echo "  FAIL DAC-PWM-PCNT-LINK: $OUT/t_esp32c3 was not built"; rc=1
elif nm "$OUT/t_esp32c3" | grep -qE "pcnt_(new|del|unit)"; then echo "  FAIL DAC-PWM-PCNT-LINK: t_esp32c3 references pcnt_*"; rc=1
else echo "  ok   DAC-PWM-PCNT-LINK: t_esp32c3 has no pcnt_* driver symbol"; fi
if [ ! -x "$OUT/t_esp32" ]; then echo "  FAIL DAC-PWM-PCNT-LINK: $OUT/t_esp32 was not built"; rc=1
elif nm "$OUT/t_esp32" | grep -q "dac_oneshot_new_channel"; then echo "  ok   DAC-PWM-PCNT-LINK: t_esp32 references the DAC driver (the capability is really compiled in)"
else echo "  FAIL DAC-PWM-PCNT-LINK: t_esp32 has no DAC code"; rc=1; fi
# Slots nobody wired refuse with an error code (src/espm_syscall_defaults.c)
if [ -e test_syscall_defaults.c ]; then
    echo "[d] syscall defaults"
    gcc -std=gnu11 -Wall -Werror -g -I../include -I../src -o "$OUT/t_syscall_defaults" test_syscall_defaults.c \
        && "$OUT/t_syscall_defaults" || { echo "  FAIL test_syscall_defaults"; rc=1; }
fi
# hw_* syscalls (src/espm_hw.c) call the IDF drivers; checked against stubbed drivers and OpenSSL known answers
if [ -e test_hw_prims.c ] && echo '#include <openssl/evp.h>' | gcc -E - >/dev/null 2>&1; then
    for T in ESP32 ESP32S3; do
        echo "[h] hw primitives ($T)"
        gcc -std=gnu11 -Wall -Werror -g -DCONFIG_IDF_TARGET_$T=1 -Istubs_hw -I../include -o "$OUT/t_hw_$T" \
            test_hw_prims.c ../src/espm_hw.c -lcrypto \
            && "$OUT/t_hw_$T" || { echo "  FAIL test_hw_prims ($T)"; rc=1; }
    done
fi
# espm_sockaddr_t against the lwIP struct sockaddr_in (the syscalls hand the address to lwIP as is)
if [ -e test_sockaddr.c ]; then
    echo "[s] espm_sockaddr_t layout"
    LWIP_DIR="${ESPM_LWIP_DIR:-${IDF_PATH:-$HOME/esp-idf-espilon}/components/lwip/lwip/src/include/lwip}"
    if [ -f "$LWIP_DIR/sockets.h" ] && [ -f "$LWIP_DIR/inet.h" ]; then
        LWIP_INC="$(cd "$OUT" && pwd)/lwip_sockaddr.inc"
        { grep -m1 '^typedef u8_t sa_family_t;' "$LWIP_DIR/sockets.h"
          grep -m1 '^typedef u16_t in_port_t;' "$LWIP_DIR/sockets.h"
          awk '/^struct in_addr \{/{on=1} on{print} on&&/^\};/{on=0}' "$LWIP_DIR/inet.h"
          awk '/^struct sockaddr_in \{/{on=1} on{print} on&&/^\};/{on=0}' "$LWIP_DIR/sockets.h"; } > "$LWIP_INC"
        LWIP_DEF="-DLWIP_SOCKADDR_INC=\"$LWIP_INC\""
    else
        echo "  SKIP the lwIP headers are not under $LWIP_DIR: comparing against the restated layout only"
        LWIP_DEF="-DLWIP_SOCKADDR_RESTATED=1"
    fi
    gcc -std=gnu11 -Wall -Werror -g -I../include $LWIP_DEF -o "$OUT/t_sockaddr" test_sockaddr.c lwip_sockaddr.c \
        && "$OUT/t_sockaddr" || { echo "  FAIL test_sockaddr"; rc=1; }
fi
# Radio-side wrappers: each test_radio_<name>.c names the blocks it needs on a "CORE-BLOCKS:" line; run.sh cuts
# them out of src/espm_syscall.c and compiles them VERBATIM into that test, against fakes of the ESP-IDF drivers.
# A test with a "/* SANITIZE: address */" line is built and run under AddressSanitizer: the buffers it hands to a
# wrapper are heap blocks of exactly the size it passes, so a write past that size stops the run.
for t in test_radio_*.c; do
    [ -e "$t" ] || continue
    echo "[r] ${t%.c}"
    defs=""
    for blk in $(sed -n 's|^/\* CORE-BLOCKS: \(.*\) \*/$|\1|p' "$t"); do
        extract "$blk"
        defs="$defs -D$(echo "$blk" | tr 'a-z-' 'A-Z_')_INC=\"$EXTRACTED\""
    done
    san=""
    grep -q '^/\* SANITIZE: address \*/$' "$t" && san="-fsanitize=address -fno-omit-frame-pointer"
    if gcc -std=gnu11 -Wall -Werror -g $san -include stubs/hostcompat.h -Istubs -I../include -I../src -I. \
           -DCONFIG_NETWORK_WIFI=1 -DCONFIG_NETWORK_GPRS=1 -DCONFIG_ESP_MODEM_C_API_STR_MAX=128 $defs -o "$OUT/t_${t%.c}" "$t"
    then ASAN_OPTIONS=detect_leaks=0 "$OUT/t_${t%.c}" || rc=1
    else echo "  FAIL $t does not build"; rc=1; fi
done
# The modem wrappers keep CONFIG_ESP_MODEM_C_API_STR_MAX bytes on the stack of the calling module's task, and a Kconfig
# of esp_modem sets that number. The MODEMCAP block of src/espm_syscall.c refuses a value above the ceiling; it is cut out
# here and compiled with a value on each side of the ceiling, and with none.
extract MODEMCAP; CAP_INC="$EXTRACTED"
echo "[cap] modem buffer ceiling"
capcc() { gcc -std=gnu11 -fsyntax-only -x c "$@" "$CAP_INC" 2> "$OUT/modemcap.err"; }
for v in 128 256; do
    if capcc -DCONFIG_ESP_MODEM_C_API_STR_MAX=$v; then echo "  ok   modem buffer: $v bytes is accepted"
    else echo "  FAIL modem buffer: $v bytes is refused"; rc=1; fi
done
for v in 257 1024; do
    if capcc -DCONFIG_ESP_MODEM_C_API_STR_MAX=$v; then echo "  FAIL modem buffer: $v bytes builds, the ceiling is not enforced"; rc=1
    elif grep -q 'above the ceiling' "$OUT/modemcap.err"; then echo "  ok   modem buffer: $v bytes is refused by the _Static_assert"
    else echo "  FAIL modem buffer: $v bytes is refused, but not by the ceiling:"; head -3 "$OUT/modemcap.err"; rc=1; fi
done
if capcc; then echo "  FAIL modem buffer: builds with no value, the #error is gone"; rc=1
elif grep -q 'is not defined' "$OUT/modemcap.err"; then echo "  ok   modem buffer: no value is refused by the #error"
else echo "  FAIL modem buffer: no value is refused, but not by the #error:"; head -3 "$OUT/modemcap.err"; rc=1; fi
# The two suites that live in a directory of their own: tasks/ (the registry, the watchdog and task_create) and loader/
# (the ELF validator, the loader and the signature verifier). One command runs everything: a pin that only runs when
# someone remembers to start its script is not a pin, and these two held the cases of task_create and of the verifier
# key. Each gets an output directory under $OUT. A failure of either, a build error included, fails this script.
for sub in tasks loader; do
    echo "[$sub] $sub/run.sh"
    bash "$sub/run.sh" "$(cd "$OUT" && pwd)/$sub"
    sub_rc=$?
    if [ "$sub_rc" = 0 ]; then echo "  ok   $sub/run.sh passed"
    else echo "  FAIL $sub/run.sh failed (rc=$sub_rc)"; rc=1; fi
done
# The third one, store/ (buffer, persist, store wipe, certs). Its script takes a SOURCE root as argument, not an
# output directory, and builds into store/out (gitignored): it runs with no argument, on this tree. Same rule as above.
echo "[store] store/run.sh"
bash store/run.sh
store_rc=$?
if [ "$store_rc" = 0 ]; then echo "  ok   store/run.sh passed"
else echo "  FAIL store/run.sh failed (rc=$store_rc)"; rc=1; fi
echo "run.sh rc=$rc"; exit $rc
