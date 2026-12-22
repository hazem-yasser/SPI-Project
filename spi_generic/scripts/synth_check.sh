#!/usr/bin/env bash
# Open-source checks before Quartus: Verilator lint + Yosys synthesis with a
# zero-latch assertion. Top: de10_spi_generic_top. Log: sim/synth_check.log
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IP="$(cd "${ROOT}/../Refactor/rtl" && pwd)"
LOG="${ROOT}/sim/synth_check.log"
mkdir -p "${ROOT}/sim"
SRCS=("${IP}/spi_ip_sync.v" "${IP}/spi_ip_master.v" "${IP}/spi_ip_slave.v" "${ROOT}"/rtl/*.v)

{
echo "=== Verilator lint (all 4 SPI modes) ==="
# Waived on purpose: SYNCASYNCNET (KEY0 and the reset bridge flops are used
# as async resets and as data, which is what a reset bridge is), TIMESCALEMOD.
for m in 0 1 2 3; do
    verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-UNUSEDSIGNAL \
        -Wno-UNUSEDPARAM -Wno-MULTITOP -Wno-TIMESCALEMOD -Wno-SYNCASYNCNET -GSPI_MODE=${m} --top-module de10_spi_generic_top \
        "${ROOT}/scripts/spi_pll_blackbox.v" "${SRCS[@]}"
    echo "mode ${m}: lint clean"
done

echo "=== Yosys synthesis + latch check ==="
READS="read_verilog \"${ROOT}/scripts/spi_pll_blackbox.v\";"
for f in "${SRCS[@]}"; do READS+=" read_verilog -DSYNTHESIS \"${f}\";"; done
yosys -q -p "
    ${READS}
    hierarchy -check -top de10_spi_generic_top;
    proc; opt; check -assert;
    select -assert-none t:\$dlatch t:\$adlatch t:\$dlatchsr t:\$sr;
    synth -top de10_spi_generic_top -flatten;
    tee -o /dev/stdout stat
"
echo "SYNTH CHECK PASSED (no latches, no check errors)"
} 2>&1 | tee "${LOG}"
grep -q "SYNTH CHECK PASSED" "${LOG}"
