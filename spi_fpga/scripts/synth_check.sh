#!/usr/bin/env bash
set -euo pipefail

# Resolve project root directory regardless of caller working directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if ! command -v yosys >/dev/null 2>&1; then
    echo "ERROR: 'yosys' executable not found in PATH." >&2
    exit 1
fi

shopt -s nullglob
RTL_FILES=("${PROJECT_ROOT}"/rtl/*.v)
shopt -u nullglob

if [ "${#RTL_FILES[@]}" -eq 0 ]; then
    echo "ERROR: No Verilog RTL files found in ${PROJECT_ROOT}/rtl/*.v" >&2
    exit 1
fi

SIM_DIR="${PROJECT_ROOT}/sim"
mkdir -p "${SIM_DIR}"
LOG_OUT="${SIM_DIR}/synth_check.log"

echo "============================================================"
echo " Running Yosys Synthesis & Latch Check (top: de10_spi_top)"
echo "============================================================"

set +e
(
    cd "${PROJECT_ROOT}"
    yosys -p "
        read_verilog -lib /dev/fd/3;
        read_verilog -DSYNTHESIS rtl/*.v;
        hierarchy -check -top de10_spi_top;
        proc;
        opt;
        check -assert;
        stat;
        select -assert-none t:\$dlatch t:\$adlatch t:\$dlatchsr t:\$sr
    " 3<<'EOF'
(* blackbox *)
module spi_pll (
    input  wire refclk,
    input  wire rst,
    output wire outclk_0,
    output wire outclk_1,
    output wire locked
);
endmodule
EOF
) | tee "${LOG_OUT}"
YOSYS_RC=${PIPESTATUS[0]}
set -e

if [ "${YOSYS_RC}" -ne 0 ]; then
    echo "ERROR: Yosys synthesis / latch check FAILED (exit=${YOSYS_RC})!" >&2
    exit "${YOSYS_RC}"
fi

echo "============================================================"
echo " Yosys Synthesis Check Passed! (Zero latches, zero check errors)"
echo "   Log Output : ${LOG_OUT}"
echo "============================================================"
