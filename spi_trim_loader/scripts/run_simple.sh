#!/usr/bin/env bash
set -euo pipefail

# Resolve project root directory regardless of caller working directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

SIM_DIR="${PROJECT_ROOT}/sim"
mkdir -p "${SIM_DIR}"

VVP_OUT="${SIM_DIR}/tb_spi_trim_simple.vvp"
VCD_OUT="${SIM_DIR}/tb_spi_trim_simple.vcd"
LOG_OUT="${SIM_DIR}/simple_sim.log"

# Pick an automatic random seed each run unless caller passes one as $1
SEED="${1:-$(( (RANDOM << 15) ^ RANDOM ^ $$ ))}"

echo "============================================================"
echo " Compiling Simple Random-Clock Boot TB (Icarus Verilog)"
echo "============================================================"
iverilog -g2001 -Wall \
    -o "${VVP_OUT}" \
    "${PROJECT_ROOT}/rtl/spi_trim_fsm.v" \
    "${PROJECT_ROOT}/rtl/spi_master_handler.v" \
    "${PROJECT_ROOT}/rtl/spi_trim_master.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_handler.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_core.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_model.v" \
    "${PROJECT_ROOT}/tb/tb_spi_trim_simple.v"

echo "============================================================"
echo " Running Simple Boot Simulation (SEED=${SEED})"
echo "============================================================"
(cd "${PROJECT_ROOT}" && vvp "${VVP_OUT}" +SEED="${SEED}") | tee "${LOG_OUT}"

if ! grep -q "STATUS : SIMPLE TEST PASSED" "${LOG_OUT}"; then
    echo "ERROR: Simple boot verification FAILED!"
    exit 1
fi

echo "============================================================"
echo " Simple Simulation Complete!"
echo "   VCD Waveform : ${VCD_OUT}"
echo "   Log Output   : ${LOG_OUT}"
echo "   Surfer View  : surfer \"${VCD_OUT}\" -c \"${PROJECT_ROOT}/scripts/tb_spi_trim_simple.cmd\""
echo "============================================================"
