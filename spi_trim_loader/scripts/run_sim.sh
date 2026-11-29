#!/usr/bin/env bash
set -euo pipefail

# Resolve project root directory regardless of caller working directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

SIM_DIR="${PROJECT_ROOT}/sim"
mkdir -p "${SIM_DIR}"

VVP_OUT="${SIM_DIR}/tb_spi_trim_top.vvp"
VCD_OUT="${SIM_DIR}/tb_spi_trim_top.vcd"
LOG_OUT="${SIM_DIR}/sim.log"

echo "============================================================"
echo " Compiling Modular SPI Trim Loader RTL + TB (Icarus Verilog)"
echo "============================================================"
iverilog -g2001 -Wall \
    -o "${VVP_OUT}" \
    "${PROJECT_ROOT}/rtl/spi_trim_fsm.v" \
    "${PROJECT_ROOT}/rtl/spi_master_handler.v" \
    "${PROJECT_ROOT}/rtl/spi_trim_master.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_handler.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_core.v" \
    "${PROJECT_ROOT}/rtl/spi_rom_model.v" \
    "${PROJECT_ROOT}/tb/tb_spi_trim_top.v"

echo "============================================================"
echo " Running Simulation (vvp)"
echo "============================================================"
(cd "${PROJECT_ROOT}" && vvp "${VVP_OUT}") | tee "${LOG_OUT}"

if ! grep -q "STATUS                   : ALL TESTS PASSED" "${LOG_OUT}"; then
    echo "ERROR: Verification did NOT report ALL TESTS PASSED!"
    exit 1
fi

echo "============================================================"
echo " Simulation Complete!"
echo "   VCD Waveform : ${VCD_OUT}"
echo "   Log Output   : ${LOG_OUT}"
echo "============================================================"
