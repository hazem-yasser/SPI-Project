#!/usr/bin/env bash
set -euo pipefail

# Resolve project root directory regardless of caller working directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

LAUNCH_SURFER=0
for arg in "$@"; do
    case "${arg}" in
        --surfer)
            LAUNCH_SURFER=1
            ;;
        -h|--help)
            echo "Usage: $0 [--surfer]"
            echo "  --surfer   Launch Surfer waveform viewer after passing simulation"
            exit 0
            ;;
        *)
            echo "ERROR: Unknown option '${arg}'" >&2
            echo "Usage: $0 [--surfer]" >&2
            exit 1
            ;;
    esac
done

SIM_DIR="${PROJECT_ROOT}/sim"
mkdir -p "${SIM_DIR}"

VVP_OUT="${SIM_DIR}/tb_de10_spi.vvp"
VCD_OUT="${SIM_DIR}/tb_de10_spi.vcd"
LOG_OUT="${SIM_DIR}/sim.log"
SURF_STATE="${PROJECT_ROOT}/scripts/tb_de10_spi.surf.ron"

shopt -s nullglob
RTL_FILES=("${PROJECT_ROOT}"/rtl/*.v)
shopt -u nullglob

if [ "${#RTL_FILES[@]}" -eq 0 ]; then
    echo "ERROR: No Verilog RTL files found in ${PROJECT_ROOT}/rtl/*.v" >&2
    exit 1
fi

echo "============================================================"
echo " Compiling DE10-Standard SPI FPGA RTL + TB (Icarus Verilog)"
echo "============================================================"
iverilog -g2001 -Wall \
    -I "${PROJECT_ROOT}/rtl" \
    -o "${VVP_OUT}" \
    "${RTL_FILES[@]}" \
    "${PROJECT_ROOT}/tb/spi_pll_sim.v" \
    "${PROJECT_ROOT}/tb/tb_de10_spi.v"

echo "============================================================"
echo " Running Simulation (vvp)"
echo "============================================================"
set +e
(cd "${PROJECT_ROOT}" && vvp "${VVP_OUT}") | tee "${LOG_OUT}"
VVP_RC=${PIPESTATUS[0]}
set -e

if [ "${VVP_RC}" -ne 0 ]; then
    echo "ERROR: Simulation exited with non-zero status (${VVP_RC})!" >&2
    exit "${VVP_RC}"
fi

if ! grep -qE "STATUS[[:space:]]*:[[:space:]]*ALL TESTS PASSED" "${LOG_OUT}"; then
    echo "ERROR: Verification did NOT report ALL TESTS PASSED!" >&2
    exit 1
fi

echo "============================================================"
echo " Simulation Complete!"
echo "   VCD Waveform : ${VCD_OUT}"
echo "   Log Output   : ${LOG_OUT}"
echo "   Surfer View  : surfer \"${VCD_OUT}\" -s \"${SURF_STATE}\""
echo "============================================================"

if [ "${LAUNCH_SURFER}" -eq 1 ]; then
    if ! command -v surfer >/dev/null 2>&1; then
        echo "ERROR: 'surfer' executable not found in PATH." >&2
        exit 1
    fi
    surfer "${VCD_OUT}" -s "${SURF_STATE}" &
fi
