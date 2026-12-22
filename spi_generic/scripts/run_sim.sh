#!/usr/bin/env bash
# Run the spi_generic system testbench in every SPI mode (or the ones given).
#   scripts/run_sim.sh            -> modes 0 1 2 3
#   scripts/run_sim.sh 2          -> mode 2 only
# Logs: sim/sim_mode<N>.log   Waves: sim/tb_spi_generic.vcd (last mode run)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IP="$(cd "${ROOT}/../Refactor/rtl" && pwd)"     # the shared generic SPI IP
SIM="${ROOT}/sim"
mkdir -p "${SIM}"

MODES=("$@")
[ "${#MODES[@]}" -eq 0 ] && MODES=(0 1 2 3)

SRCS=(
    "${IP}/spi_ip_sync.v" "${IP}/spi_ip_master.v" "${IP}/spi_ip_slave.v"
    "${ROOT}"/rtl/*.v
    "${ROOT}/tb/spi_pll_sim.v" "${ROOT}/tb/tb_spi_generic.v"
)

fail=0
for m in "${MODES[@]}"; do
    echo "============================================================"
    echo " SPI mode ${m}: compile + run"
    echo "============================================================"
    iverilog -g2005 -Wall -Wno-timescale -P "tb_spi_generic.SPI_MODE=${m}" \
        -o "${SIM}/tb_mode${m}.vvp" "${SRCS[@]}"
    (cd "${ROOT}" && vvp -n "${SIM}/tb_mode${m}.vvp") > "${SIM}/sim_mode${m}.log" 2>&1 || true
    if grep -q "STATUS *: ALL TESTS PASSED" "${SIM}/sim_mode${m}.log"; then
        grep -E "Checks|errors|Frames|Sim time|STATUS" "${SIM}/sim_mode${m}.log"
    else
        fail=1
        grep -E "FAIL|MON|STATUS" "${SIM}/sim_mode${m}.log" | head -40
    fi
done

echo "============================================================"
if [ "${fail}" -eq 0 ]; then
    echo " ALL MODES PASSED (${MODES[*]})"
else
    echo " SOME MODES FAILED"
    exit 1
fi
