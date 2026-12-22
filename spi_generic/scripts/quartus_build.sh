#!/usr/bin/env bash
# Full Quartus compile + timing summary (run on the EDA VM, not on the Mac).
# Needs the whole "SPI Project" folder: the qsf reads ../../Refactor/rtl.
# SPI mode: edit "set_parameter -name SPI_MODE 0" in quartus/de10_spi_generic.qsf
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
QDIR="$(cd "${SCRIPT_DIR}/../quartus" && pwd)"
cd "${QDIR}"

[ -f ../../Refactor/rtl/spi_ip_master.v ] || { echo "ERROR: ../../Refactor/rtl not found (copy the whole SPI Project folder)" >&2; exit 1; }

grep -n "SPI_MODE" de10_spi_generic.qsf
quartus_sh --flow compile de10_spi_generic

echo "================ fit summary ================"
sed -n '1,40p' output_files/de10_spi_generic.fit.summary || true
echo "================ timing (worst slack per clock) ================"
grep -A12 -E "Setup Summary|Hold Summary|Recovery Summary|Removal Summary" \
    output_files/de10_spi_generic.sta.rpt | head -80 || true
echo "Program the board with: quartus_pgm -m jtag -o \"p;output_files/de10_spi_generic.sof@2\""
