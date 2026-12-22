#!/usr/bin/env bash
# Regression for the spi_ip soft IP: lint, synthesis check, loopback sims.
# Usage: ./run.sh            (needs iverilog; verilator and yosys optional)
set -euo pipefail
cd "$(dirname "$0")"

RTL="../rtl/spi_ip_sync.v ../rtl/spi_ip_master.v ../rtl/spi_ip_slave.v ../rtl/spi_ip_slave_sclk.v"
TB="../tb/tb_spi_ip.v"
fail=0

if command -v verilator >/dev/null; then
  for top in spi_ip_master spi_ip_slave spi_ip_slave_sclk; do
    if verilator --lint-only -Wall --top-module "$top" $RTL >lint_$top.log 2>&1; then
      echo "LINT  $top : clean"
    else
      echo "LINT  $top : WARNINGS (see sim/lint_$top.log)"; fail=1
    fi
  done
fi

if command -v yosys >/dev/null; then
  for top in spi_ip_master spi_ip_slave spi_ip_slave_sclk; do
    if yosys -p "read_verilog $RTL; synth -flatten -top $top; tee -o synth_$top.stat stat" >synth_$top.log 2>&1; then
      ffs=$(grep -E '[$]_(DFF|DFFE|SDFF|SDFFE|ALDFF)' synth_$top.stat | awk '{for (i=1;i<=NF;i++) if ($i ~ /^[0-9]+$/) s+=$i} END {print s+0}' || true)
      cells=$(awk '/^ +[0-9]+ +cells$/ {print $1; exit} /Number of cells:/ {print $NF; exit}' synth_$top.stat)
      echo "SYNTH $top : ok (${ffs} flops, ${cells:-?} generic cells, default parameters)"
    else
      echo "SYNTH $top : FAILED (see sim/synth_$top.log)"; fail=1
    fi
  done
fi

#      W  MISO_DLY SEED
cfgs=("8  0 1" "8  1 2" "16 0 3" "13 2 4" "8  0 5")
for c in "${cfgs[@]}"; do
  set -- $c
  n=W$1_D$2_S$3
  rm -f sim_$n.log
  { iverilog -g2005 -o tb_$n.vvp -Ptb_spi_ip.W=$1 -Ptb_spi_ip.MISO_DLY=$2 -Ptb_spi_ip.SEED=$3 $RTL $TB \
      && vvp -n tb_$n.vvp; } > sim_$n.log 2>&1 &     # independent runs, in parallel
done
wait
for c in "${cfgs[@]}"; do
  set -- $c
  n=W$1_D$2_S$3
  line=$(grep "TB_SPI_IP" sim_$n.log || true)
  echo "SIM   ${line:-TB_SPI_IP FAIL (no result line)}"
  echo "$line" | grep -q PASS || fail=1
  rm -f tb_$n.vvp
done
# Integration example: register-file slave driven by the master
iverilog -g2005 -o tb.vvp $RTL ../examples/spi_regs_slave.v ../tb/tb_spi_regs.v
line=$(vvp -n tb.vvp | grep "TB_SPI_REGS" || true)
echo "SIM   ${line:-TB_SPI_REGS FAIL (no result line)}"
echo "$line" | grep -q PASS || fail=1
rm -f tb.vvp

[ $fail -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
