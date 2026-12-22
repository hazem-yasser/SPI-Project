# ==============================================================================
# Makefile for SPI Master-Slave Project (Simulation & Synthesis Verification)
# ==============================================================================

SHELL := /usr/bin/env bash

.PHONY: all sim sim-ip sim-generic sim-fpga sim-trim sim-simple synth synth-generic synth-fpga clean help

all: sim synth

## Run all RTL simulations (generic IP + all three designs)
sim: sim-ip sim-generic sim-fpga sim-trim sim-simple
	@echo "============================================================"
	@echo " ALL SIMULATIONS PASSED"
	@echo "============================================================"

## Generic SPI IP: lint, synthesis and randomized loopback regression
sim-ip:
	bash Refactor/sim/run.sh

## spi_generic system testbench in all four SPI modes (61 checks each)
sim-generic:
	bash spi_generic/scripts/run_sim.sh

## Run DE10-Standard SPI FPGA full system testbench (30 checks)
sim-fpga:
	bash spi_fpga/scripts/run_sim.sh

## Run original modular SPI Trim Loader full testbench
sim-trim:
	bash spi_trim_loader/scripts/run_sim.sh

## Run SPI Trim Loader randomized clock-ratio boot testbench
sim-simple:
	bash spi_trim_loader/scripts/run_simple.sh

## Lint / synthesis / zero-latch checks on both FPGA tops
synth: synth-generic synth-fpga

synth-generic:
	bash spi_generic/scripts/synth_check.sh

synth-fpga:
	bash spi_fpga/scripts/synth_check.sh

## Remove generated simulation outputs and macOS metadata files
clean:
	rm -f spi_fpga/sim/*.vvp spi_fpga/sim/*.vcd spi_fpga/sim/*.log
	rm -f spi_trim_loader/sim/*.vvp spi_trim_loader/sim/*.vcd spi_trim_loader/sim/*.log
	rm -f spi_generic/sim/*.vvp spi_generic/sim/*.vcd spi_generic/sim/*.log
	rm -f Refactor/sim/*.vvp Refactor/sim/*.log Refactor/sim/*.stat
	find . -name '._*' -type f -delete

## Show available Make targets
help:
	@echo "Available targets:"
	@echo "  make all        - Run all simulations and Yosys synthesis check"
	@echo "  make sim        - Run every regression below"
	@echo "  make sim-ip     - Generic SPI IP: lint + synth + random loopback (Refactor)"
	@echo "  make sim-generic- Generic rebuild, all 4 SPI modes (spi_generic)"
	@echo "  make sim-fpga   - Run DE10-Standard FPGA system simulation (spi_fpga)"
	@echo "  make sim-trim   - Run SPI Trim Loader full simulation (spi_trim_loader)"
	@echo "  make sim-simple - Run SPI Trim Loader simple boot simulation"
	@echo "  make synth      - Verilator lint + Yosys zero-latch check (both FPGA tops)"
	@echo "  make clean      - Remove generated .vvp, .vcd, .log, and ._* files"
