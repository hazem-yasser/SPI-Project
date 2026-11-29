# ==============================================================================
# Makefile for SPI Master-Slave Project (Simulation & Synthesis Verification)
# ==============================================================================

SHELL := /usr/bin/env bash

.PHONY: all sim sim-fpga sim-trim sim-simple synth clean help

all: sim synth

## Run all RTL simulations (FPGA system + Trim Loader + Random Boot)
sim: sim-fpga sim-trim sim-simple
	@echo "============================================================"
	@echo " ALL SIMULATIONS PASSED"
	@echo "============================================================"

## Run DE10-Standard SPI FPGA full system testbench (30 checks)
sim-fpga:
	bash spi_fpga/scripts/run_sim.sh

## Run original modular SPI Trim Loader full testbench
sim-trim:
	bash spi_trim_loader/scripts/run_sim.sh

## Run SPI Trim Loader randomized clock-ratio boot testbench
sim-simple:
	bash spi_trim_loader/scripts/run_simple.sh

## Run Yosys synthesis & zero-latch structural check on de10_spi_top
synth:
	bash spi_fpga/scripts/synth_check.sh

## Remove generated simulation outputs and macOS metadata files
clean:
	rm -f spi_fpga/sim/*.vvp spi_fpga/sim/*.vcd spi_fpga/sim/*.log
	rm -f spi_trim_loader/sim/*.vvp spi_trim_loader/sim/*.vcd spi_trim_loader/sim/*.log
	find . -name '._*' -type f -delete

## Show available Make targets
help:
	@echo "Available targets:"
	@echo "  make all        - Run all simulations and Yosys synthesis check"
	@echo "  make sim        - Run all 3 Verilog testbenches (iverilog + vvp)"
	@echo "  make sim-fpga   - Run DE10-Standard FPGA system simulation (spi_fpga)"
	@echo "  make sim-trim   - Run SPI Trim Loader full simulation (spi_trim_loader)"
	@echo "  make sim-simple - Run SPI Trim Loader simple boot simulation"
	@echo "  make synth      - Run Yosys synthesis & zero-latch check (de10_spi_top)"
	@echo "  make clean      - Remove generated .vvp, .vcd, .log, and ._* files"
