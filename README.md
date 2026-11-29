# SPI Master–Slave System (RTL & DE10-Standard FPGA)

A complete **SPI Mode 0 (`CPOL=0, CPHA=0`)** dual-clock-domain Master–Slave design in Verilog HDL, featuring **CRC-3 error detection**, **automatic retry recovery**, **two-frame command/response protocol**, and a full **Terasic DE10-Standard (Cyclone V)** interactive FPGA implementation with **Signal Tap II** logic analyzer integration.

---

## What This Project Shows

1. **Two-Phase SPI Protocol (`12 MHz` Master ↔ `1 MHz` Slave, `500 kHz` `sclk`):**
   - **Frame 1 (`mosi`):** 16-bit command frame (`RW`, 4-bit `Addr`, 8-bit `WData`, 3-bit `CRC-3`).
   - **Processing Gap (`WAIT_PROC` = 6 µs):** Master releases `cs_n` while the `1 MHz` slave processes the read/write across the CDC boundary and prepares the response.
   - **Frame 2 (`miso`):** Master clocks out the 16-bit slave response (`Echo`, `8-bit RData`, `CRC-3`) and verifies CRC-3, automatically retrying up to `MAX_RETRIES = 3` times on corruption.
2. **Interactive DE10-Standard FPGA Hardware Demo (`spi_fpga/`):**
   - **Auto-Boot Self-Test:** Reads factory trim `0x23` from address `0xF` on reset (`HEX5..HEX2` shows `dF23`).
   - **Option A ("Latch then Go") Interactive Read/Write:** Latch 8-bit write data (`SW[7:0]` + `KEY[2]`), select 4-bit address (`SW[3:0]`) & mode (`SW[8]`), see a **live preview** on `HEX5..HEX2` (`r5  ` or `W5A7`), then fire with `KEY[1]`.
   - **Live Fault Injection & Recovery:** `KEY[3]` injects a single-shot MISO bit-flip (proves automatic retry recovery), while `SW[9]=1` injects continuous bit-flips (proves `E` CRC-error reporting after max retries).
   - **Cyclone V PLL + TimeQuest SDC + Signal Tap II:** Generates `12 MHz` & `1 MHz` from `CLOCK_50`, constrains `sclk` as a generated clock, and captures 31 internal + bus signals at `50 MHz`.

---

## Repository Structure

```text
.
├── .github/
│   └── workflows/
│       └── ci.yml                  # GitHub Actions CI (runs `make sim` & `make synth` on every push/PR)
├── docs/
│   ├── DESIGN_NOTES.md             # FPGA clocking, PLL vs divider, & dual-edge SCLK notes
│   └── CICD_GITHUB_ACTIONS.md      # Beginner-friendly guide to CI/CD, GitHub Actions, & YAML
├── spi_fpga/                       # Interactive DE10-Standard FPGA implementation
│   ├── rtl/                        # Synthesizable Verilog (de10_spi_top, PLL wrapper, FSM, handlers, debouncer, 7-seg)
│   ├── tb/                         # Self-checking FPGA system testbench (30 checks) & behavioral PLL model
│   ├── quartus/                    # Quartus Prime project (.qpf, .qsf, .sdc, .stp Signal Tap, Cyclone V PLL IP)
│   ├── scripts/                    # Simulation (`run_sim.sh`), Yosys check (`synth_check.sh`), Surfer layout
│   └── sim/                        # Simulation & synthesis logs/waveforms (generated locally, git-ignored)
├── spi_trim_loader/                # Original modular boot trim loader (ASIC-style 12 MHz / 1 MHz)
│   ├── rtl/                        # Modular Master & ROM Slave RTL
│   ├── tb/                         # Full (`tb_spi_trim_top.v`) & randomized boot (`tb_spi_trim_simple.v`) testbenches
│   ├── docs/                       # Protocol, CDC, CRC-3, verification guides, & Draw.io diagrams
│   ├── scripts/                    # Simulation runner scripts & SDC reference
│   └── sim/                        # Simulation outputs (generated locally, git-ignored)
├── Makefile                        # One-command simulation, synthesis check, and cleanup
├── .gitignore                      # Excludes local VM mounts, OS metadata, sim waves, & Quartus build caches
└── README.md                       # This file
```

---

## Quick Start (Simulation & Synthesis Check)

### Prerequisites
- **Icarus Verilog** (`iverilog` / `vvp`) — RTL simulation
- **Yosys** (`yosys`) — open-source synthesis & zero-latch verification *(optional for `sim`, required for `synth`)*
- **Surfer** *(optional)* — waveform viewer (`bash spi_fpga/scripts/run_sim.sh --surfer`)

### Run Commands
```bash
# Run everything (all 3 testbenches + Yosys synthesis/latch check)
make all

# Or run individual targets:
make sim          # Run all 3 simulations (spi_fpga + spi_trim_loader + simple boot)
make sim-fpga     # Run DE10-Standard interactive FPGA testbench (30 checks)
make sim-trim     # Run modular SPI trim loader testbench
make sim-simple   # Run randomized clock-ratio boot testbench
make synth        # Run Yosys synthesis & zero-latch assertion on de10_spi_top
make clean        # Delete generated .vvp, .vcd, .log, and ._* files
```

---

## Running on the DE10-Standard FPGA (Quartus Prime)

1. Open `spi_fpga/quartus/de10_spi_top.qpf` in **Intel Quartus Prime** (Standard Edition, Cyclone V `5CSXFC6D6F31C6`).
2. Compile the project (**Processing → Start Compilation**) to generate `output_files/de10_spi_top.sof`.
3. Program the board via **Programmer** or **Tools → Signal Tap Logic Analyzer** (`de10_spi_top.stp`).

### Board Controls (`de10_spi_top`)
| Input / Output | Function |
|---|---|
| `KEY[0]` | Active-low Reset (triggers auto-boot read of `0xF` → `dF23`) |
| `KEY[2]` | Latch 8-bit write data from `SW[7:0]` |
| `SW[3:0]` | 4-bit target RAM address (`0x0`–`0xF`) |
| `SW[8]` | Mode (`1` = Read, `0` = Write) |
| `KEY[1]` | **Go** — start SPI transaction |
| `KEY[3]` | Arm single-shot MISO bit-flip on attempt 0 (tests auto-retry recovery) |
| `SW[9]` | Continuous MISO bit-flip (`1` = force hard CRC error after 3 retries) |
| `HEX5..HEX2` | Live Preview (`r<Addr>` / `W<Addr><WData>`) or Result (`d<Addr><Data>` / `E<Addr><Data>`) |
| `LEDR[9:0]` | `[0]=valid`, `[1]=crc_err`, `[2]=busy`, `[3]=RW`, `[7:4]=retry_cnt`, `[8]=fault_active`, `[9]=heartbeat` |
| `GPIO[3:0]` | External probe mirror: `[0]=sclk`, `[1]=cs_n`, `[2]=mosi`, `[3]=miso_bus` |

---

## Automated Verification (GitHub Actions CI)

Every push and pull request automatically triggers [`.github/workflows/ci.yml`](.github/workflows/ci.yml), which installs `iverilog` and `yosys` on Ubuntu and runs `make sim` and `make synth`. See [`docs/CICD_GITHUB_ACTIONS.md`](docs/CICD_GITHUB_ACTIONS.md) for a full walkthrough.

---

## Author & License

- **Author:** Hazem Yasser ([@hazem-yasser](https://github.com/hazem-yasser))
- **License:** [MIT License](LICENSE) — free to use, study, and fork with attribution (`Copyright (c) 2026 Hazem Yasser`). If you build on or share this project, please fork this repository or credit the original repository.
