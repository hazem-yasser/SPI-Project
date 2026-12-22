# SPI in Verilog: from a boot-time trim loader to reusable IP

[![CI](https://github.com/hazem-yasser/SPI-Project/actions/workflows/ci.yml/badge.svg)](https://github.com/hazem-yasser/SPI-Project/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
![Verilog-2005](https://img.shields.io/badge/HDL-Verilog--2005-orange)
![Cyclone V](https://img.shields.io/badge/FPGA-Cyclone%20V%20(DE10--Standard)-0071C5)

An SPI master and slave designed three times, each version fixing what the last one taught me.
It starts as a small ASIC-style block that loads a trim value at boot, becomes an interactive
FPGA demo with fault injection, and ends as a **generic, full-duplex SPI IP** with the same demo
rebuilt on top of it.

All three have CRC-protected transfers, automatic retry, explicit clock-domain crossing and
self-checking testbenches. Every regression runs in CI.

![Block diagram of the generic design](docs/images/spi_generic_block_diagram.png)

## The three designs

| | 1. [`spi_trim_loader`](spi_trim_loader) | 2. [`spi_fpga`](spi_fpga) | 3. [`spi_generic`](spi_generic) + [SPI IP](Refactor) |
| --- | --- | --- | --- |
| **Goal** | Load an 8-bit trim value from a slow ROM at reset | Read/write demo for the DE10-Standard, with faults on demand | Reusable IP, and the same demo rebuilt on it |
| **SPI** | Mode 0, half duplex | Mode 0, half duplex | Modes 0–3, full duplex, multiple slaves |
| **Slave clocking** | Clocked by SCLK, 1 MHz core | Clocked by SCLK, 1 MHz core | Oversampled at 50 MHz (SCLK-clocked variant also in the IP) |
| **Flow control** | Fixed 6 µs wait | Fixed 6 µs wait | valid/ready, no fixed wait |
| **MISO when idle** | Driven low | Driven low | High-Z shared bus with pull-up |
| **Verified by** | 54 simulated checks, 7.2–16.8 MHz clock sweep | 30 simulated checks through the board's pins, Quartus timing closure | 61 checks in each SPI mode, 2,000 random IP bursts |

**Short on time?** Look at the [SPI IP](Refactor/rtl), then
[the review that led to it](Refactor/REVIEW.md).

## How a transfer works

Every access is a 16-bit command frame followed by a 16-bit answer frame:

```text
 15      12  11  10             3  2     0
+----------+----+----------------+-------+
| ADDR [4] | RW |    DATA [8]    | CRC-3 |      CRC polynomial: x^3 + x + 1
+----------+----+----------------+-------+
```

The master accepts an answer only if the CRC is clean, the address and R/W bits echo the
question, and (on writes) the data echoes too. Otherwise it retries up to 3 times, then reports an error.

![Read of address 3, values from the simulation log](docs/images/spi_generic_waveform.png)

*Read of address 3. The slave can't answer a command it hasn't finished receiving, so the
answer arrives one frame later.*

## Engineering highlights

- **Protocol separated from the PHY.** In the first two designs, the CRC and framing lived
  inside the shift engine. The IP only moves words, so any protocol can sit on top.

  ![Before and after the split](docs/images/phy_protocol_split.png)

- **Two answers to the slave clocking problem.** A 1 MHz core can't oversample a 500 kHz SCLK, so
  the early slaves clock their shift registers from SCLK and pass one toggle flag and a stable
  frame across. With a fast clock, the new slave oversamples instead, and SCLK is plain data with
  no generated-clock constraints.
- **The weak points are written down.** [REVIEW.md](Refactor/REVIEW.md) lists
  findings by severity, including an unsynchronized reset release in the trim loader, a slave that
  relied on the master's timing, and commands dropped while busy.
  [OLD_DESIGNS_LIMITATIONS.md](docs/OLD_DESIGNS_LIMITATIONS.md) tracks how each was addressed.
- **Random testing found a real bug.** When the master changed SCLK polarity between bursts, it
  moved SCLK one clock before CS fell. The slave counted that as a data edge and shifted the
  whole frame by a bit. It's now fixed on both sides.
- **Faults are a feature of the demo.** A push button flips one MISO bit to show the retry
  recovering, and a switch in `spi_fpga` corrupts every answer to show the error path.

## Results

| What | Result |
| --- | --- |
| SPI IP, random master vs. 8 slaves (all modes, MSB/LSB first, 8/13/16-bit words) | 5 configurations × 400 bursts, all pass |
| `spi_generic` system test | 61 checks × 4 SPI modes, 0 errors |
| `spi_fpga` simulated through the board's pins (keys in, LEDs and 7-segment out) | 30 / 30 checks |
| `spi_trim_loader` clock corners, faults, mid-frame resets, unit tests | 54 / 54 checks |
| Verilator lint on the IP and `spi_generic` | Clean, with a few documented waivers |
| Yosys synthesis on both FPGA tops | No inferred latches |
| `spi_fpga` full Quartus compile (Cyclone V `5CSXFC6D6F31C6`) | Timing met in all 4 corners: worst setup slack +12.840 ns, worst hold +0.027 ns |

**Not done yet:** `spi_generic` has a Quartus project but hasn't been compiled in Quartus,
so it has no timing results.

## Run it

You need [Icarus Verilog](https://github.com/steveicarus/iverilog),
[Yosys](https://github.com/YosysHQ/yosys) and a recent [Verilator](https://github.com/verilator/verilator) (5.052 works; Ubuntu's packaged 5.032 is
too old for the IP lint). The [OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) bundles all three.

```bash
make all            # every simulation, lint and synthesis check
```

| Target | Runs |
| --- | --- |
| `make sim-ip` | SPI IP: lint, synthesis, random loopback |
| `make sim-generic` | `spi_generic` in SPI modes 0–3 |
| `make sim-fpga` | `spi_fpga` full-board testbench (simulation) |
| `make sim-trim` | `spi_trim_loader` full regression |
| `make sim-simple` | `spi_trim_loader` boot at a random clock frequency |
| `make synth` | Lint, synthesis and latch checks on the FPGA tops |

## Try it on a DE10-Standard

Open `spi_fpga/quartus/de10_spi_top.qpf` in Quartus Prime, compile, and program the board. A Signal
Tap file with 31 channels is included.

| Do this | Expected display |
| --- | --- |
| Press `KEY0` (reset) | `dF23`: the boot read of address F returned `0x23` |
| Set `SW[7:0]` = `A5`, press `KEY2` | Write data is latched |
| Set `SW[3:0]` = `3`, `SW8` = 0, press `KEY1` | `d3A5`: written and confirmed |
| Set `SW8` = 1, press `KEY1` | `d3A5`: read back |
| Press `KEY3`, then `KEY1` | Same data, with 1 retry on `LEDR[7:4]` |
| Set `SW9` = 1, press `KEY1` | `E` and `LEDR1`: gave up after 4 attempts |

`GPIO[3:0]` mirrors SCLK, CS, MOSI and MISO for a scope or logic analyzer.

<details>
<summary><b>Block diagram of <code>spi_fpga</code></b></summary>

![Block diagram of spi_fpga](docs/images/spi_fpga_block_diagram.png)

</details>

## Use the IP in your own design

The IP is plain Verilog-2005 with no vendor primitives. Add the files in
[`Refactor/rtl`](Refactor/rtl) and pick a block:

| Block | Use it when |
| --- | --- |
| [`spi_ip_master`](Refactor/rtl/spi_ip_master.v) | You talk to SPI devices. Mode, bit order, speed and chip select are set per burst. |
| [`spi_ip_slave`](Refactor/rtl/spi_ip_slave.v) | You are the SPI device and your clock is at least 8× SCLK. |
| [`spi_ip_slave_sclk`](Refactor/rtl/spi_ip_slave_sclk.v) | You are the SPI device and your clock is too slow to oversample. |

The [integration guide](Refactor/INTEGRATION_GUIDE.md) covers ports, timing, constraints and
templates, and there's a [register-file example](Refactor/examples/spi_regs_slave.v).

## Documentation

- [SPI Generic design report (PDF)](spi_generic/docs/SPI_Generic_Design.pdf)
- [SPI FPGA report (PDF)](spi_fpga/docs/SPI_FPGA_Report.pdf)
- Trim loader: [architecture and protocol](spi_trim_loader/docs/01_architecture_and_protocol.md),
  [CDC and clocking](spi_trim_loader/docs/02_cdc_and_clocking_deep_dive.md),
  [CRC-3 and verification](spi_trim_loader/docs/03_crc3_and_verification_guide.md),
  [testbench walkthrough](spi_trim_loader/docs/Verify.md)
- [Design notes](docs/DESIGN_NOTES.md) and [how the CI works](docs/CICD_GITHUB_ACTIONS.md)

```text
Refactor/          Generic SPI IP: RTL, testbenches, review, integration guide
spi_generic/       Demo rebuilt on the IP (RTL, testbench, Quartus project)
spi_fpga/          First DE10-Standard demo (RTL, testbench, Quartus project, Signal Tap)
spi_trim_loader/   Original boot-time trim loader (RTL, testbenches, docs)
docs/              Notes and images
```

## Author

**Hazem Yasser** ([@hazem-yasser](https://github.com/hazem-yasser)), ITI Intake 47.
Released under the [MIT License](LICENSE).
