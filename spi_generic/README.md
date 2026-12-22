# spi_generic

`spi_fpga` rebuilt on the generic SPI IP in [`../Refactor/rtl`](../Refactor/rtl).
Same board (DE10-Standard), same 16-bit CRC-3 frame, same keys and display.
The design document is [docs/SPI_Generic_Design.pdf](docs/SPI_Generic_Design.pdf).

| What changed | spi_fpga | spi_generic |
| --- | --- | --- |
| Duplex | half (MISO only read in frame 2) | full (both wires used in every frame) |
| Wait between frames | fixed 72 clocks (6 us) | none; answer queued with valid/ready |
| Layers | PHY + protocol fused in the handlers | IP PHY + protocol modules |
| CRC | `crc3_step` copied in 4 files | one `crc_parallel` module |
| Commands | start pulse, lost while busy | valid/ready, queued |
| SPI mode | mode 0 only | `SPI_MODE` 0..3 (same on both ends) |
| MISO when deselected | driven 0 | high-Z, shared pin with pull-up, CS1 slot |
| Reset | bridges per domain | bridges per domain, one module |
| SCLK | a clock (generated clock, multicycles) | data (slave oversamples at 50 MHz) |

## Files

| Path | What |
| --- | --- |
| `rtl/de10_spi_generic_top.v` | Board top: PLL, reset bridges, UI, master, slave, pins |
| `rtl/spi_gen_master_ctrl.v` | Master protocol: frames, checks, retries |
| `rtl/spi_gen_slave_core.v` | Slave protocol + 16 x 8 register file |
| `rtl/crc_parallel.v` | CRC generator / checker (one module) |
| `rtl/reset_bridge.v` | Async-assert, sync-release reset |
| `../Refactor/rtl/spi_ip_*.v` | The generic SPI IP (PHY) |
| `tb/tb_spi_generic.v` | System test, second slave on CS1, bus monitor |
| `quartus/` | Project, pins, SDC, PLL IP (copied from spi_fpga) |

## Run

```bash
scripts/run_sim.sh          # Icarus, all four SPI modes -> ALL MODES PASSED
scripts/synth_check.sh      # Verilator lint (4 modes) + Yosys, no latches
scripts/quartus_build.sh    # on the VM: full compile + timing summary
```

## Board

KEY0 reset (then boot read of F), KEY1 go, KEY2 latch SW[7:0], KEY3 one-shot fault.
SW[3:0] address, SW8 read/write, SW9 target slave (1 = empty CS1 slot -> E after 3 retries).
HEX5 d/E/r/W, HEX4 address, HEX3..2 data, HEX1 SPI mode, HEX0 target slave.
LEDR0 ok, LEDR1 error, LEDR2 busy, LEDR3 SW8, LEDR7:4 retries, LEDR8 fault armed, LEDR9 heartbeat.
GPIO_0[0..4] = SCLK, CS0_n, MOSI, MISO, CS1_n.
