# Refactor: generic SPI soft IP

| Read | For |
| --- | --- |
| [REVIEW.md](REVIEW.md) | Review of the existing `spi_fpga` / `spi_trim_loader` RTL: findings with file:line links, what to keep, and how the old blocks map onto the new IP |
| [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md) | How to drop the IP into any design: which block to pick, what it expects from the system, ports, timing, templates, recipes, SDC, checklist |

## The IP

| Module | What it is |
| --- | --- |
| [rtl/spi_ip_master.v](rtl/spi_ip_master.v) | Full-duplex SPI master. Any mode, bit order, SCLK divider and CS chosen per burst; multi-word bursts; CS setup/hold/idle; MISO sample delay. valid/ready TX. |
| [rtl/spi_ip_slave.v](rtl/spi_ip_slave.v) | SPI slave, oversampled. Single clock domain, valid/ready TX with no lost words. Needs f_clk >= 8x f_SCLK. |
| [rtl/spi_ip_slave_sclk.v](rtl/spi_ip_slave_sclk.v) | SPI slave clocked by SCLK: the generic form of `spi_slave_handler`. For core clocks too slow to oversample. |
| [rtl/spi_ip_sync.v](rtl/spi_ip_sync.v) | Synchronizer used by the slaves (vendor CDC attributes in one place). |
| [examples/spi_regs_slave.v](examples/spi_regs_slave.v) | Example protocol layer: a 16x8 register file behind `spi_ip_slave`. |

Plain Verilog-2005 with no vendor primitives. Parameter mistakes stop
elaboration with a readable error.

## Check it

```bash
./sim/run.sh
```

This runs Verilator lint, Yosys synthesis, the randomized master-vs-8-slaves
loopback (all 4 modes, both slave types, MSB/LSB, W = 8/13/16) and the
register-file example. Expected last line: `ALL PASS`.
