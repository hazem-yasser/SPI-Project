# SPI Project — Design & FPGA Notes

> Running log of key digital design, SPI, and FPGA lessons learned across `spi_fpga` (DE10-Standard) and the earlier `spi_trim_loader`, which is no longer in this repository.

---

## 1. Keeping a Clock Ratio (e.g. `12 MHz : 1 MHz`) When Moving to an FPGA (`50 MHz`)

On the **DE10-Standard** (`Cyclone V 5CSXFC6D6F31C6`), the onboard clock is **`CLOCK_50` (`50 MHz`)**, whereas the original ASIC design assumed **`12 MHz`** (master) and **`1 MHz`** (slave).

You have **two clean ways** to preserve the exact SPI timing (`sclk = 500 kHz`, `WAIT_PROC = 6 us`):

1. **Option A — Cyclone V PLL IP (keeps `12 MHz` & `1 MHz` literally):**
   - Use Quartus's PLL IP to divide `CLOCK_50` (`50 MHz`) into `12 MHz` and `1 MHz` on dedicated global clock wires.
   - All counters (`sclk = 12 MHz / 24 = 500 kHz`, `WAIT_PROC_CYCLES = 72` = `6 us`) stay 100% unchanged.

2. **Option B — Scale the Master Divider & Wait Counters on `50 MHz` (no PLL needed):**
   - Keep everything running on `CLOCK_50` (`50 MHz`) and update parameters:
     - Divide `50 MHz` by `100` -> `sclk` is still **`500 kHz`** (same SPI bus speed).
     - Set `WAIT_PROC_CYCLES = 300` -> `300 / 50 MHz` = **`6 us`** (same wait window).
     - Or drive the slave's slow logic with a `1 MHz` **clock enable** (`1` pulse every `50` ticks of `50 MHz`).

---

## 2. Using Both `posedge sclk` and `negedge sclk` in an FPGA (`spi_rom_handler.v`)

### Why the slave uses both edges (SPI Mode 0: `CPOL = 0, CPHA = 0`)
- **Rising edge (`posedge sclk`) = Listen (Sample):** Sample incoming `mosi` and count bits.
- **Falling edge (`negedge sclk`) = Talk (Shift):** Put the next `miso` bit onto the wire so it sits steady for half an `sclk` cycle before the master reads it on the next rising edge.

### Is `posedge sclk` + `negedge sclk` impossible on an FPGA?
**No — it is NOT impossible, and it will compile and work:**
- The `posedge sclk` flip-flops (RX) and `negedge sclk` flip-flops (TX) barely interact directly, and at `500 kHz` (`1,000 ns` per half-cycle), a half-cycle path has huge timing margin (`1,000 ns` vs `~3 ns` FPGA delay).
- **The tradeoff:**
  - **If you keep `posedge`/`negedge sclk` inside the same FPGA:** Quartus sees `sclk` as a logic-generated clock, so you add a `create_generated_clock` constraint in the `.sdc` file (and `set_false_path` / `set_multicycle_path` if needed) so TimeQuest understands `sclk` is `500 kHz`.
  - **If you oversample with `CLOCK_50` (`50 MHz`):** Every flip-flop uses `always @(posedge CLOCK_50)` and watches `sclk`/`cs_n` via a 2-FF synchronizer + edge detect (`sclk_rise` / `sclk_fall`). Zero derived-clock `.sdc` rules, single clock domain, and `~40–60 ns` synchronizer delay is tiny compared to a `500–1000 ns` `sclk` half-period.

---
*(Add new design notes below as we build `spi_fpga`.)*
