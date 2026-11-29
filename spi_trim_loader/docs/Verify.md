Analyzed tb_spi_trim_top.v:L1-700
Analyzed tb_spi_trim_top.v:L701-1412
Analyzed spi_trim_fsm.v:L1-90
Analyzed spi_master_handler.v:L1-90
Analyzed spi_rom_handler.v:L1-90
Analyzed spi_rom_core.v:L1-90

Think of **RTL verification** as putting your chip on a virtual lab bench and trying to **break it on purpose before silicon tape-out**.

In RTL *design*, you focus on making the normal path work ("reset releases → read ROM → latch `trim_reg`").  
In *verification*, you assume bugs are hiding in timing edges, clock crossings, noise, reset timing, and parameter corners—so you build an automated test harness that drives ugly scenarios and checks every wire continuously.

Here is how to read [tb_spi_trim_top.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v) from a designer's perspective, mapped directly to standard verification concepts.

---

## 0. First Principles: The 4 Parts of a Self-Checking Testbench

Instead of having you stare at a waveform and visually judge "looks fine," [tb_spi_trim_top.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v) uses four verification building blocks:

1. **DUT (Device Under Test) + Multi-Instance Harness** ([lines 64–264](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L64-L264))  
   Because Verilog `parameter` values are fixed at compile time, one instance cannot test non-default configurations. So the testbench instantiates **four separate setups** in parallel:
   - `u_master` + `u_rom`: default chip (`TRIM_ADDR=4'hF`, `MAX_RETRIES=3`, `INIT_TRIM=8'hA5`).
   - `u_master_alt` + `u_rom_alt`: alternate parameters (`TRIM_ADDR=4'h5`, `MAX_RETRIES=1`) plus `#10.0` / `#15.0` ns wire delays modeling PCB/IO pad delay.
   - `u_master_zero` + `u_rom_zero`: extreme boundary parameters (`TRIM_ADDR=4'h0`, `MAX_RETRIES=0`, `CSS_CYCLES=1`, `CSH_CYCLES=1`, `WAIT_PROC_CYCLES=60`).
   - `u_mh_unit` + `u_rom_default` + `u_mh_clamp`: standalone submodule ("unit test") setup to test `spi_master_handler` and `spi_rom_model` directly without the top FSM in between.

2. **Stimulus & Fault Injection** ([lines 53–60](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L53-L60), [lines 539–703](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L539-L703))  
   Reusable Verilog `task`s sweep clock frequencies, shift clock phase, pulse `rst_n` asynchronously, and corrupt bits cleanly without causing multi-driver `X` contention.

3. **Continuous Protocol Monitors (Passive Checkers)** ([lines 335–534](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L335-L534))  
   Code that *never drives DUT inputs*—it just watches wires every single clock cycle and increments `proto_err_cnt` if a rule breaks at *any* instant.

4. **Scoreboard / Functional Pass-Fail Checks** ([lines 294–296](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L294-L296), [lines 1397–1407](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L1397-L1407))  
   Every test scenario explicitly compares actual outputs (`trim_reg`, `trim_valid`, `crc_err`, exact cycle count) against the expected answer and tallies `test_pass_cnt` / `test_fail_cnt`.

> [!NOTE]
> **Black-box vs. White-box Checking:**  
> Checking only top-level pins (`cs_n`, `sclk`, `trim_reg`) is **black-box** verification. Occasionally peeking inside submodules (e.g., `u_master.u_fsm.retry_cnt` or `u_rom.u_rom.rsp_frame_buf`) is **white-box** verification—used when external pins alone cannot tell *why* something happened (for example, proving a test actually failed 3 times before passing on attempt 4 rather than succeeding silently on attempt 1).

---

## A. Continuous Automated Monitors ([lines 335–534](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L335-L534))

### Why monitors exist (vs. just checking the final `trim_reg`)
Suppose a bug makes `sclk` have a 13/11 duty cycle, or leaves `mosi` changing *on* `posedge sclk` with zero hold time, or sends `t_CSS = 11` instead of `12`. In an ideal RTL simulation with zero wire delay, `trim_reg` might **still come out right**, hiding a real-hardware failure! Monitors catch illegal *intermediate* behavior on every cycle while `monitor_en == 1`.

1. **SPI Mode 0 Edge & Hold Stability** ([lines 335–351](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L335-L351), [lines 401–419](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L401-L419))
   - **Rule in SPI Mode 0:** Launch data on falling `sclk`, sample on rising `sclk`. Therefore data must already be settled before `posedge sclk` and **must stay unchanged** while `sclk == 1`.
   - **How it checks:** While `sclk == 0`, the monitor records `miso_pre_rise` and `mosi_pre_rise`. At `posedge sclk` it waits `#0.001` (`1 ps`—long enough for Verilog nonblocking `<=` assignments at that edge to settle) and verifies `rom_miso` and `mosi` did not flip right on the sampling edge. Then on every `clk` while `sclk == 1`, it re-checks stability.
   - **Real bug this catches:** Bit-15 zero-hold violations—e.g., if the ROM updated `miso` on the *first* `posedge sclk` instead of preloading `rsp_frame[15]` before the first rising edge (inside [spi_rom_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_rom_handler.v#L85-L90)).

2. **Bus Idle & Mutual Exclusion** ([lines 373–399](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L373-L399))
   - **Bus idle:** Whenever `cs_n == 1`, both `sclk == 0` and `rom_miso == 0` must hold (no floating/stray toggles driving other chips on a shared SPI bus).
   - **Mutual exclusion (`!(trim_valid && crc_err)`):** An **invariant** (a condition that must *never* be true at any cycle): the chip must never claim the data is both good (`trim_valid=1`) and corrupted (`crc_err=1`).

3. **Protocol Timing & Framing Stopwatch** ([lines 421–524](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L421-L524))
   - Acts like a hardware logic-analyzer checker written in Verilog. Counting `posedge clk` cycles directly on the external pins, it checks:
     - `t_CSS >= 12` (`cs_n` fall to 1st `sclk` rise)
     - Every `sclk` high phase = `12` `clk` cycles and low phase = `12` `clk` cycles (strict 50% duty cycle)
     - Exactly `16` `posedge sclk` edges inside every `cs_n = 0` frame
     - `t_CSH >= 12` (last `sclk` fall to `cs_n` rise)
     - `WAIT_PROC == 72` (`cs_n = 1` gap between Frame 1 and Frame 2)
     - Frame 1 captured `mosi` bits = `16'hF807` (`{4'hF, 1'b1, 8'h00, CRC3=3'b111}`)
     - Frame 2 captured `mosi` bits = `16'hFFFF` (important trick: driving all-`1`s guarantees `CRC3 != 3'b000` in [spi_master_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_master_handler.v#L9-L10), so the ROM will never mistake Frame 2 dummy traffic for a valid `16'h0000` Write frame!).

4. **Internal Handshake Invariants** ([lines 379–389](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L379-L389))
   - White-box check on the boundary between [spi_trim_fsm.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_trim_fsm.v) and [spi_master_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_master_handler.v):
     - `u_master.spi_start` may only assert when `u_spi_handler.spi_state == SPI_IDLE` (`2'd0`).
     - `u_master.spi_done` may only pulse when `u_fsm.state` is expecting a frame (`ST_TX_CMD` `3'd1` or `ST_RX_RSP` `3'd3`).

---

## B. The 6 Verification Suites (54 Functional Checks)

Instead of throwing random tests blindly, verification engineers build a **verification plan** where each suite targets a distinct category of risk:

### Suites 1 & 1B — PVT Corners × Data Matrix (17 checks, [lines 772–783](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L772-L783))
- **What "PVT Corner" means:** **P**rocess / **V**oltage / **T**emperature variations cause an uncalibrated on-chip `12 MHz` oscillator to run anywhere from `-40%` (`7.2 MHz`, slow) to `+40%` (`16.8 MHz`, fast).
- **Why sweep `phase_offset_ns` (`0..800 ns`)?** Because `clk` and `rom_clk` (`1.0 MHz`) come from **two independent oscillators** with no fixed phase relationship. Changing the start delay shifts where `cmd_tog` lands relative to `posedge rom_clk`, stress-testing our Clock-Domain Crossing (CDC) every `200 ns` across a `1000 ns` `rom_clk` period.
- **Why those 4 specific bytes (`8'h00`, `8'hFF`, `8'hA5`, `8'h5A`)?**
  - `8'h00`: proves the master doesn't confuse valid all-zero trim data with an uninitialized/errored frame.
  - `8'hFF`: catches stuck-high `miso` or failure to drop back to `0` after `cs_n=1`.
  - `8'hA5` (`1010_0101`) & `8'h5A` (`0101_1010`): classic alternating patterns that immediately expose bit-order bugs (MSB vs LSB) or off-by-1 shift errors.

### Suite 2 — Fault Injection & Retry Recovery (7 checks, [lines 788–885](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L788-L885))
- **How fault injection works cleanly:** Look at [lines 58–59](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L58-L59):
  ```verilog
  wire   rom_mosi    = mosi ^ fault_mosi_xor_mask;
  assign master_miso = fault_override_en ? fault_override_bit : (rom_miso ^ fault_xor_mask);
  ```
  XORing with `1` flips a single bit on the wire *in flight* without forcing/fighting the RTL flip-flop output.
- **What each sub-test proves:**
  - **2A, 2B, 2F (MISO bit flips):** Flips `DATA[7]`, `CRC3[0]` (the very last bit!), and `MSB[15]` (the very first bit, verifying preloading before the 1st clock edge). Proves the CRC-3 LFSR catches errors at *every* position in the 16-bit frame and recovers on retry `#1`.
  - **2G (MOSI bit flip in Frame 1):** Corrupts `MOSI[12]` going *to* the ROM. Proves the **ROM's own CRC checker** rejects the bad command and withholds updating `rsp_frame_buf`, forcing the master to time out verification and recover cleanly on retry `#1`.
  - **2C (`3` consecutive faults):** Boundary check for `MAX_RETRIES = 3`. Fails attempts 1, 2, 3 and passes on attempt 4 (`retry_cnt == 3`), proving there is no off-by-one bug that quits early at 2 retries.
  - **2D & 2E (Valid-CRC Spoofing):** *Subtle protocol bug check!* What if bus interference or a slave bug returns a frame with a **mathematically valid CRC**, but for the wrong address (`ADDR = 4'b1110`) or wrong command (`R/W = 1'b0`)? The testbench builds a spoofed valid-CRC packet using `tb_calc_crc3_13` ([lines 832–850](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L832-L850)) and verifies that `rx_frame_ok` in [spi_trim_fsm.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_trim_fsm.v#L90) catches the bad header and triggers a retry.

### Suite 3 — Persistent Error & Recovery (3 checks, [lines 890–920](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L890-L920))
- Holds `fault_xor_mask = 1` permanently across all 4 attempts (`1` initial + `3` retries).
- Proves the master doesn't loop forever (`crc_err == 1`, `trim_valid == 0`, `trim_reg == 8'h00`, `frame2_count == 4`), keeps `crc_err` latched cleanly in `ST_ERROR` even after the fault is removed (**3B**), and boots cleanly again once `rst_n` pulses.

### Suite 4 — Asynchronous Reset Stress (7 checks, [lines 925–1003](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L925-L1003))
- In real chips, power-on brownout or external `rst_n` does **not** wait politely for a frame to finish or for a `clk` edge.
- **4A, 4B, 4C:** Drop `rst_n = 0` at arbitrary fractional times mid-Frame-1, mid-`WAIT_PROC`, and mid-Frame-2, then check `#1.0` ns later—**before any clock edge arrives**—that outputs (`cs_n`, `sclk`, `trim_valid`, `crc_err`, `trim_reg`, `rom_miso`) immediately jump to safe values, and in **4B** that `cmd_tog == 0` and `rsp_frame_buf == 16'h0000` so old ROM data cannot bleed into the next boot.
- **4D:** Releases `rst_n = 1` just `0.5 ns` before `posedge clk` to stress-test the 2-FF `rst_sync` synchronizer ([spi_trim_fsm.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_trim_fsm.v#L85)) against asynchronous reset-release skew.

### Suite 5 — Clock Tolerance, Parameter Overrides, Delays & Exact Latency (14 checks, [lines 1008–1194](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L1008-L1194))
- **5A, 5B & 5I (ROM clock tolerance):** What if the external ROM's internal `1 MHz` clock is also off spec (`0.8 MHz` slow vs `16.8 MHz` fast master, or `1.3 MHz` fast vs `7.2 MHz` slow master)? **5I** sweeps 5 phases at the worst-case slow-ROM/fast-master ratio (`0.8 MHz` / `16.8 MHz`) to confirm `WAIT_PROC = 72` `clk` cycles still gives the ROM plenty of time to finish CDC + lookup.
- **5C & 5D (Delayed IO + Alt Parameters):** Tests `u_master_alt` (`TRIM_ADDR=4'h5`, `MAX_RETRIES=1`) with `#10.0` ns delay on `sclk/cs_n/mosi` and `#15.0` ns round-trip delay on `miso` (`25 ns` total round-trip, which still easily fits inside the `29.76 ns` half-period? Better: at `16.8 MHz`, one `sclk` half-period is `12 × 59.52 ns = 714 ns`, so `25 ns` fits easily and tests realistic pad/board latency without setup failure).
- **5E & 5F (Boundary parameters):** Tests `TRIM_ADDR=4'h0`, `MAX_RETRIES=0` (fails immediately after 1 attempt with `retries=0`), `CSS/CSH=1`, `WAIT_PROC=60` in `836` exact cycles.
- **5G:** Mixed faults—Frame 1 MOSI fails on attempt 1, then Frame 2 MISO fails on attempt 2, recovering on retry `#2`.
- **5H (`892` cycles exact):** Proves cycle-exact nominal latency hasn't drifted when we refactored the RTL into submodules.
- **5J (`16'h0000` guard):** With `TRIM_ADDR=4'h0`, an all-zero `16'h0000` frame *accidentally has a valid CRC3 = `3'b000`* because the LFSR starts at `3'b000`! Flipping `R/W` (`bit 11`) to `0` sends `16'h0000` and proves the `cmd_rw == 1` check in [spi_rom_core.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_rom_core.v#L76) rejects it anyway.

### Suite 6 — Submodule Unit & Full 16-Word ROM Coverage (6 checks, [lines 1199–1392](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v#L1199-L1392))
Everything in Suites 1–5 is **integration testing** (master + ROM talking together). Integration tests can miss corner cases inside individual blocks—for example, `u_master` only ever reads `TRIM_ADDR=4'hF` and never sends fewer or more than `16` clocks. Suite 6 performs **unit testing** directly on the submodules:
- **6A (Full 16-word sweep):** Uses `u_mh_unit` directly to read every address `4'h0..4'hF` of `u_rom_default` (verifying words `0..14` hold `8'h10 + addr` and word `15` defaults to `INIT_TRIM = 8'h23`).
- **6B-1, 6B-2, 6B-3 (ROM fault/abuse unit tests via bit-banging `bb_sclk`/`bb_cs_n`/`bb_mosi`):**
  - **6B-1:** Aborts a frame after only `8` clocks (`cs_n` rises early) → proves the ROM completely ignores partial frames.
  - **6B-2:** Sends a valid-CRC *Write* (`R/W=0`) frame → `cmd_tog` still toggles cleanly at the PHY boundary, but `spi_rom_core` ignores `cmd_rw == 0` so `rsp_frame_buf` is untouched.
  - **6B-3:** Sends `20` `sclk` edges instead of `16` → proves `spi_bit_cnt` in [spi_rom_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_rom_handler.v#L57-L59) **saturates at `16`** instead of wrapping `15 -> 16 -> 0` and corrupting the command.
- **6C (`spi_master_handler` unit test):** Sends `16'hA55A` while holding `start=1` across `10` clocks (proving busy-`start` doesn't retrigger mid-frame) and verifies `done` pulses for strictly `1` `clk` cycle.
- **6D (`CSS=0`/`CSH=0` clamp guard):** Verifies [spi_master_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_master_handler.v#L59-L60) clamps `0` safely to `1` cycle (`1 + 384 + 1 = 386` cycles) instead of underflowing `7'd0 - 7'd1 = 7'd127`.

---

## How This Relates to [tb_spi_trim_simple.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_simple.v)

| Testbench | Purpose | Analogy |
| :--- | :--- | :--- |
| [tb_spi_trim_simple.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_simple.v) | One clean randomized-clock boot (`trim_reg == 0x23`) | **Oscilloscope / Logic-analyzer bring-up** to inspect clean waveforms in Surfer |
| [tb_spi_trim_top.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/tb/tb_spi_trim_top.v) | Automated 54-check corner + fault + reset + unit regression | **Automated sign-off suite** run after every RTL edit to prove zero regressions |

If you'd like, we can zoom in on any specific mechanism next (for example: how Verilog nonblocking `<=` scheduling works behind the `#0.001` check, why `16'hFFFF` beats `16'h0000` in CRC, or how to write your own monitor from scratch).