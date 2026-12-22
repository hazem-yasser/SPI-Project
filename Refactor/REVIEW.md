# RTL Review: `spi_fpga` and `spi_trim_loader`

> `spi_trim_loader` was an earlier boot-time block with the same protocol. It is no longer in this
> repository; its links below point to the last commit that had it.

Scope: the SPI RTL only (master/slave handlers, FSMs, slave cores). Board glue,
7-segment, debouncer and docs were not reviewed.

## Verdict

**Valid for its own system, not yet reusable IP.**

The design does what it was built for: one Mode-0 master talking to its own
slave with 16-bit CRC-3 frames and a two-frame (command, wait, response)
protocol. The coding is clean. SCLK/CS/MOSI come straight from flops, states
are named, the "N-1" terminal counts are guarded against N = 0, the slave's
CDC boundary sits at a module boundary, and the CDC write-up and clock-tolerance
sweeps are thorough.

What stops it from being dropped into another design is that the **physical
SPI layer and the protocol are fused**, the timing is hard-coded, and the
slave's correctness relies on timing that only *this* master provides.
A few findings are real robustness issues even inside the current system
(1, 3, 4).

Severity: **High** = can fail in silicon/hardware as is.
**Medium** = hazard for integration or reuse. **Low** = quality / portability.

---

## Findings

### 1. High: reset release is not synchronized in `spi_trim_loader`

- [spi_trim_fsm.v:85-99](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/rtl/spi_trim_fsm.v#L85) builds
  `rst_sync[1:0]`, but it is only used as a *logic enable* to start the boot
  ([:114](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/rtl/spi_trim_fsm.v#L114),
  [:158](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/rtl/spi_trim_fsm.v#L158)). Every flop in the FSM
  and in `spi_master_handler` is still reset by the **raw** `rst_n`.
- [constraints.sdc:41-44](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/scripts/constraints.sdc#L41) then
  says rst_n "is synchronized internally via rst_sync" and puts a
  `set_false_path` on it, so recovery/removal is never checked.
- Effect: when `rst_n` rises close to a `clk` edge, some flops leave reset one
  cycle later than others (FSM state, `cs_n`, counters). `cs_n`/`sclk` can
  glitch at power-up, or the FSM can wake in a mixed state.
- `spi_fpga` does not have this problem: `de10_spi_top` synchronizes reset per
  clock ([de10_spi_top.v:70-80](../spi_fpga/rtl/de10_spi_top.v#L70)) and feeds
  `rst_12m_n` / `rst_1m_n` down.
- **Fix:** put a reset bridge (async assert, 2-flop sync release) in front of
  the block and use *its output* as the flops' reset. Constrain recovery/removal
  on that net; false-path only into the bridge itself. The refactored IP
  documents this as an integration requirement (one bridge per clock domain).

### 2. Medium (High for reuse): slave TX CDC depends on the master's timing

- The slave's SCLK-domain logic reads `rsp_frame` (a `clk_1m` / `rom_clk`
  register) directly: preview on MISO and load into `rsp_shift`
  ([spi_slave_handler.v:94,101](../spi_fpga/rtl/spi_slave_handler.v#L94),
  same in `spi_rom_handler.v`).
- This is safe only because *this* master leaves `WAIT_PROC_CYCLES` (72 clk)
  between frame 1 and frame 2, and nothing else talks to the slave. The slave
  cannot enforce this, and the trim SDC false-paths exactly these paths
  ([constraints.sdc:86-93](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/scripts/constraints.sdc#L86)), so
  STA proves nothing there.
- Any other master (an MCU, a different firmware loop, back-to-back frames)
  can catch `rsp_frame` mid-update and receive mixed or metastable bits.
- **Fix:** make the contract part of the slave's interface. `spi_ip_slave_sclk`
  keeps the SCLK-clocked architecture (needed when the core clock is slower
  than SCLK) but adds a `tx_load` strobe that tells the core when the TX word
  was taken and when it may change, with the safe window documented.
  `spi_ip_slave` (oversampled) removes the problem entirely when the clock
  ratio allows it.

### 3. Medium: commands are silently dropped while busy

- `spi_master_fsm` edge-detects `i_start` every cycle
  ([spi_master_fsm.v:122,201](../spi_fpga/rtl/spi_master_fsm.v#L122)) but only
  acts on it in `ST_IDLE` ([:220](../spi_fpga/rtl/spi_master_fsm.v#L220)).
  A start pulse during boot or during a transaction is lost with no error, and
  a start held high through reset is consumed by the boot.
- `de10_spi_top` needs a request/ack workaround around it
  ([de10_spi_top.v:365-367](../spi_fpga/rtl/de10_spi_top.v#L365)).
- **Fix:** a valid/ready handshake. The new master uses `tx_valid`/`tx_ready`
  (AXI-Stream rules), so nothing can be lost.

### 4. Medium: CS is high for only one clock before a retry

- In `ST_VERIFY` a retry raises `spi_start` combinationally
  ([spi_master_fsm.v:167-171](../spi_fpga/rtl/spi_master_fsm.v#L167)) in the
  first cycle the handler is back in `SPI_IDLE`, so `cs_n` goes high for exactly
  1 clk (83 ns at 12 MHz) between frame 2 and the retried frame 1.
- That violates the minimum CS-high time (t_CSI / t_SHSL) of many real devices
  at higher clocks. It is also a 1-clock-wide async-reset pulse for the slave's
  SCLK-domain flops.
- **Fix:** a guaranteed CS idle time. The new master has `CS_IDLE`, and also
  keeps CS high for `CS_IDLE` cycles after an SCLK polarity change (see the
  bug that the new testbench found, at the end of this file).

### 5. Medium: protocol logic lives inside the PHY

- `spi_master_handler` contains the CRC-3 accumulator (`rx_crc`), the
  "RX mode drives MOSI = 1 (dummy 0xFFFF)" rule, and a fixed 16-bit frame.
- `spi_slave_handler` decides whether a command exists from the CRC
  ([spi_slave_handler.v:73](../spi_fpga/rtl/spi_slave_handler.v#L73)).
- Effect: the "handler" cannot be reused for any other protocol, and any
  protocol change means editing the shift engine.
- **Fix:** split into a generic PHY (shift engine, timing, CS) and a protocol
  layer (framing, CRC, retries, WAIT_PROC). `Refactor/rtl` is that PHY;
  `Refactor/examples/spi_regs_slave.v` shows a protocol layer on top.

### 6. Medium: the master is half duplex

- MISO is captured only in `rx_mode`
  ([spi_master_handler.v:164-168](../spi_fpga/rtl/spi_master_handler.v#L164)),
  and `rx_mode` forces MOSI to 1. SPI is full duplex, so half the bus is wasted
  and every access costs 2 frames + `WAIT_PROC`.
- **Fix:** the new master always shifts both directions. One word out returns
  one word in.

### 7. Medium: the slave never releases MISO

- `miso = cs_n ? 1'b0 : ...`
  ([spi_slave_handler.v:101](../spi_fpga/rtl/spi_slave_handler.v#L101)) drives
  0 while deselected, so a second slave can never share MISO.
- **Fix:** both new slaves have `spi_miso_oe`. Tri-state at the pad (see the
  guide).

### 8. Medium: copy-pasted code

- `crc3_step` is copied **8 times** across the two projects. `spi_master_handler.v`
  exists twice and has already diverged (one copy uses `DIV_HALF/DIV_FULL`, the
  other literals `5'd11/5'd23`,
  [trim spi_master_handler.v:81-82](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/rtl/spi_master_handler.v#L81)).
- **Fix:** one shared IP folder (this `Refactor/rtl`) referenced by both
  projects, plus one CRC module/include for the protocol layer.

### 9. Low: hard-coded format and timing

- SCLK = clk/24 only
  ([spi_master_handler.v:47-48](../spi_fpga/rtl/spi_master_handler.v#L47)),
  Mode 0 only, MSB first only, 16-bit words only, a single CS.
- **Fix:** all of these are parameters or run-time `cfg_*` inputs in the new IP.

### 10. Low: sized parameters truncate silently

- `parameter [6:0] WAIT_PROC_CYCLES` (and CSS/CSH) in
  [spi_master.v:17-19](../spi_fpga/rtl/spi_master.v#L17): passing 200 gives
  **72** (200 mod 128) with no warning.
- **Fix:** `integer` parameters, counter widths derived with `$clog2`, and
  elaboration-time range checks. The new IP refuses to elaborate on bad values
  (e.g. `spi_ip_master__PARAM_ERROR__MISO_DLY_must_be_0_to_CS_HOLD`).

### 11. Low: debug internals in the IP interface

- `o_fsm_state` exports the raw state encoding, and the top hard-codes
  `MASTER_ST_RX_RSP = 3'd5 // Must match spi_master_fsm::ST_RX_RSP`
  ([de10_spi_top.v:32](../spi_fpga/rtl/de10_spi_top.v#L32)). Renumbering the
  FSM silently breaks the top.
- **Fix:** export meaningful status (`busy`, `done`, `frame_start`, ...),
  never encodings.

### 12. Low: memory init style

- `spi_slave_core` resets a 16x8 array in the async-reset branch
  ([spi_slave_core.v:80-83](../spi_fpga/rtl/spi_slave_core.v#L80)), which forces
  128 flops + muxes (fine at this size, does not scale).
- `spi_rom_core` fills the ROM in an `initial` block
  ([spi_rom_core.v:31-36](https://github.com/hazem-yasser/SPI-Project/blob/939e149/spi_trim_loader/rtl/spi_rom_core.v#L31)): FPGA
  only, not synthesizable for an ASIC trim ROM. Use a `case` table / constant.

### 13. Low: no knob for the MISO round trip

- The master samples MISO on the same clock edge on which it launches the SCLK
  sampling edge. The budget is T_half minus (t_co + board + slave t_co + board +
  t_su). Fine at 500 kHz, but it caps the SCLK rate.
- **Fix:** `MISO_DLY` in the new master samples 0..N clocks later.

---

## Keep these: they are good

- Registered SPI outputs, with no logic between the flop and the pin.
- Guarded terminal counts (`X_LAST = (X != 0) ? X-1 : 0`).
- Choosing `0xFFFF` as the dummy so its CRC is non-zero, so the slave can never
  take it as a command.
- Not oversampling a 700 kHz SCLK with a 1 MHz clock. That analysis is right,
  and it is why `spi_ip_slave_sclk` exists.
- Synchronizer attributes for SignalTap / Quartus.

---

## How the two projects map onto the new IP

| Old block | Becomes |
| --- | --- |
| `spi_master_handler` (both copies) | `spi_ip_master` with `DATA_WIDTH=16`, `cfg_sclk_div=12`, `CS_SETUP=12`, `CS_HOLD=12`, mode 0 |
| CRC-3, `rx_mode` dummy, verify, retry, `WAIT_PROC` | stay in `spi_master_fsm` / `spi_trim_fsm` (the protocol layer), which now talks to the IP through `tx_valid/tx_ready/rx_valid` |
| `spi_slave_handler` / `spi_rom_handler` | `spi_ip_slave_sclk` with `DATA_WIDTH=16`, mode 0 (the 1 MHz core is slower than SCLK, so not the oversampled slave) |
| CRC check + `cmd_tog` decision in the handler | moves into `spi_slave_core` / `spi_rom_core`: check CRC on `rx_valid`, then drive `tx_data` |
| `rsp_frame` static-MCP rule | `tx_data` + `tx_load`, with the window documented in the guide |

The protocol stays the same on the wire, so the existing testbenches still
apply to the rebuilt projects.

## Bug found while verifying the refactor (fixed)

The first loopback run failed on oversampled slaves in modes 1 and 3. When the
master switched SCLK idle polarity between bursts (mode-3 slave, then a
mode-1 slave), it moved SCLK only **one clock** before pulling CS low. The
slave synchronized both pins in the same sample and counted that SCLK move as
a data edge, so every bit of the frame was shifted by one.

Fixed on both sides. The master keeps CS high for `CS_IDLE` cycles after any
SCLK polarity change, and the oversampled slave ignores SCLK edges on the cycle
CS falls. The old master is Mode-0 only, so it never hits this, but any
multi-mode master must handle it.
