# Old designs: drawbacks, non-idealities and custom glue

> `spi_trim_loader` was an earlier boot-time block with the same protocol. It is no longer in this
> repository.

Kept for the record. This covers the first two designs, `spi_fpga` (DE10-Standard
demo) and `spi_trim_loader` (boot-time trim reader). Both **work for what they were
built for**: the simulations pass (spi_fpga 30/30 checks, the trim loader across its
clock corners), and spi_fpga is expected to pass on the board. Nothing here is a
bug in that system. These are the places where the design only works **because
of this particular project**, and would break or need rework anywhere else.

Line-by-line evidence (file:line links) is in [../Refactor/REVIEW.md](../Refactor/REVIEW.md).
The rebuilt version that removes most of these is [../spi_generic](../spi_generic)
(design notes: `spi_generic/docs/SPI_Generic_Design.pdf`).

---

## 1. Real non-idealities (could matter in hardware)

| # | Where | What | Why it is OK today | When it breaks |
| --- | --- | --- | --- | --- |
| 1 | spi_trim_loader | Reset release not synchronized. `rst_sync` only gates the boot start, and every flop still resets from the raw `rst_n`. The SDC false-paths `rst_n`. | Simulation releases reset cleanly, and the release is rarely near a clock edge. | Reset released near a clock edge: some flops leave reset one cycle later than others, so CS/SCLK can glitch or the FSM wakes in a mixed state. Recovery/removal is never checked. |
| 2 | both | Slave TX crossing relies on the master's timing. The SCLK-domain handler reads the slow core's `rsp_frame` directly. | Our master always waits 72 clocks (6 us) before frame 2. | Any other master, firmware loop or back-to-back frames can catch `rsp_frame` mid-update and get mixed or metastable bits. STA proves nothing here, because those paths are false-pathed. |
| 3 | spi_fpga | CS goes high for only 1 clock (83 ns at 12 MHz) between frame 2 and a retried frame 1. | The on-chip slave is fine with it. | Real devices with a minimum CS-high time (t_CSI / t_SHSL). It is also a 1-clock async reset pulse for the slave's SCLK-domain flops. |
| 4 | spi_fpga | Start pulses are dropped while busy. `i_start` is only seen in `ST_IDLE`. A press during boot or a transaction is lost silently, and a start held through reset is used up by the boot. | spi_fpga's top adds a req/ack workaround. | Any caller without that workaround. |
| 5 | both | The master samples MISO on the same clock that launches the SCLK sampling edge. | At 500 kHz the half period (1 us) covers the round trip. | Higher SCLK rates or long board wires. There is no sample-delay knob. |
| 6 | spi_trim_loader | The ROM is filled in an `initial` block. | FPGA bitstreams load it. | ASIC flow: `initial` is not synthesizable for a real trim ROM. |
| 7 | spi_fpga | The 16 x 8 RAM is cleared in the async reset branch (128 flops + muxes). | Tiny array. | Any larger memory: it cannot map to block RAM. |
| 8 | both | Sized parameters truncate silently: `parameter [6:0] WAIT_PROC_CYCLES = 200` gives 72. | We never pass out-of-range values. | Someone retunes timing and gets a different value with no warning. |

## 2. Project-specific choices (fine here, not reusable)

- **Half duplex in practice.** MISO is only captured in `rx_mode`, and MOSI is forced
  to 1 there. Each access costs 2 frames plus the fixed wait. This is fine for a
  memory that cannot answer a command it has not finished receiving, but half of the
  bus is wasted.
- **Fixed 6 us `WAIT_PROC`.** It was sized for a 1 MHz slave core with a 2-flop sync.
  It is a timing contract that lives only in the master.
- **Mode 0 only, MSB first, 16-bit words, SCLK = clk / 24, one CS.** All of these are
  hard-coded in the handlers.
- **MISO is driven to 0 when CS is high** (`miso = cs_n ? 0 : ...`), so a second slave
  can never share the wire.
- **The protocol lives in the PHY.** The CRC-3 accumulator, the "drive MOSI = 1 in RX"
  rule and the 16-bit frame are inside `spi_master_handler`, and the slave handler
  decides from the CRC whether a command exists. The shift engine cannot be reused
  for another protocol.
- **The slave is clocked by SCLK** (posedge RX, negedge TX), so SCLK needs a generated
  clock plus multicycle setup 12 / hold 23 in the SDC.
- **The dummy word is `0xFFFF`.** Its CRC is not zero, so the slave can never take it
  as a command. This is a good choice, and it is kept in spi_generic.

## 3. Custom glue logic in `de10_spi_top` (spi_fpga)

This is the code that exists only to make the blocks above fit this board.

| Glue | What it does | Why it was needed |
| --- | --- | --- |
| 50 MHz <-> 12 MHz req/ack toggle + held bundle (`cmd_req_tog_50`, `cmd_ack_tog_12m`, `rsp_done_tog_12m`, `*_hold_*`) | Moves a command from the UI clock to the master clock and the result back. Needs `set_max_delay 40 ns` on the bundles. | The UI ran on CLOCK_50 and the master on 12 MHz, and the master had no handshake (item 4). |
| ack only after `busy_12m` rises | Prevents a busy = 0 / pending = 0 gap seen from 50 MHz | A side effect of the start-pulse interface |
| `MASTER_ST_RX_RSP = 3'd5` "must match spi_master_fsm" | Detects frame 2 for fault injection from the raw FSM state | No status signal was exported. Renumbering the FSM silently breaks it. |
| `sclk_fall_cnt_12m == 15` window | Finds MISO bit 0 to flip for the fault | Counts SCLK falling edges, so it assumes mode 0 |
| `inj_once_clear_12m` uses `retry_cnt == 0` | Clears the one-shot fault after attempt 0 | Tied to the retry counter's behaviour |
| switch settle counter (`sw_settle_cnt`) + `preview_mode` | Avoids a preview flicker while switches synchronize | Board UI only |
| `probe_clk_12m_tog`, `probe_clk_1m_tog` (keep/noprune) | Heartbeats for Signal Tap | Debug only |
| 1 MHz PLL output for the slave core | Mimics the original ASIC 12 MHz : 1 MHz ratio | Kept the original ratio rather than using a clock enable |
| SDC 7c / 7d | `cmd_tog` false path, `rsp_frame_buf` / `latched_cmd` max_delay 80 ns, `cs_n` async-clear false path | Needed because of items 2 and the SCLK-clocked slave |

## 4. Copy-paste debt

- `crc3_step` is pasted in **8 places** across the two projects.
- `spi_master_handler.v` exists twice and has already diverged: one copy uses
  `DIV_HALF/DIV_FULL`, the other the literals `5'd11/5'd23`.

## 5. What spi_generic changed (and what it kept)

| Old issue | spi_generic |
| --- | --- |
| Raw reset (1) | `reset_bridge` per domain; every flop uses its output |
| TX timing contract (2), fixed wait | Oversampled slave with valid/ready TX; the answer is queued, with no wait |
| 1-clock CS (3) | `CS_IDLE = 12` clocks between every frame |
| Dropped commands (4) | valid/ready command register; boot is the first command |
| No MISO sample delay (5) | The IP has `MISO_DLY` (set to 0 at 500 kHz) |
| Half duplex | Full duplex; the first returned word is the "false frame" |
| Mode 0 only | `SPI_MODE` 0..3, the same at both ends, tested in all 4 |
| MISO driven 0 | High-Z, real tri-state pin with pull-up, CS1 slot |
| Protocol in PHY, CRC copies | PHY = `Refactor/rtl` IP; protocol modules; one `crc_parallel` |
| Glue section 3 | Gone: UI and master share one clock, and the fault window uses the mode-aware sampling edge |
| SCLK as a clock | SCLK is data; the SDC has no generated clock or multicycles |

Still open in spi_generic: one outstanding command (no pipelining), and the RAM is
still reset-loaded (kept so KEY0 restores the demo values). Quartus has not been
run on it yet.
