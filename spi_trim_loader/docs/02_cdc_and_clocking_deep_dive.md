# 02 — Clocking Architecture, the Nyquist Trap & MCP CDC Deep Dive

This guide explains the two hardest hardware engineering traps in an SPI boot-loader—**internal clock division vs. clock enables** on the master side, and **Nyquist oversampling failure vs. Multi-Cycle Path (MCP) CDC** on the external $1\text{ MHz}$ ROM side—and how our modular RTL partitioning enforces clean domain boundaries.

---

## 1. Why Single-Clock Enable Strobes (`half_tick` / `full_tick`) Beat Divided Clocks

### The Anti-Pattern: Ripple / Divided Internal Clocks

Suppose a designer generates `sclk` inside a register and then uses `sclk` directly as the clock input for the master's shift register:

```verilog
// ANTI-PATTERN — DO NOT DO THIS IN ASIC/FPGA RTL!
always @(posedge clk)  if (div == 11) sclk <= ~sclk;
always @(negedge sclk) tx_shift <= {tx_shift[14:0], 1'b0}; // Secondary clock!
always @(posedge sclk) rx_shift <= {rx_shift[14:0], miso}; // Dual-edge clock!
```

**Why this fails Static Timing Analysis (STA) and silicon signoff:**
1. **Unbalanced Clock Skew & Hold Violations:** `clk` passes through a clock tree (CTS) to `sclk_reg`, and then `sclk_reg/Q` drives the clock pins of `tx_shift` and `rx_shift` via general routing (or requires a separate generated clock tree). Any `clk -> sclk` delay mismatch causes catastrophic **hold-time failures** whenever `clk`-domain FSM signals interact with `sclk`-domain shift registers.
2. **Dual-Clock Load/Shift Violations:** Loading `tx_shift` on `posedge clk` while shifting `tx_shift` on `negedge sclk` creates an asynchronous or gated multi-clock FF that tools cannot synthesize cleanly (often creating clock-mux glitches).
3. **STA & DFT Complexity:** Automatic test pattern generation (ATPG/scan) and CTS treat every internal clock divider as a separate generated clock domain, multiplying corner constraints (`setup`, `hold`, `OCV`, `CRPR`).

### The Principal-Engineer Solution: Single-Clock Enable Strobes

Across **both submodules** of `spi_trim_master` (`u_fsm : spi_trim_fsm` and `u_spi_handler : spi_master_handler`), **100% of flip-flops** (`state`, `wait_cnt`, `retry_cnt`, `trim_reg`, `spi_state`, `div_cnt`, `cs_cnt`, `bit_cnt`, `tx_shift`, `rx_shift`, `rx_crc`, `sclk`, `cs_n`, `mosi`) are clocked **exclusively by `posedge clk`**.

Inside `u_spi_handler` (`spi_master_handler`), a modulo-24 counter (`div_cnt` counting `0..23`) generates two 1-cycle **clock-enable strobes**:
* `half_tick = shift_active && (div_cnt == 5'd11)`: triggers `sclk <= 1'b1` and (when `rx_mode_reg == 1`) samples `miso` into `rx_shift` and `rx_crc`.
* `full_tick = shift_active && (div_cnt == 5'd23)`: triggers `sclk <= 1'b0`, increments `bit_cnt`, and (when `rx_mode_reg == 0`) advances `tx_shift` / `mosi`.

```mermaid
flowchart LR
    CLK["posedge clk<br/>(Single Clock Tree)"] --> DIV["div_cnt [4:0]<br/>0..23 (u_spi_handler)"]
    DIV -->|div==11| HT["half_tick (1-clk pulse)"]
    DIV -->|div==23| FT["full_tick (1-clk pulse)"]
    HT -->|CE| SCLK_SET["sclk <= 1 & sample miso"]
    FT -->|CE| SCLK_CLR["sclk <= 0 & shift mosi"]
    CLK --> SCLK_SET
    CLK --> SCLK_CLR
    CLK --> FSM["u_fsm (spi_trim_fsm)<br/>Zero internal CDC!"]
```

**Engineering Benefits:**
* **Zero internal CDC inside `spi_trim_master`:** Every boundary signal (`spi_start`, `spi_rx_mode`, `spi_tx_data`, `spi_done`, `rx_data`, `rx_crc`) between `u_fsm` and `u_spi_handler` is a pure single-cycle synchronous `clk -> clk` path.
* **Exact 50.00% Duty Cycle:** `sclk` is low for `div_cnt = 0..11` ($12\,T_{\text{clk}}$) and high for `div_cnt = 12..23` ($12\,T_{\text{clk}}$).
* **Glitch-Free Output Pins:** `sclk`, `cs_n`, and `mosi` are direct Q outputs of flip-flops inside `u_spi_handler` (`sclk_reg`, `cs_n_reg`, `mosi_reg`)—combinational glitches cannot reach the SPI bus.

---

## 2. The Nyquist Oversampling Trap ($700\text{ kHz}$ `sclk` vs. $1\text{ MHz}$ `rom_clk`)

Many FPGA tutorials implement SPI slaves by running `sclk` through a 2-FF synchronizer clocked by the slave's local clock (`rom_clk`) and detecting rising/falling edges digitally:

```verilog
// ANTI-PATTERN FOR THIS DESIGN — FAILS AT +40% CORNER!
always @(posedge rom_clk) begin
    sclk_d <= {sclk_d[1:0], sclk}; // Oversample sclk with 1 MHz rom_clk
end
wire sclk_rise = (sclk_d[2:1] == 2'b01);
```

### Mathematical Proof of Failure

For an edge-detecting oversampler to reliably capture both the `high` and `low` phases of `sclk` without missing pulses (even under clock jitter and setup/hold uncertainty), the Nyquist-like minimum pulse-width constraint requires:

$$T_{\text{half}}(\text{sclk}) > T_{\text{rom\_clk}} + t_{\text{setup}} + t_{\text{hold}} + t_{\text{jitter}}$$

In practice, reliable digital oversampling requires **$f_{\text{rom\_clk}} \ge 4 \times f_{\text{sclk}}$** (at least 2 full `rom_clk` edges inside every half-period of `sclk`).

Now check our $+40\%$ fast PVT corner:
* $f_{\text{clk,max}} = 12.0\text{ MHz} \times 1.40 = 16.8\text{ MHz}$ ($T_{\text{clk}} = 59.524\text{ ns}$)
* $f_{\text{sclk,max}} = \dfrac{16.8\text{ MHz}}{24} = 700\text{ kHz}$ ($T_{\text{sclk}} = 1428.57\text{ ns}$)
* **Half-period of `sclk`:** $T_{\text{half}} = 12 \times 59.524\text{ ns} = \mathbf{714.29\text{ ns}}$
* **Period of `rom_clk`:** $T_{\text{rom\_clk}} = \frac{1}{1.0\text{ MHz}} = \mathbf{1000.0\text{ ns}}$

Because **$714.29\text{ ns} < 1000.0\text{ ns}$**, an entire `sclk == 1` (or `sclk == 0`) half-cycle can fit **completely between two consecutive rising edges of `rom_clk`**!

```text
rom_clk (1.0 MHz, T=1000 ns) : ___|^^^^^^^^^^^^^^^^^|_________________|^^^^^^^^^^^^^^^^^|___
                                  ^ (t = 0 ns)                        ^ (t = 1000 ns)

sclk (700 kHz, T/2=714 ns)   : _______|^^^^^^^^^^^^|________________________________________
                                      150 ns       864 ns   (MISSED COMPLETELY!)
```

Result: `sclk_d` samples `0 -> 0 -> 0`, **dropping the rising edge completely**, corrupting bit alignment, and failing boot!

---

## 3. How `spi_rom_model` Solves It: Explicit Module-Boundary MCP CDC

In the modular `spi_rom_model`, the two clock domains are separated cleanly **at the module boundary** between `u_spi_handler` (`spi_rom_handler`, purely `sclk`) and `u_rom` (`spi_rom_core`, purely `rom_clk`):

```mermaid
flowchart LR
    subgraph RH["u_spi_handler : spi_rom_handler (sclk Domain ONLY)"]
        subgraph D1["RX Capture (posedge sclk, async rst: cs_n)"]
            SRX["spi_rx_shift [14:0]<br/>spi_rx_crc [2:0]<br/>spi_bit_cnt [4:0]"]
        end
        subgraph D1L["CDC Launch (posedge sclk, async rst: rst_n)"]
            LCMD["latched_cmd [15:0]"]
            TOG["cmd_tog (1-bit toggle)"]
        end
        subgraph D3["TX Preload & Shift (negedge sclk, async rst: cs_n)"]
            MUX["spi_tx_started ?<br/>rsp_shift[15] : rsp_frame[15]"]
            RSH["rsp_shift [15:0]<br/>+ spi_tx_started"]
            RSH --> MUX
        end
        SRX -->|16th edge & crc==0| LCMD
        SRX -->|16th edge & crc==0| TOG
    end

    subgraph RC["u_rom : spi_rom_core (1 MHz rom_clk Domain ONLY)"]
        SYNC1["cmd_tog_sync1"]
        SYNC2["cmd_tog_sync2"]
        PREV["cmd_tog_prev"]
        XOR(("^"))
        RSP["rsp_frame_buf [15:0]<br/>(ROM[addr] + CRC-3)"]
        SYNC1 --> SYNC2 --> PREV
        SYNC2 --> XOR
        PREV --> XOR
        XOR -->|cmd_tog_edge & cmd_rw| RSP
    end

    TOG -->|"cmd_tog (1-bit CDC, max_delay 10ns)"| SYNC1
    LCMD -.->|"cmd_frame[15:0] (Static MCP, max_delay 100ns)"| RSP
    RSP -.->|"rsp_frame[15:0] (Static Reverse MCP)"| RSH
    RSP -.->|"rsp_frame[15]"| MUX
```

### Step-by-Step Timing Guarantee Across `WAIT_PROC`

1. **Frame 1 Capture (`u_spi_handler`, `posedge sclk`):**
   * Bits `15..0` are shifted into `spi_rx_shift` and `spi_rx_crc` on `posedge sclk`.
   * On the **16th `posedge sclk`** (`spi_bit_cnt == 5'd15`), if `next_rx_crc == 3'b000`, `latched_cmd[15:0]` captures the complete valid command and `cmd_tog` toggles (`0 -> 1` or `1 -> 0`).
2. **Why `latched_cmd` and `cmd_tog` Must NOT Reset on `cs_n == 1`:**
   * `spi_rx_shift`, `spi_rx_crc`, and `spi_bit_cnt` reset asynchronously on `cs_n == 1` so every SPI frame starts clean.
   * However, `cs_n` returns to `1` right after Frame 1 (`t_CSH` end) and **stays `1` throughout `ST_WAIT_PROC`**! If `latched_cmd` or `cmd_tog` were reset by `cs_n == 1`, the command would vanish before `u_rom` ever saw it. Therefore, `latched_cmd` and `cmd_tog` reset **only on `negedge rst_n`**.
3. **Why `WAIT_PROC = 72 clk` Cycles Guarantees Zero Skew & Zero Metastability:**
   * At the fastest corner ($16.8\text{ MHz}$, $T_{\text{clk}} = 59.524\text{ ns}$):
     * Time from 16th `posedge sclk` to end of `ST_WAIT_PROC` = $12\text{ (high)} + 12\text{ (t\_CSH)} + 72\text{ (WAIT\_PROC)} = 96\,T_{\text{clk}} = \mathbf{5.714\,\mu\text{s}}$.
     * Strictly inside `ST_WAIT_PROC`: $72 \times 59.524\text{ ns} = \mathbf{4.286\,\mu\text{s}}$.
   * Inside `u_rom` ($f_{\text{rom\_clk}} = 1.0\text{ MHz}$, $T = 1.0\,\mu\text{s}$):
     * **Edge 1 ($t \le 1.0\,\mu\text{s}$):** `cmd_tog_sync1 <= cmd_tog` (resolves potential metastability).
     * **Edge 2 ($t \le 2.0\,\mu\text{s}$):** `cmd_tog_sync2 <= cmd_tog_sync1` (stable synchronized toggle).
     * **Edge 3 ($t \le 3.0\,\mu\text{s}$):** `cmd_tog_sync2 ^ cmd_tog_prev == 1` triggers `rsp_frame_buf <= next_rsp`.
   * Thus, even under worst-case setup miss on Edge 0, `rsp_frame_buf` updates within $\le 3.0\,\mu\text{s} < 4.286\,\mu\text{s}$ (`WAIT_PROC`)—with **$> 1.28\,\mu\text{s}$ margin** inside `WAIT_PROC` alone!
   * Because `sclk` is completely stopped (`0`) throughout `WAIT_PROC`, `cmd_frame[15:0]` (`latched_cmd`) is **100% static** when `u_rom` reads it—zero multi-bit synchronizer skew!
4. **Reverse MCP Crossing (`u_rom/rsp_frame_buf` $\rightarrow$ `u_spi_handler` MISO):**
   * Once `rsp_frame_buf[15:0]` settles inside `WAIT_PROC`, `rsp_frame` remains static throughout the entire duration of Frame 2 (`cs_n == 0`), so no synchronizer is needed on `rsp_frame` back to `sclk`/`clk`.
   * In [constraints.sdc](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/scripts/constraints.sdc), explicit `set_max_delay` constraints bound `u_rom/u_spi_handler/cmd_tog_reg -> u_rom/u_rom/cmd_tog_sync1_reg` (`10 ns`) and `u_rom/u_spi_handler/latched_cmd_reg* -> u_rom/u_rom/rsp_frame_buf_reg*` (`100 ns`), avoiding `set_clock_groups -asynchronous` which would override `set_max_delay` in PrimeTime/OpenSTA.

---

## 4. Glitch-Free `MISO` Preload (Eliminating Async-Load Flip-Flops)

In SPI Mode 0 (`CPHA = 0`), bit 15 (`MSB`) of the response MUST already be present on `miso` **before** the first `posedge sclk` of Frame 2.

**Naive (Unsynthesizable / Fragile) Approach:**
```verilog
// BAD: Infers an asynchronous-load FF ($aldff) with non-constant data!
always @(negedge sclk or negedge cs_n) begin
    if (!cs_n) rsp_shift <= rsp_frame; // Variable async load!
    else       rsp_shift <= {rsp_shift[14:0], 1'b0};
end
```
Why this is terrible in ASIC/FPGA flows:
1. Standard ASIC libraries rarely contain flip-flops whose asynchronous preset/clear loads an arbitrary dynamic register (`rsp_frame`)—synthesis tools either fail or generate a latch-based async-set/clear gate cloud prone to glitches when `cs_n` falls.
2. While `cs_n == 0`, `if (!cs_n)` would hold `rsp_shift` in permanent async load, overriding `negedge sclk` shifts completely!

**Clean Synthesizable Architecture Used in `spi_rom_handler.v`:**
```verilog
always @(negedge sclk or posedge cs_n) begin
    if (cs_n) begin
        rsp_shift      <= 16'h0000;                // Constant async reset!
        spi_tx_started <= 1'b0;
    end else if (!spi_tx_started) begin
        rsp_shift      <= {rsp_frame[14:0], 1'b0}; // Bit 14 -> rsp_shift[15]
        spi_tx_started <= 1'b1;
    end else begin
        rsp_shift      <= {rsp_shift[14:0], 1'b0};
    end
end

assign miso = cs_n ? 1'b0 :
              (spi_tx_started ? rsp_shift[15] : rsp_frame[15]);
```
* **Why `spi_bit_cnt == 0` Alone Would Fail Hold Time:** If the mux instead checked `(spi_bit_cnt == 5'd0)`, then because `spi_bit_cnt` increments `0 -> 1` on the **1st `posedge sclk`**, `miso` would immediately switch to the uninitialized `rsp_shift[15]` (`0`) right at `posedge sclk` and hold `0` for the entire `sclk == 1` high pulse until `negedge sclk` loaded `rsp_shift`!
* **How `spi_tx_started` Guarantees Full Mode-0 Hold:**
  * **Before 1st `posedge sclk` (`spi_bit_cnt == 0`, `spi_tx_started == 0`):** `miso` directly outputs `rsp_frame[15]`.
  * **During 1st `sclk == 1` high half-cycle:** `spi_tx_started` is clocked on `negedge sclk`, so it stays `0` across `posedge sclk` #1—preserving `miso = rsp_frame[15]` for the full $T_{\text{half}}$ hold window.
  * **At 1st `negedge sclk`:** `rsp_shift` loads `{rsp_frame[14:0], 1'b0}` and `spi_tx_started` rises to `1`, cleanly launching bit 14 onto `miso`.
* **Saturating 5-bit `spi_bit_cnt` (`0..16`):** Saturating at `5'd16` instead of wrapping `15 -> 0` guarantees `spi_bit_cnt == 5'd15` triggers `cmd_tog` strictly once on the 16th `posedge sclk`.
* **Yosys verification:** Zero `$dlatch`, zero `$aldff` across all 6 RTL modules—only standard constant-reset `$adff` / `$adffe` flip-flops!
