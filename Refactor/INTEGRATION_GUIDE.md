# spi_ip: Integration Guide

Generic SPI master and slaves as plain, synthesizable Verilog-2005 soft IP.
No vendor primitives, no include files, no SystemVerilog. Checked with
Icarus Verilog, Verilator (`-Wall`, lint clean) and Yosys; written to the
subset Quartus and Vivado accept.

```
Refactor/
  rtl/spi_ip_sync.v         2+ stage synchronizer (used by the slaves)
  rtl/spi_ip_master.v       SPI master
  rtl/spi_ip_slave.v        SPI slave, oversampled (single clock)       <- default slave
  rtl/spi_ip_slave_sclk.v   SPI slave, clocked by SCLK (slow core clock)
  rtl/spi_ip.f              file list
  examples/spi_regs_slave.v 16x8 register file over SPI (protocol layer example)
  tb/tb_spi_ip.v            master vs 8 slaves, all modes, random, self-checking
  tb/tb_spi_regs.v          master vs the register-file example
  sim/run.sh                lint + synth + all simulations
```

---

## 1. Pick the block

| You need | Use | Why |
| --- | --- | --- |
| To talk **to** SPI devices (flash, ADC, sensor, another FPGA) | `spi_ip_master` | single clock, any mode/speed/bit order at run time |
| To **be** an SPI device, and your clock is >= 8x SCLK | `spi_ip_slave` | everything on your clock, valid/ready TX, nothing special in SDC |
| To **be** an SPI device, but your clock is slower than ~8x SCLK (e.g. a 1 MHz always-on core, like the trim ROM) | `spi_ip_slave_sclk` | shift registers run on SCLK; you get synchronized strobes |

Add the files from `rtl/spi_ip.f` to the project. The slaves need `spi_ip_sync.v`.

---

## 2. What every block expects from the system

1. **Reset.** `rst_n` is active low, asynchronously asserted, and **must be
   released synchronously to the block's `clk`**. One bridge per clock domain:

   ```verilog
   reg [1:0] rst_sync;                       // one per clock domain
   always @(posedge clk or negedge ext_rst_n)
       if (!ext_rst_n) rst_sync <= 2'b00;
       else            rst_sync <= {rst_sync[0], 1'b1};
   wire rst_n = rst_sync[1];                 // -> spi_ip_* .rst_n
   ```

   The IP does not hide a synchronizer behind your back: that was finding 1
   of the review.
2. **Clock.** Any frequency. The master needs nothing special. For the slaves,
   see the ratio rules in their sections.
3. **User-side signals** (`tx_*`, `cfg_*`, `rx_*`) are synchronous to `clk`.
   Only the SPI pins may be asynchronous.
4. **Pins.** The SPI outputs come straight from flops. MISO tri-stating
   happens at your top level, not inside the IP (section 6).

---

## 3. `spi_ip_master`

### Parameters

| Parameter | Default | Range | Meaning |
| --- | --- | --- | --- |
| `DATA_WIDTH` | 8 | >= 2 | bits per word |
| `NUM_CS` | 1 | >= 1 | number of `spi_cs_n` outputs |
| `DIV_W` | 8 | >= 1 | width of `cfg_sclk_div` |
| `CS_SETUP` | 1 | >= 0 | clk cycles CS is low before the SCLK phase starts |
| `CS_HOLD` | 1 | >= 1 | clk cycles from the last SCLK edge to CS high |
| `CS_IDLE` | 2 | >= 1 | min clk cycles CS stays high between bursts (also applied after an SCLK polarity change) |
| `MISO_DLY` | 0 | 0..`CS_HOLD` | sample MISO this many clk cycles after the sampling edge (long board round trip) |

Out-of-range values stop elaboration with a readable module name such as
`spi_ip_master__PARAM_ERROR__MISO_DLY_must_be_0_to_CS_HOLD`.

### Ports

| Port | Dir | Meaning |
| --- | --- | --- |
| `clk`, `rst_n` | in | see section 2 |
| `cfg_cpol` | in | SCLK idle level |
| `cfg_cpha` | in | 0: sample on the leading edge, 1: on the trailing edge |
| `cfg_lsb_first` | in | 0: MSB first, 1: LSB first |
| `cfg_sclk_div` | in `[DIV_W]` | SCLK half period in clk cycles; 0 acts as 1 |
| `cfg_cs_sel` | in | index of the CS to assert (tie 0 when `NUM_CS = 1`) |
| `tx_valid` / `tx_ready` / `tx_data` | in/out/in | word to send (AXI-Stream style) |
| `tx_last` | in | 1: release CS after this word (end of burst) |
| `rx_valid` / `rx_data` | out | received word, 1-cycle pulse, **no back-pressure** |
| `busy` | out | burst in progress, including the CS idle time |
| `done` | out | 1-cycle pulse when CS goes high |
| `spi_sclk`, `spi_mosi`, `spi_cs_n[NUM_CS]` | out | registered pins |
| `spi_miso` | in | |

`cfg_*` are **sampled with the first word of each burst**. Tie them to
constants for a fixed device (synthesis removes the unused logic), or drive
them from registers to talk to several devices.

### Handshake rules

- A word is taken on a clock edge where `tx_valid && tx_ready`.
- Do not wait for `tx_ready` before raising `tx_valid`. Hold `tx_valid` and
  `tx_data` until the word is taken.
- `tx_ready` is high in idle, for one cycle at each word boundary inside a
  burst, and while the burst is paused.
- If the next word of a burst (`tx_last` = 0) is not there in time, SCLK parks
  at its idle level with **CS still low** until it arrives. Always finish a
  burst with a `tx_last` = 1 word, or CS stays low.
- Every word sent returns one `rx_valid`. Ignore it if you only write.

Sequence of one burst (D = cfg_sclk_div, W = DATA_WIDTH):

```
t0                    word 0 taken in idle -> CS low (CPHA=0: MOSI = bit 0 now)
t0 + CS_SETUP + D     first SCLK edge
every D cycles        next SCLK edge (2*W edges per word)
word boundary         tx_ready = 1 for that one cycle -> next word taken, no gap
                      (no tx_valid -> SCLK parks at idle, CS stays low, tx_ready stays 1)
each word             rx_valid pulse at its last sampling edge (+ MISO_DLY)
after the tx_last word's final edge
                      CS_HOLD cycles -> CS high, done pulse -> CS_IDLE cycles -> idle
```

### Timing (clk cycles, D = max(cfg_sclk_div, 1))

| Quantity | Value |
| --- | --- |
| f_SCLK | f_clk / (2 D) |
| CS low -> first SCLK edge (t_CSS) | `CS_SETUP` + D |
| last SCLK edge -> CS high (t_CSH) | `CS_HOLD` |
| CS high between bursts (t_CSI) | >= `CS_IDLE` + 1 |
| MOSI setup before a sampling edge | D (half period) |
| MISO capture | `MISO_DLY` cycles after the sampling edge |

Take the device datasheet's t_CSS, t_CSH, t_CSI (t_SHSL), f_max and convert
each to clk cycles, rounding up. Example: a flash with t_SHSL = 50 ns on a
100 MHz clk needs `CS_IDLE >= 5`.

MISO budget: data launched by the slave on a drive edge must arrive within a
half period: `D*T_clk + MISO_DLY*T_clk > t_co + 2*t_board + t_co_slave + t_su`.
If it is tight at high SCLK, raise `MISO_DLY` (1 is usual) and keep
`MISO_DLY < D`.

### Template

```verilog
spi_ip_master #(
    .DATA_WIDTH (8),
    .NUM_CS     (1),
    .DIV_W      (8),
    .CS_SETUP   (2),
    .CS_HOLD    (2),
    .CS_IDLE    (4),
    .MISO_DLY   (0)
) u_spi_master (
    .clk           (clk),
    .rst_n         (rst_n),
    .cfg_cpol      (1'b0),          // mode 0
    .cfg_cpha      (1'b0),
    .cfg_lsb_first (1'b0),
    .cfg_sclk_div  (8'd5),          // 100 MHz / 10 = 10 MHz
    .cfg_cs_sel    (1'b0),
    .tx_valid      (spi_tx_valid),
    .tx_ready      (spi_tx_ready),
    .tx_data       (spi_tx_data),
    .tx_last       (spi_tx_last),
    .rx_valid      (spi_rx_valid),
    .rx_data       (spi_rx_data),
    .busy          (spi_busy),
    .done          (spi_done),
    .spi_sclk      (SPI_SCLK),
    .spi_mosi      (SPI_MOSI),
    .spi_miso      (SPI_MISO),
    .spi_cs_n      (SPI_CS_N)
);
```

### Recipe: read one register ("command, then data" devices)

Send the command byte and a dummy byte in one burst. The second `rx_valid` is
the register value.

```verilog
// start_rd, rd_addr[6:0] in; rd_data[7:0], rd_done out
localparam S_IDLE = 2'd0, S_CMD = 2'd1, S_DUMMY = 2'd2, S_WAIT = 2'd3;
reg [1:0] st;  reg n_rx;

assign spi_tx_valid = (st == S_CMD) || (st == S_DUMMY);
assign spi_tx_data  = (st == S_CMD) ? {1'b1, rd_addr} : 8'h00;   // bit 7 = "read" on many sensors
assign spi_tx_last  = (st == S_DUMMY);

always @(posedge clk or negedge rst_n)
    if (!rst_n) begin st <= S_IDLE; rd_done <= 1'b0; n_rx <= 1'b0; end
    else begin
        rd_done <= 1'b0;
        case (st)
            S_IDLE : if (start_rd)     begin st <= S_CMD; n_rx <= 1'b0; end
            S_CMD  : if (spi_tx_ready) st <= S_DUMMY;
            S_DUMMY: if (spi_tx_ready) st <= S_WAIT;
            default: ;
        endcase
        // replies can arrive in S_DUMMY or S_WAIT depending on mode/divider
        if (spi_rx_valid && (st != S_IDLE)) begin
            n_rx <= 1'b1;
            if (n_rx) begin rd_data <= spi_rx_data; rd_done <= 1'b1; st <= S_IDLE; end
        end
    end
```

Count `rx_valid` in every busy state, not only after the last word was
handed over. With CPHA = 0 the first word's `rx_valid` comes half an SCLK
period *before* the word boundary where the dummy byte is taken. (Simulated in
modes 0 and 1. A version that only listened in `S_WAIT` hangs in mode 0.)

### Recipe: several devices with different modes

Give each device its own `spi_cs_n` bit (`NUM_CS = N`) and drive
`cfg_cpol/cfg_cpha/cfg_lsb_first/cfg_sclk_div/cfg_cs_sel` from a small table
indexed by the device number. Changes take effect at the next burst, and the
master moves SCLK to the new idle level with every CS high, then waits
`CS_IDLE`.

---

## 4. `spi_ip_slave` (oversampled, single clock)

### Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `DATA_WIDTH` | 8 | bits per word (>= 2) |
| `CPOL`, `CPHA` | 0, 0 | SPI mode, fixed (a device has one personality) |
| `LSB_FIRST` | 0 | bit order |
| `SYNC_STAGES` | 2 | input synchronizer depth (3 for very high clk) |
| `TX_DEFAULT` | 0 | word sent when the TX buffer is empty |

### Ports

| Port | Dir | Meaning |
| --- | --- | --- |
| `spi_sclk`, `spi_cs_n`, `spi_mosi` | in | async pins, synchronized inside |
| `spi_miso`, `spi_miso_oe` | out | data and "drive me" (= CS low) |
| `tx_valid` / `tx_ready` / `tx_data` | in/out/in | one-word TX buffer |
| `rx_valid` / `rx_data` | out | received word pulse |
| `cs_active` | out | synchronized "selected" |
| `frame_start` / `frame_end` | out | pulses on CS fall / rise |
| `tx_underrun` | out | pulse: a word went out as `TX_DEFAULT` |
| `rx_partial` | out | pulse: CS rose in the middle of a word |

### What it expects from the master (H = f_clk / (2 f_SCLK), cycles per half period)

| Rule | Value (SYNC_STAGES = 2) |
| --- | --- |
| clock ratio | f_clk >= 2 (SYNC_STAGES + 2) f_SCLK = **8x** (leave margin for board delay) |
| CS low -> first SCLK edge | >= (SYNC_STAGES + 2) clk = 4 clk |
| CS high between frames | >= (SYNC_STAGES + 1) clk = 3 clk |
| SCLK at idle level before CS falls | >= 2 clk |

With zero board delay the register example still passed at 6.4x and failed at
5x. The 8x rule leaves room for pin and board delays.

### TX behaviour

- **Word boundary** = the moment the slave picks the next TX word.
  CPHA = 0: CS falling, and the drive edge after each word's last bit.
  CPHA = 1: the first SCLK edge of each word.
- If the buffer holds a word at the boundary, that word is sent. Otherwise
  `TX_DEFAULT` is sent and `tx_underrun` pulses once the master clocks it.
- A word is **consumed only when the master actually clocks it**. If the master
  ends the frame right after a boundary (CPHA = 0 pre-loads the next word), the
  word stays in the buffer for the next frame. Nothing is lost or duplicated
  (the testbench checks this word by word).

Two usage patterns:

- **Streaming / status:** keep the buffer full (`tx_valid` = 1 whenever you
  have data). Every word the master clocks pulls the next one.
- **Reply in the next word** (register reads): leave the buffer empty and push
  the reply **in the cycle `rx_valid` arrives** (combinational
  `tx_valid`/`tx_data`), or at the latest within H - 3 cycles. The word sent
  during the command byte is `TX_DEFAULT` (that `tx_underrun` is expected).
  `examples/spi_regs_slave.v` does exactly this and is verified at ~8.8x with
  an unrelated clock.

### Template

```verilog
spi_ip_slave #(
    .DATA_WIDTH (8), .CPOL (0), .CPHA (0), .LSB_FIRST (0),
    .SYNC_STAGES(2), .TX_DEFAULT (8'h00)
) u_spi_slave (
    .clk         (clk),
    .rst_n       (rst_n),
    .spi_sclk    (SPI_SCLK),
    .spi_cs_n    (SPI_CS_N),
    .spi_mosi    (SPI_MOSI),
    .spi_miso    (miso_int),
    .spi_miso_oe (miso_oe),
    .tx_valid    (tx_valid),
    .tx_ready    (tx_ready),
    .tx_data     (tx_data),
    .rx_valid    (rx_valid),
    .rx_data     (rx_data),
    .cs_active   (),
    .frame_start (frame_start),
    .frame_end   (frame_end),
    .tx_underrun (),
    .rx_partial  ()
);
assign SPI_MISO = miso_oe ? miso_int : 1'bz;   // only if MISO is shared
```

---

## 5. `spi_ip_slave_sclk` (SCLK-clocked)

Use it when your clock cannot oversample SCLK. The trim ROM (1 MHz core,
~500-700 kHz SCLK) is exactly this case. It is the generic form of
`spi_slave_handler` / `spi_rom_handler`.

### Parameters

`DATA_WIDTH`, `CPOL`, `CPHA`, `LSB_FIRST`, `SYNC_STAGES`, as above.

### Ports

| Port | Dir | Meaning |
| --- | --- | --- |
| `tx_data` | in | **quasi-static** next word; the SCLK domain reads it directly |
| `tx_load` | out | pulse: `tx_data` was taken for a word, so you may change it now |
| `rx_valid` / `rx_data` | out | received word pulse |
| `cs_active`, `frame_start`, `frame_end` | out | as above |
| SPI pins | | as above |

There is no valid/ready on TX on purpose. Between frames SCLK is stopped, so
the SCLK domain has no clock to run a handshake with. The first bit of a frame
has to come from a register that is simply *stable*. The IP makes that rule
explicit instead of hiding it.

### Rules (U = clk period, S = SCLK period, W = DATA_WIDTH)

| Rule | Condition |
| --- | --- |
| RX hand-off | W x S > (SYNC_STAGES + 2) x U |
| TX update inside a frame | after `tx_load`, put the next word on `tx_data` within (W - 1) x S - (SYNC_STAGES + 2) x U |
| TX update between frames | change `tx_data` only when the master leaves enough CS-high time for your logic (e.g. your 72-cycle `WAIT_PROC`) |
| CS edges | t_CSS and t_CSH >= half an SCLK period (CS asynchronously clears the SCLK-domain state) |
| SCLK pin | on a clock-capable / global input on an FPGA |

A preview the master never clocks (CPHA = 0, frame ended) gives no `tx_load`,
so `tx_data` still holds that word for the next frame, as you'd expect.

Verified in `tb_spi_ip` with SCLK up to 8.3 MHz against an 8 MHz user clock,
so SCLK faster than the user clock works.

### Request/response over two frames (your current protocol)

1. Frame 1 (command): on `rx_valid`, check CRC/decode, and set `tx_data` to
   the response.
2. The master waits at least (SYNC_STAGES + 2) x U + your decode latency with
   CS high. That is your `WAIT_PROC`.
3. Frame 2: the slave shifts out `tx_data`, and `tx_load` confirms it was taken.

### SDC (clocks and CDC)

```tcl
# SCLK is a real clock for this block
create_clock -name spi_sclk -period <T_SCLK_min_ns> [get_ports SPI_SCLK]

# 1-bit toggles into the synchronizers: no timing relationship
set_false_path -from [get_clocks spi_sclk] -to [get_registers {*u_spi*|u_sync|sync_r[*]}]

# multi-bit hand-offs, stable by protocol: keep the bus skew under one period
set_max_delay -from [get_registers {*u_spi*|rx_hold[*]}] -to [get_clocks clk]      <T_clk_ns>
set_max_delay -from [get_clocks clk] -to [get_registers {*u_spi*|tx_shift[*]}]     <T_SCLK_half_ns>
set_max_delay -from [get_clocks clk] -to [get_ports SPI_MISO]                       <T_SCLK_half_ns>

# CS_n clears SCLK-domain flops asynchronously; t_CSS/t_CSH cover recovery/removal
set_false_path -from [get_ports SPI_CS_N] -to [get_registers {*u_spi*}]
```

(Quartus syntax. In Vivado use `get_cells`, and `set_max_delay -datapath_only`.
Do not use `set_clock_groups -asynchronous` here: it would also drop the
`set_max_delay` bounds.)

### Template

```verilog
spi_ip_slave_sclk #(
    .DATA_WIDTH (16), .CPOL (0), .CPHA (0), .LSB_FIRST (0), .SYNC_STAGES (2)
) u_spi (
    .clk         (clk_1m),
    .rst_n       (rst_1m_n),
    .spi_sclk    (SPI_SCLK),
    .spi_cs_n    (SPI_CS_N),
    .spi_mosi    (SPI_MOSI),
    .spi_miso    (miso_int),
    .spi_miso_oe (miso_oe),
    .tx_data     (rsp_frame),       // your response register
    .tx_load     (rsp_taken),
    .rx_valid    (cmd_valid),
    .rx_data     (cmd_frame),
    .cs_active   (),
    .frame_start (),
    .frame_end   ()
);
```

---

## 6. Pins and the bus

- **One slave per MISO line:** wire `spi_miso` straight to the pin and ignore
  `spi_miso_oe`.
- **Shared MISO:** `assign PIN = spi_miso_oe ? spi_miso : 1'bz;` at the
  **top level** (FPGA tools map that to the IO buffer). Add a weak pull-up or
  pull-down on the board so MISO is not floating when nobody is selected.
- `spi_miso_oe` is `~spi_cs_n` straight from the pin, so the bus is released at
  once. That is one combinational pin-to-pin path: `set_false_path` it, or give
  it a `set_max_delay`.
- Master pins are registered. For best IO timing let the tool pack those flops
  into the IO cells (Quartus: `FAST_OUTPUT_REGISTER`; Vivado: `IOB TRUE`).

## 7. Timing constraints in short

| Block | What to write |
| --- | --- |
| master | `clk` is the only clock. For slow SPI (half period >> IO + board delay), `set_false_path` on the SPI pins is common and safe because the logic guarantees D cycles of setup. For fast SPI, use `set_output_delay`/`set_input_delay` relative to `clk` with a multicycle of D. |
| `spi_ip_slave` | `clk` is the only clock. `set_false_path -from` the three SPI input pins (they only feed synchronizers) and `-to` `spi_miso` (the 8x rule covers it). |
| `spi_ip_slave_sclk` | section 5 SDC |

## 8. Integration checklist

- [ ] Files from `rtl/spi_ip.f` added; nothing else needed.
- [ ] `rst_n` bridged per clock domain (section 2).
- [ ] Master: `cfg_sclk_div`, `CS_SETUP/HOLD/IDLE` worked out from the
      device datasheet; every burst ends with `tx_last = 1`.
- [ ] Master: `rx_valid` consumed every time (or into a FIFO).
- [ ] Slave: right type picked for the clock ratio (section 1).
- [ ] Slave: mode and bit order match the master.
- [ ] Slave: TX pattern picked (streaming or reply-in-next-word, or tx_data/tx_load for the SCLK slave).
- [ ] MISO tri-stated at the top if shared.
- [ ] SDC written (section 7).
- [ ] `sim/run.sh` passes after any edit to the IP.

## 9. Verification and size

`sim/run.sh` runs:

- Verilator `-Wall` lint on all three tops: clean.
- Yosys generic synthesis (default parameters): master 57 flops / 330 cells,
  `spi_ip_slave` 52 flops / 137 cells, `spi_ip_slave_sclk` 52 flops / 88 cells.
- `tb_spi_ip` for W = 8, 13, 16 and MISO_DLY = 0, 1, 2. That is 400 random
  bursts each over 8 slaves: both slave types x 4 modes x MSB/LSB, three
  unrelated clocks, random stalls, an in-order scoreboard in both directions,
  MISO contention and CS/SCLK checks, plus a directed TX-underrun test.
- `tb_spi_regs`: the register-file example, written and read back by the master.

Not covered: gate-level and vendor timing runs. Do those in your own
Quartus/Vivado project once the SDC is in place.
