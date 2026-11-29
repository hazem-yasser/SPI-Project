# 01 — Architecture & Two-Frame SPI Boot Protocol

## 1. System Overview & Mission

Upon power-on or deassertion of active-low asynchronous reset (`rst_n`), an ASIC/SoC often needs analog or mixed-signal calibration parameters (oscillator frequency trim, bandgap voltage trim, LDO bias) **before** main processor logic or high-speed PLLs come online. Because these trimming bytes live in an external non-volatile SPI ROM, the chip includes a small, autonomous, zero-CPU-intervention **SPI Master Trim Boot-Loader (`spi_trim_master`)**.

After `rst_n` rises (`0 -> 1`), `spi_trim_master` (via its `u_fsm` controller and `u_spi_handler` physical SPI engine):
1. Synchronizes reset release across a 2-FF reset bridge (`u_fsm/rst_sync[1:0]`).
2. Transmits a 16-bit Read Command frame targeting the last ROM word (`ADDR = 4'b1111`) over SPI Mode 0 (`CPOL=0, CPHA=0`).
3. Deasserts `cs_n = 1` and parks `sclk = 0` for `72` `clk` cycles (`ST_WAIT_PROC`), giving the external $1\text{ MHz}$ `spi_rom_model` ample time to synchronize the command across clock domains (`u_spi_handler` $\rightarrow$ `u_rom`), look up `rom_mem[4'b1111]`, and precompute the response CRC-3.
4. Clocks back a 16-bit Response frame over SPI Mode 0 while running a hardware CRC-3 checker inside `u_spi_handler`.
5. Verifies **both** packet integrity (`rx_crc == 3'b000`) **and** echoed header identity (`rx_data[15:11] == {4'b1111, 1'b1}`), retrying up to `MAX_RETRIES = 3` times (4 total attempts) before latching `trim_reg[7:0]` + `trim_valid = 1` (or flagging `crc_err = 1`).

---

## 2. Modular RTL Hierarchy & Block Diagram

Both top-level designs are cleanly partitioned into two dedicated submodules each, preserving **100% cycle-for-cycle and bit-for-bit identical behavior** (892-cycle single-attempt boot latency):

| Top Module | Instance | Submodule | File | Clock Domain | Responsibility |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `spi_trim_master` | `u_fsm` | `spi_trim_fsm` | [spi_trim_fsm.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_trim_fsm.v) | `posedge clk` | 2-FF reset bridge, static Read CMD CRC-3 builder, 7-state boot FSM, `WAIT_PROC` timer (`72` clks), CRC/echo verify, retry counter & output latch |
| `spi_trim_master` | `u_spi_handler` | `spi_master_handler` | [spi_master_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_master_handler.v) | `posedge clk` | 4-state SPI Mode 0 PHY (`SPI_IDLE/CSS/SHIFT/CSH`), modulo-24 `half_tick`/`full_tick` strobe generator, `t_CSS`/`t_CSH` timers, TX/RX shift & running CRC-3 |
| `spi_rom_model` | `u_spi_handler` | `spi_rom_handler` | [spi_rom_handler.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_rom_handler.v) | `sclk` (pos & neg) | Direct `posedge sclk` MOSI capture + CRC-3, `latched_cmd` + 1-bit `cmd_tog` CDC launch, glitch-free `miso` preload mux & `negedge sclk` TX shifter |
| `spi_rom_model` | `u_rom` | `spi_rom_core` | [spi_rom_core.v](file:///Users/hazemysr/Desktop/ITI_INTAKE_47/Serial%20Protocols/SPI%20Project/spi_trim_loader/rtl/spi_rom_core.v) | `posedge rom_clk` | 2-FF `cmd_tog` CDC sync + edge detect, $16\times 8$ ROM array (`rom_mem`), response CRC-3 builder & `rsp_frame_buf[15:0]` |

```mermaid
flowchart LR
    subgraph MASTER["spi_trim_master (Single Domain: posedge clk)"]
        direction TB
        subgraph FSM["u_fsm : spi_trim_fsm"]
            RST["2-FF Reset Bridge<br/>(rst_sync[1:0])"]
            MFSM["7-State Boot FSM<br/>+ WAIT_PROC (72) + retry_cnt"]
            CMD["Static TX CMD Gen<br/>16'hF807 (CRC-3)"]
            VER["Verify CRC & Echo<br/>trim_reg, trim_valid, crc_err"]
            RST --> MFSM
            CMD --> MFSM
            MFSM --> VER
        end
        subgraph MH["u_spi_handler : spi_master_handler"]
            DIV["Modulo-24 Divider<br/>half_tick / full_tick"]
            SHP["4-State SPI Engine<br/>CSS -> SHIFT -> CSH"]
            TXRX["TX/RX Shift + Running CRC-3<br/>Glitch-Free sclk/cs_n/mosi FFs"]
            DIV -->|half_tick, full_tick| SHP
            SHP --> TXRX
        end
        FSM -->|"spi_start, spi_rx_mode, spi_tx_data[15:0]"| MH
        MH -->|"spi_done, rx_data[15:0], rx_crc[2:0]"| FSM
    end

    subgraph ROM["spi_rom_model (Dual Domain: sclk <-> 1 MHz rom_clk)"]
        direction TB
        subgraph RH["u_spi_handler : spi_rom_handler (sclk)"]
            SRX["SPI RX Shift + CRC-3<br/>(posedge sclk, async rst cs_n)"]
            LATCH["Static CMD Latch + Toggle<br/>latched_cmd[15:0] + cmd_tog"]
            STX["Glitch-Free MISO Mux +<br/>TX Shift (negedge sclk)"]
            SRX -->|bit 15 & crc==0| LATCH
        end
        subgraph RC["u_rom : spi_rom_core (1 MHz rom_clk)"]
            SYNC["2-FF Toggle Sync +<br/>Edge Detect (rom_clk)"]
            MEM["16x8 ROM Lookup +<br/>CRC-3 Gen -> rsp_frame_buf"]
            SYNC --> MEM
        end
        RH -.->|"1-bit CDC: cmd_tog"| RC
        RH -.->|"Static MCP Bus: cmd_frame[15:0]"| RC
        RC -.->|"Static Reverse MCP: rsp_frame[15:0]"| RH
    end

    MASTER -- "sclk (clk/24: 300..700 kHz)" --> ROM
    MASTER -- "cs_n (active low)" --> ROM
    MASTER -- "mosi (MSB-first)" --> ROM
    ROM -- "miso (glitch-free preload)" --> MASTER
```

---

## 3. Port Reference (`spi_trim_master`)

| Port | Direction | Width | Clock Domain | Description |
| :--- | :--- | :---: | :--- | :--- |
| `clk` | Input | 1 | `clk` | System clock: $12\text{ MHz} \pm 40\%$ ($7.2\text{ MHz}$ to $16.8\text{ MHz}$) |
| `rst_n` | Input | 1 | Async | Active-low reset; clears `trim_reg`, `trim_valid`, `crc_err` and restarts boot |
| `miso` | Input | 1 | `clk` (via `half_tick`) | Serial input from external SPI ROM |
| `sclk` | Output | 1 | `clk` | SPI Mode 0 clock = `clk / 24` ($50\%$ duty cycle: $300\text{–}700\text{ kHz}$) |
| `cs_n` | Output | 1 | `clk` | Active-low chip select |
| `mosi` | Output | 1 | `clk` | Serial output to external SPI ROM (MSB-first) |
| `trim_reg` | Output | 8 | `clk` | Verified 8-bit trimming value from `rom_mem[4'b1111]` |
| `trim_valid` | Output | 1 | `clk` | Asserted `1` once `trim_reg` is verified and latched |
| `crc_err` | Output | 1 | `clk` | Asserted `1` if verification fails across `1 + MAX_RETRIES` attempts |

---

## 4. SPI Mode 0 & 16-Bit Frame Format

* **SPI Mode 0 (`CPOL = 0`, `CPHA = 0`):**
  * `sclk` idles at `0` whenever `cs_n == 1` or during setup/hold/wait intervals.
  * **Launch edge (`negedge sclk` / `full_tick`):** Master updates `mosi` and Slave updates `miso` on the falling edge of `sclk` (with bit 15 preloaded prior to the first rising edge).
  * **Sample edge (`posedge sclk` / `half_tick`):** Slave samples `mosi` and Master samples `miso` on the rising edge of `sclk`.
* **16-Bit Packet Layout (MSB-First, Bits `[15:0]`):**

| Bit Slice | Width | Field | Frame 1 (Master $\rightarrow$ ROM) | Frame 2 (ROM $\rightarrow$ Master) |
| :---: | :---: | :--- | :--- | :--- |
| `[15:12]` | 4 | `ADDR` | `4'b1111` (Word 15) | Echo `4'b1111` |
| `[11]` | 1 | `R/W` | `1'b1` (Read) | Echo `1'b1` |
| `[10:3]` | 8 | `DATA` | `8'h00` (Don't care on Read) | `rom_mem[4'b1111]` trim byte |
| `[2:0]` | 3 | `CRC3` | `3'b111` (Frame = `16'hF807`) | CRC-3 over `[15:3]` |

---

## 5. Coupled Modular FSMs (`u_fsm` + `u_spi_handler`)

### 5A. Boot Controller FSM (`u_fsm : spi_trim_fsm`)

```mermaid
stateDiagram-v2
    [*] --> ST_IDLE : rst_n == 0
    ST_IDLE --> ST_TX_CMD : rst_sync[1] == 1<br/>spi_start=1, rx_mode=0
    ST_TX_CMD --> ST_WAIT_PROC : spi_done == 1<br/>wait_cnt <= 0
    ST_WAIT_PROC --> ST_RX_RSP : wait_cnt == 71 (72 clks)<br/>spi_start=1, rx_mode=1
    ST_RX_RSP --> ST_VERIFY : spi_done == 1
    ST_VERIFY --> ST_DONE : rx_crc==0 & echo ok<br/>trim_reg<=rx[10:3], trim_valid<=1
    ST_VERIFY --> ST_TX_CMD : fail & retry_cnt < MAX_RETRIES<br/>retry_cnt++, spi_start=1, rx_mode=0
    ST_VERIFY --> ST_ERROR : fail & retry_cnt == MAX_RETRIES<br/>crc_err <= 1
    ST_DONE --> ST_DONE : parked (trim_valid=1)
    ST_ERROR --> ST_ERROR : parked (crc_err=1)
```

### 5B. SPI Mode 0 Handler Sub-FSM (`u_spi_handler : spi_master_handler`)

```mermaid
stateDiagram-v2
    [*] --> SPI_IDLE : rst_n == 0 (cs_n=1, sclk=0)
    SPI_IDLE --> SPI_CSS : start == 1<br/>cs_n<=0, latch rx_mode & tx_shift
    SPI_CSS --> SPI_SHIFT : cs_cnt == CSS_CYCLES-1 (12 clks)<br/>bit_cnt<=0, clear rx_shift/crc if RX
    SPI_SHIFT --> SPI_CSH : full_tick & bit_cnt == 15<br/>(16 x 24 = 384 clks), mosi<=0
    SPI_CSH --> SPI_IDLE : cs_cnt == CSH_CYCLES-1 (12 clks)<br/>done=1, cs_n<=1
```

> **Zero-Latency Handshake Guarantee:** `spi_start` (from `u_fsm`) depends strictly on registered FSM state/counters (never on `spi_done`), and `spi_done` (from `u_spi_handler`) depends strictly on `(spi_state == SPI_CSH) && (cs_cnt == CSH_CYCLES - 1)`. There is **zero combinational loop** and **zero extra cycle latency** across module boundaries—`cs_n` drops on the exact same clock edge as the monolithic design!

---

## 6. Two-Frame Protocol Sequence & Cycle-Accurate Timing

```mermaid
sequenceDiagram
    participant FSM as u_fsm (spi_trim_fsm)
    participant MH as u_spi_handler (Master PHY)
    participant RH as u_spi_handler (ROM PHY)
    participant RC as u_rom (spi_rom_core)

    Note over FSM,RC: Reset Released (rst_sync[1]==1) -> 2 clk latency
    FSM->>MH: spi_start=1, rx_mode=0, tx_data=16'hF807
    MH->>RH: Frame 1: cs_n=0, t_CSS (12 clks), mosi=16'hF807[15]
    loop 16 Bits (384 clk cycles)
        MH->>RH: half_tick (div=11): sclk<=1 -> posedge sclk samples mosi
        MH->>RH: full_tick (div=23): sclk<=0 -> shift next mosi bit
    end
    Note over RH: On 16th posedge sclk: CRC==0 -> latch cmd_frame & toggle cmd_tog
    MH->>RH: Hold sclk=0, cs_n=0 for 12 clks (t_CSH), then cs_n<=1 & spi_done=1

    Note over FSM,RC: ST_WAIT_PROC = 72 clk cycles (4.29 us @ 16.8 MHz .. 10.0 us @ 7.2 MHz)
    RH-->>RC: 1-bit CDC (cmd_tog) + Static MCP Bus (cmd_frame[15:0])
    RC-->>RC: 1 MHz rom_clk: 2-FF sync -> edge detect -> ROM lookup + CRC-3 (<=3 us)
    RC-->>RH: Static rsp_frame[15:0] settles inside WAIT_PROC

    FSM->>MH: wait_cnt==71 -> spi_start=1, rx_mode=1
    MH->>RH: Frame 2: cs_n=0, t_CSS (12 clks), mosi=1 (dummy 0xFFFF)
    Note over RH: Glitch-free preload: !spi_tx_started muxes rsp_frame[15] until 1st negedge sclk
    loop 16 Bits (384 clk cycles)
        MH->>RH: half_tick (div=11): sclk<=1, sample miso + update rx_crc
        MH->>RH: full_tick (div=23): sclk<=0 -> negedge sclk shifts rsp_shift
    end
    MH->>RH: Hold sclk=0, cs_n=0 for 12 clks (t_CSH), then cs_n<=1 & spi_done=1
    FSM->>FSM: ST_VERIFY (1 clk): check (rx_crc==0) && (rx_data[15:11]==5'b11111)
```

### Timing Budget Across All PVT Corners

| Phase (`u_fsm` / `u_spi_handler`) | `clk` Cycles | Slow Corner ($7.2\text{ MHz}$) | Nominal ($12.0\text{ MHz}$) | Fast Corner ($16.8\text{ MHz}$) |
| :--- | :---: | :---: | :---: | :---: |
| `T_clk` | 1 | $138.89\text{ ns}$ | $83.33\text{ ns}$ | $59.52\text{ ns}$ |
| `SCLK` Frequency (`clk/24`) | 24 / bit | $300.0\text{ kHz}$ ($3.33\,\mu\text{s}$) | $500.0\text{ kHz}$ ($2.00\,\mu\text{s}$) | $700.0\text{ kHz}$ ($1.43\,\mu\text{s}$) |
| `SPI_CSS` + 1st low half (`t_CSS`) | $12 + 12 = 24$ | $3.33\,\mu\text{s}$ | $2.00\,\mu\text{s}$ | $1.43\,\mu\text{s}$ |
| `SPI_SHIFT` (Frame 1 TX, 16 bits) | $384$ | $53.33\,\mu\text{s}$ | $32.00\,\mu\text{s}$ | $22.86\,\mu\text{s}$ |
| `SPI_CSH` (`t_CSH`) | $12$ | $1.67\,\mu\text{s}$ | $1.00\,\mu\text{s}$ | $0.71\,\mu\text{s}$ |
| `ST_WAIT_PROC` | $72$ | $10.00\,\mu\text{s}$ | $6.00\,\mu\text{s}$ | $4.29\,\mu\text{s}$ ($> 4\,T_{\text{rom\_clk}}$) |
| Frame 2 (`SPI_CSS` + `SPI_SHIFT` + `SPI_CSH`) | $408$ | $56.67\,\mu\text{s}$ | $34.00\,\mu\text{s}$ | $24.29\,\mu\text{s}$ |
| **Total 1-Attempt Boot** (`rst_n` $\rightarrow$ `trim_valid`) | **$892$** (3 sync/idle + 888 active + 1 verify) | **$123.89\,\mu\text{s}$** | **$74.33\,\mu\text{s}$** | **$53.10\,\mu\text{s}$** |

---

## 7. Why Dummy-Byte Value Detection (`8'h00` / `8'hFF`) Fails for Trimming Registers

A common beginner mistake in SPI slave interfaces is trying to stream command and response inside a **single continuous SPI frame** by having the slave drive a "busy/dummy" sentinel byte like `8'h00` or `8'hFF` on `MISO` until the ROM lookup finishes, while the master polls until it sees a byte $\ne$ `8'h00` / `8'hFF`.

**Why that breaks catastrophically for trimming registers:**
1. **Valid Trim Data Can Be Anything (`8'h00` .. `8'hFF`):** Trimming registers encode binary calibration offsets (e.g., `8'h00` = minimum trim / zero offset, `8'hFF` = maximum trim / erased flash/ROM state, `8'hA5`, `8'h5A`). If the master treats `8'h00` or `8'hFF` as a "not ready" dummy byte, legitimate devices programmed with `8'h00` or `8'hFF` hang forever or falsely reject valid silicon calibration!
2. **No Framing Integrity Check:** A value-based sentinel cannot tell the difference between a real `8'hA5` trim byte and a bit-flipped `8'hFF -> 8'hA5` transmission error caused by board noise.

**How Our Architecture Solves Both Problems:**
1. **Deterministic Two-Frame Timing (`WAIT_PROC` = 72 `clk` cycles):** The master never guesses when the ROM is ready. It releases `cs_n = 1`, halts `sclk = 0` for $72$ `clk` cycles ($\ge 4.29\,\mu\text{s}$ even at $+40\%$ fast corner), and guarantees by construction that `rsp_frame_buf[15:0]` has already settled before Frame 2 begins.
2. **Protocol Framing + CRC-3:** Frame 2 transmits `{ADDR[15:12], R/W[11], DATA[10:3], CRC3[2:0]}`. Because verification depends solely on `rx_crc == 3'b000` and the echoed header `{4'b1111, 1'b1}`, **every single 8-bit data value from `8'h00` to `8'hFF` is accepted equally**—proven in Suite 1 of `tb_spi_trim_top.v` across `8'h00`, `8'hFF`, `8'hA5`, and `8'h5A`.
