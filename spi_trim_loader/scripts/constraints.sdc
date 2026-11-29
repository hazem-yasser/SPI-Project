# =============================================================================
# File        : scripts/constraints.sdc
# Description : Reference Synopsys Design Constraints (SDC) for modular
#               spi_trim_master (u_fsm + u_spi_handler) and top-level
#               spi_trim_master + spi_rom_model (u_spi_handler + u_rom) STA.
#
# Timing Corners:
#   - clk     : 12 MHz +/- 40% -> Worst-case fast corner = 16.8 MHz (T = 59.524 ns)
#   - sclk    : clk / 24       -> Worst-case fast corner = 700 kHz  (T = 1428.571 ns)
#   - rom_clk : 1.0 MHz fixed  -> T = 1000.0 ns
# =============================================================================

# -----------------------------------------------------------------------------
# 1. Primary & Generated Clocks
# -----------------------------------------------------------------------------
# Master system clock constrained at +40% fast corner (16.8 MHz) for setup STA
create_clock -name clk -period 59.524 -waveform {0.0 29.762} [get_ports clk]

# ROM internal asynchronous clock (1.0 MHz)
create_clock -name rom_clk -period 1000.000 -waveform {0.0 500.000} [get_ports rom_clk]

# Generated SPI clock (clk / 24 -> 700 kHz max)
# Note: Inside u_master/u_spi_handler, sclk is purely a data-launched FF output;
# inside u_rom/u_spi_handler, sclk acts as an actual clock tree driving capture/launch FFs.
create_generated_clock -name sclk \
    -source [get_ports clk] \
    -divide_by 24 \
    [get_pins u_master/u_spi_handler/sclk_reg/Q]

# Clock uncertainty (jitter + margin)
set_clock_uncertainty -setup 0.500 [get_clocks clk]
set_clock_uncertainty -hold  0.150 [get_clocks clk]
set_clock_uncertainty -setup 1.000 [get_clocks rom_clk]
set_clock_uncertainty -hold  0.200 [get_clocks rom_clk]
set_clock_uncertainty -setup 0.500 [get_clocks sclk]
set_clock_uncertainty -hold  0.150 [get_clocks sclk]

# -----------------------------------------------------------------------------
# 2. Asynchronous Reset Path
# -----------------------------------------------------------------------------
# rst_n is asynchronously asserted and synchronized internally via u_master/u_fsm/rst_sync[1:0]
# (and asynchronously resets u_rom/u_spi_handler/latched_cmd, cmd_tog, and u_rom/u_rom).
# Recovery/removal on the first sync stage is protected by the 2-FF bridge.
set_false_path -from [get_ports rst_n]

# -----------------------------------------------------------------------------
# 3. Clock Domain Crossing (CDC) & Multi-Cycle Path (MCP) Constraints
# -----------------------------------------------------------------------------
# clk/sclk and rom_clk have no deterministic phase relationship (asynchronous).
#
# IMPORTANT STA PRECEDENCE RULE:
#   In Synopsys PrimeTime / OpenSTA, `set_clock_groups -asynchronous` has higher
#   precedence than (or generates false paths that discard) `set_max_delay`.
#   Similarly, placing `set_false_path` on the exact same `-from/-to` as
#   `set_max_delay` overrides and disables the max-delay check.
#   Therefore, instead of a blanket `set_clock_groups -asynchronous`, we apply
#   explicit per-path `set_max_delay` bounds on the CDC/MCP transfer paths and
#   `set_false_path` only on truly static-during-use reverse paths:
#
#   # Alternative pure-async flow (use ONLY if tool supports -datapath_only):
#   # set_clock_groups -asynchronous -group [get_clocks {clk sclk}] -group [get_clocks rom_clk]

# (a) 1-bit Toggle Synchronizer Path:
#     u_rom/u_spi_handler/cmd_tog (sclk) -> u_rom/u_rom/cmd_tog_sync1 (rom_clk)
#     Bound combinational + routing delay tightly (< 10 ns << 1000 ns rom_clk)
#     so the toggle signal experiences minimal skew before the 2-FF sync.
set_max_delay 10.000 \
    -from [get_cells u_rom/u_spi_handler/cmd_tog_reg] \
    -to   [get_cells u_rom/u_rom/cmd_tog_sync1_reg]

# (b) Multi-Cycle Path (MCP) Static Data Bus:
#     u_rom/u_spi_handler/latched_cmd[15:0] -> u_rom/u_rom/rsp_frame_buf[15:0]
#     latched_cmd[15:0] updates ONLY on the 16th posedge sclk of Frame 1 and stays
#     100% static throughout WAIT_PROC (72 clk cycles >= 4285.7 ns at 16.8 MHz).
#     rom_clk does not sample latched_cmd until cmd_tog passes the 2-FF sync
#     (at least 2 rom_clk cycles = 2000 ns later). Bounding the ROM lookup +
#     CRC-3 combinational path to <= 100 ns leaves > 1900 ns margin.
set_max_delay 100.000 \
    -from [get_cells u_rom/u_spi_handler/latched_cmd_reg*] \
    -to   [get_cells u_rom/u_rom/rsp_frame_buf_reg*]

# (c) Reverse Static Response Path:
#     u_rom/u_rom/rsp_frame_buf[15:0] (rom_clk) -> MISO / Frame 2 RX
#     rsp_frame_buf settles inside WAIT_PROC before Frame 2 CS_N asserts low,
#     remaining completely static during all 16 bits of Frame 2.
set_false_path \
    -from [get_cells u_rom/u_rom/rsp_frame_buf_reg*] \
    -to   [get_cells u_rom/u_spi_handler/rsp_shift_reg*]

set_false_path \
    -from [get_cells u_rom/u_rom/rsp_frame_buf_reg*] \
    -to   [get_cells {u_master/u_spi_handler/rx_shift_reg* u_master/u_spi_handler/rx_crc_reg*}]

# -----------------------------------------------------------------------------
# 4. SPI Master I/O Interface Timing (Standalone spi_trim_master reference)
# -----------------------------------------------------------------------------
# MISO is launched by the slave on negedge sclk (half an sclk period = 12 clk
# cycles = 714.29 ns before master's half_tick sample!). Even accounting for
# PCB + ROM t_CO (< 20 ns), master setup margin exceeds 690 ns.
set_input_delay  -clock [get_clocks clk] -max 20.000 [get_ports miso]
set_input_delay  -clock [get_clocks clk] -min  1.000 [get_ports miso]

# Downstream chip registers consuming trim_reg[7:0], trim_valid, crc_err
set_output_delay -clock [get_clocks clk] -max  5.000 [get_ports {trim_reg[*] trim_valid crc_err}]
set_output_delay -clock [get_clocks clk] -min  0.500 [get_ports {trim_reg[*] trim_valid crc_err}]

# SPI bus outputs (sclk, cs_n, mosi) launched on posedge clk
set_output_delay -clock [get_clocks clk] -max  5.000 [get_ports {sclk cs_n mosi}]
set_output_delay -clock [get_clocks clk] -min  0.500 [get_ports {sclk cs_n mosi}]
