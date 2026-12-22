# ==============================================================================
# Timing constraints: spi_generic on the DE10-Standard (5CSXFC6D6F31C6)
#
# Shorter than spi_fpga's SDC on purpose:
#   * SCLK clocks nothing any more (the slave oversamples it at 50 MHz),
#     so there is no generated clock and no multicycle path.
#   * The UI and the master share clk_12m, so there is no UI <-> master
#     handshake to constrain.
#   * The only crossings are the SPI wires themselves (see section 4).
# Written by hand, not yet run through Timing Analyzer.
# ==============================================================================

# 1. Clocks
create_clock -name CLOCK_50 -period 20.000 [get_ports CLOCK_50]
derive_pll_clocks
derive_clock_uncertainty

set clk_12m [get_clocks {*general[0].gpll~PLL_OUTPUT_COUNTER|divclk}]

# 2. Human I/O: buttons, switches, LEDs, 7-segment
set_false_path -from [get_ports {KEY[*] SW[*]}]
set_false_path -to   [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]

# 3. SPI pins. The bus runs at 500 kHz: every bit is held for 1 us before it
#    is sampled, so the pin delays (a few ns) do not matter. MISO is read back
#    from the pin by the master half an SCLK period after the slave drives it.
set_false_path -to   [get_ports {SPI_SCLK SPI_CS0_N SPI_CS1_N SPI_MOSI SPI_MISO}]
set_false_path -from [get_ports {SPI_MISO}]

# 4. Master (clk_12m) <-> slave (CLOCK_50). The slave is treated like another
#    chip: its inputs go through spi_ip_sync (2 flops) and the master samples
#    MISO a half SCLK period (1 us) after it changes. No path between the two
#    clocks needs single-cycle timing.
set_clock_groups -asynchronous -group [get_clocks {CLOCK_50}] -group $clk_12m

# 5. Reset bridges: nothing to add. KEY[0] into the bridges is already cut in
#    section 2. Recovery/removal from the bridge OUTPUTS is timed normally,
#    because they are synchronous to their own clock (this is the point of
#    the bridges: spi_fpga's trim loader false-pathed the raw reset instead).
