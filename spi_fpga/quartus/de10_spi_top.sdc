# ==============================================================================
# TimeQuest Timing Constraints (SDC) for DE10-Standard SPI Master-Slave System
# Target Device: Cyclone V 5CSXFC6D6F31C6
# ==============================================================================

# 1. Base Board Clock: 50 MHz (PIN_AF14)
create_clock -name CLOCK_50 -period 20.000 -waveform { 0.000 10.000 } [get_ports CLOCK_50]

# 2. Derive Cyclone V PLL Clocks (outclk_0 = 12.0 MHz, outclk_1 = 1.0 MHz)
derive_pll_clocks

# 3. Clock Uncertainty (Jitter & Margins)
derive_clock_uncertainty

# 4. Generated SPI Clock (sclk = 500 kHz = clk_12m / 24)
set clk_12m_pin [get_pins -compatibility_mode {u_pll|pll_0|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk}]
set clk_12m_clk [get_clocks {*general[0].gpll~PLL_OUTPUT_COUNTER|divclk}]
set clk_1m_clk  [get_clocks {*general[1].gpll~PLL_OUTPUT_COUNTER|divclk}]

create_generated_clock -name spi_sclk \
    -source $clk_12m_pin \
    -divide_by 24 \
    [get_registers {u_spi_master|u_spi_handler|sclk}]

# 5. Asynchronous Human I/O & Debug GPIO False Paths
set_false_path -from [get_ports {KEY[*]}]
set_false_path -from [get_ports {SW[*]}]
set_false_path -to   [get_ports {LEDR[*]}]
set_false_path -to   [get_ports {HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]
set_false_path -to   [get_ports {GPIO[*]}]

# 6. SPI Mode 0 Half-Cycle Timing (12 MHz Master <-> 500 kHz SCLK Slave)
# Master launches MOSI on SCLK falling edge (12 cycles of 12 MHz before SCLK rising edge).
# Slave launches MISO on SCLK falling edge (12 cycles of 12 MHz before Master samples on SCLK rising edge).
# Therefore setup = 12 cycles (1000 ns) and hold = 23 cycles (half-cycle hold relative to launch/latch).
set_multicycle_path -setup -start -from $clk_12m_clk -to [get_clocks {spi_sclk}] 12
set_multicycle_path -hold  -start -from $clk_12m_clk -to [get_clocks {spi_sclk}] 23

set_multicycle_path -setup -end   -from [get_clocks {spi_sclk}] -to $clk_12m_clk 12
set_multicycle_path -hold  -end   -from [get_clocks {spi_sclk}] -to $clk_12m_clk 23

# 7. Clock-Domain Crossing (CDC) Constraints
# 7a. 2-FF Toggle & Control Synchronizers (CLOCK_50 <-> clk_12m)
set_false_path -from [get_clocks {CLOCK_50}] -to [get_registers {cmd_req_sync1_12m fault_arm_sync1_12m fault_cont_sync1_12m}]
set_false_path -from $clk_12m_clk -to [get_registers {cmd_ack_sync1_50 rsp_done_sync1_50 inj_once_sync1_50}]

# 7b. Static MCP Bundles (CLOCK_50 <-> clk_12m, guarded by toggle handshake)
set_max_delay -from [get_registers {cmd_rw_hold_50 cmd_addr_hold_50* cmd_wdata_hold_50*}] -to [get_registers {cmd_rw_12m cmd_addr_12m* cmd_wdata_12m*}] 40.000
set_max_delay -from [get_registers {rsp_valid_hold_12m rsp_crc_err_hold_12m rsp_retry_cnt_hold_12m* rsp_rdata_hold_12m*}] -to [get_registers {valid_50 crc_err_50 retry_cnt_50* rdata_50*}] 40.000

# 7c. Slave SCLK <-> 1 MHz Slave Core CDC (guarded by cmd_tog + 6 us WAIT_PROC)
set_false_path -from [get_registers {u_spi_slave|u_spi_handler|cmd_tog}] -to [get_registers {u_spi_slave|u_core|cmd_tog_sync1}]
set_max_delay -from [get_registers {u_spi_slave|u_spi_handler|latched_cmd*}] -to $clk_1m_clk 80.000
set_max_delay -from [get_registers {u_spi_slave|u_core|rsp_frame_buf*}] -to [get_clocks {spi_sclk}] 80.000

# 7d. Async cs_n reset path in spi_slave_handler (cs_n is driven by clk_12m, deasserted >=1 us before sclk)
set_false_path -from [get_registers {u_spi_master|u_spi_handler|cs_n}] -to [get_registers {u_spi_slave|u_spi_handler|*}]

# 8. Signal Tap II Asynchronous Oversampling Probes (50 MHz sampling 12M/1M/500k domains)
set_false_path -from $clk_12m_clk           -to [get_registers {*auto_signaltap_0*}]
set_false_path -from $clk_1m_clk            -to [get_registers {*auto_signaltap_0*}]
set_false_path -from [get_clocks {spi_sclk}] -to [get_registers {*auto_signaltap_0*}]
