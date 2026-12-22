// =============================================================================
// Module      : spi_trim_master
// Description : Autonomous SPI Mode 0 (CPOL=0, CPHA=0) Master Boot-Loader
//               Modular structural top integrating:
//                 1. u_fsm         (spi_trim_fsm)       : Reset sync, boot FSM,
//                                    WAIT_PROC timer, retry & verify logic
//                 2. u_spi_handler (spi_master_handler) : Modulo-24 enable gen,
//                                    SPI Mode 0 TX/RX shifter & running CRC-3
//
// Clocking    : Strictly single clock domain (posedge clk). All flip-flops in
//               both submodules share a single STA clock tree.
// =============================================================================
`timescale 1ns/1ps

module spi_trim_master #(
    parameter [3:0] TRIM_ADDR        = 4'b1111, // Last ROM entry (word 15)
    parameter [3:0] MAX_RETRIES      = 4'd3,    // Retries after initial fail
    parameter [6:0] CSS_CYCLES       = 7'd12,   // t_CSS wait (clk cycles)
    parameter [6:0] CSH_CYCLES       = 7'd12,   // t_CSH hold (clk cycles)
    parameter [6:0] WAIT_PROC_CYCLES = 7'd72    // Stopped-SCLK ROM proc wait
) (
    input  wire       clk,        // System clock: 12 MHz +/- 40% (7.2..16.8 MHz)
    input  wire       rst_n,      // Active-low asynchronous reset
    input  wire       miso,       // SPI Master-In Slave-Out
    output wire       sclk,       // SPI Clock = clk / 24 (50% duty cycle)
    output wire       cs_n,       // Active-low SPI Chip Select
    output wire       mosi,       // SPI Master-Out Slave-In (MSB-first)
    output wire [7:0] trim_reg,   // Latched 8-bit trimming value
    output wire       trim_valid, // Asserted high once trim_reg is verified
    output wire       crc_err     // Asserted high if verification fails > MAX_RETRIES
);

    // -------------------------------------------------------------------------
    // Internal Control & Datapath Interconnect (u_fsm <-> u_spi_handler)
    // -------------------------------------------------------------------------
    wire        spi_start;
    wire        spi_rx_mode;
    wire [15:0] spi_tx_data;
    wire        spi_done;
    wire [15:0] spi_rx_data;
    wire [2:0]  spi_rx_crc;

    // -------------------------------------------------------------------------
    // Submodule 1: Autonomous Boot Control FSM & Verification
    // -------------------------------------------------------------------------
    spi_trim_fsm #(
        .TRIM_ADDR        (TRIM_ADDR),
        .MAX_RETRIES      (MAX_RETRIES),
        .WAIT_PROC_CYCLES (WAIT_PROC_CYCLES)
    ) u_fsm (
        .clk         (clk),
        .rst_n       (rst_n),
        .spi_done    (spi_done),
        .rx_data     (spi_rx_data),
        .rx_crc      (spi_rx_crc),
        .spi_start   (spi_start),
        .spi_rx_mode (spi_rx_mode),
        .spi_tx_data (spi_tx_data),
        .trim_reg    (trim_reg),
        .trim_valid  (trim_valid),
        .crc_err     (crc_err)
    );

    // -------------------------------------------------------------------------
    // Submodule 2: Single-Clock SPI Mode 0 Physical Handler & CRC-3 Checker
    // -------------------------------------------------------------------------
    spi_master_handler #(
        .CSS_CYCLES (CSS_CYCLES),
        .CSH_CYCLES (CSH_CYCLES)
    ) u_spi_handler (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (spi_start),
        .rx_mode (spi_rx_mode),
        .tx_data (spi_tx_data),
        .done    (spi_done),
        .rx_data (spi_rx_data),
        .rx_crc  (spi_rx_crc),
        .miso    (miso),
        .sclk    (sclk),
        .cs_n    (cs_n),
        .mosi    (mosi)
    );

endmodule
