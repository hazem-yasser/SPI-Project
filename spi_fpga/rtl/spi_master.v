// =============================================================================
// Module      : spi_master
// Description : SPI Mode 0 (CPOL=0, CPHA=0) Runtime Master & Auto-Boot Controller
//               Modular structural top integrating:
//                 1. u_fsm         (spi_master_fsm)     : Reset sync, boot + runtime
//                                    FSM, WAIT_PROC timer, retry & verify logic
//                 2. u_spi_handler (spi_master_handler) : Modulo-24 enable gen,
//                                    SPI Mode 0 TX/RX shifter & running CRC-3
//
// Clocking    : Strictly single clock domain (posedge clk, 12 MHz).
// =============================================================================
`timescale 1ns/1ps

module spi_master #(
    parameter [3:0] BOOT_ADDR        = 4'hF,  // Auto-boot target address on reset
    parameter [3:0] MAX_RETRIES      = 4'd3,  // Retries after initial fail
    parameter [6:0] CSS_CYCLES       = 7'd12, // t_CSS wait (clk cycles)
    parameter [6:0] CSH_CYCLES       = 7'd12, // t_CSH hold (clk cycles)
    parameter [6:0] WAIT_PROC_CYCLES = 7'd72  // Stopped-SCLK slave proc wait
) (
    input  wire       clk,         // 12 MHz system clock
    input  wire       rst_n,       // Active-low asynchronous reset
    input  wire       i_start,     // Start runtime transaction (rising edge)
    input  wire       i_rw,        // 1 = Read, 0 = Write
    input  wire [3:0] i_addr,      // 4-bit target slave address
    input  wire [7:0] i_wdata,     // 8-bit write data
    input  wire       miso,        // SPI Master-In Slave-Out
    output wire       sclk,        // SPI Clock = clk / 24 (500 kHz @ 12 MHz)
    output wire       cs_n,        // Active-low SPI Chip Select
    output wire       mosi,        // SPI Master-Out Slave-In (MSB-first)
    output wire       o_busy,      // Transaction in progress (including boot)
    output wire       o_done,      // 1-clk pulse upon transaction completion
    output wire [7:0] o_rdata,     // Verified 8-bit read data
    output wire       o_valid,     // Last completed transaction succeeded
    output wire       o_crc_err,   // Last completed transaction failed all retries
    output wire [3:0] o_retry_cnt, // Retry count (0..MAX_RETRIES)
    output wire [2:0] o_fsm_state  // FSM state for debug / Signal Tap probing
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
    // Submodule 1: Runtime + Auto-Boot Control FSM & Verification
    // -------------------------------------------------------------------------
    spi_master_fsm #(
        .BOOT_ADDR        (BOOT_ADDR),
        .MAX_RETRIES      (MAX_RETRIES),
        .WAIT_PROC_CYCLES (WAIT_PROC_CYCLES)
    ) u_fsm (
        .clk         (clk),
        .rst_n       (rst_n),
        .i_start     (i_start),
        .i_rw        (i_rw),
        .i_addr      (i_addr),
        .i_wdata     (i_wdata),
        .o_busy      (o_busy),
        .o_done      (o_done),
        .o_rdata     (o_rdata),
        .o_valid     (o_valid),
        .o_crc_err   (o_crc_err),
        .o_retry_cnt (o_retry_cnt),
        .o_fsm_state (o_fsm_state),
        .spi_done    (spi_done),
        .rx_data     (spi_rx_data),
        .rx_crc      (spi_rx_crc),
        .spi_start   (spi_start),
        .spi_rx_mode (spi_rx_mode),
        .spi_tx_data (spi_tx_data)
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
