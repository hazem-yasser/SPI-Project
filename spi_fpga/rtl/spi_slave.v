// =============================================================================
// Module      : spi_slave
// Description : Synthesizable 1 MHz SPI Mode 0 16x8 R/W RAM Slave
//               Modular structural top integrating:
//                 1. u_spi_handler (spi_slave_handler) : Direct sclk capture/CRC,
//                                  1-bit cmd_tog CDC launch, glitch-free MISO TX
//                 2. u_core        (spi_slave_core)    : 1 MHz clk_1m 2-FF toggle
//                                  sync, 16x8 R/W RAM & response CRC builder
// =============================================================================
`timescale 1ns/1ps

module spi_slave #(
    parameter [7:0] INIT_TRIM = 8'h23
) (
    input  wire clk_1m,   // Internal 1 MHz slave clock (asynchronous to sclk)
    input  wire rst_n,    // Active-low asynchronous reset
    input  wire sclk,     // SPI Clock from master (Mode 0: CPOL=0, CPHA=0)
    input  wire cs_n,     // Active-low SPI Chip Select
    input  wire mosi,     // SPI Master-Out Slave-In
    output wire miso,     // SPI Master-In Slave-Out
    output wire o_cmd_tog // Internal CDC toggle strobe for debug / Signal Tap
);

    // -------------------------------------------------------------------------
    // Explicit CDC & Static MCP Interconnect (u_spi_handler <-> u_core)
    // -------------------------------------------------------------------------
    wire [15:0] cmd_frame; // Static latched command frame (MCP: sclk -> clk_1m)
    wire        cmd_tog;   // 1-bit toggle CDC strobe (sclk -> clk_1m)
    wire [15:0] rsp_frame; // Static response frame (MCP: clk_1m -> sclk)

    assign o_cmd_tog = cmd_tog;

    // -------------------------------------------------------------------------
    // Submodule 1: SPI Mode 0 Slave Physical Handler (sclk domain)
    // -------------------------------------------------------------------------
    spi_slave_handler u_spi_handler (
        .rst_n     (rst_n),
        .sclk      (sclk),
        .cs_n      (cs_n),
        .mosi      (mosi),
        .miso      (miso),
        .rsp_frame (rsp_frame),
        .cmd_frame (cmd_frame),
        .cmd_tog   (cmd_tog)
    );

    // -------------------------------------------------------------------------
    // Submodule 2: 1 MHz R/W RAM Core, CDC Synchronizer & CRC Builder
    // -------------------------------------------------------------------------
    spi_slave_core #(
        .INIT_TRIM (INIT_TRIM)
    ) u_core (
        .clk_1m    (clk_1m),
        .rst_n     (rst_n),
        .cmd_tog   (cmd_tog),
        .cmd_frame (cmd_frame),
        .rsp_frame (rsp_frame)
    );

endmodule
