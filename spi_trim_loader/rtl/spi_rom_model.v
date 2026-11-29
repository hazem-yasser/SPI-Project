// =============================================================================
// Module      : spi_rom_model
// Description : Behavioral / Synthesizable 1 MHz SPI Mode 0 ROM Slave Model
//               Modular structural top integrating:
//                 1. u_spi_handler (spi_rom_handler) : Direct sclk capture/CRC,
//                                  1-bit cmd_tog CDC launch, glitch-free MISO TX
//                 2. u_rom         (spi_rom_core)    : 1 MHz rom_clk 2-FF toggle
//                                  sync, 16x8 ROM lookup & response CRC builder
//
// CDC Design  : Does NOT oversample sclk with rom_clk (avoids Nyquist failure
//               at 700 kHz sclk fast corner vs 1 MHz rom_clk). The explicit
//               CDC boundary sits cleanly between u_spi_handler and u_rom.
// =============================================================================
`timescale 1ns/1ps

module spi_rom_model #(
    parameter [7:0] INIT_TRIM = 8'h23
) (
    input  wire rom_clk, // Internal 1 MHz ROM clock (asynchronous to sclk)
    input  wire rst_n,   // Active-low asynchronous reset
    input  wire sclk,    // SPI Clock from master (Mode 0: CPOL=0, CPHA=0)
    input  wire cs_n,    // Active-low SPI Chip Select
    input  wire mosi,    // SPI Master-Out Slave-In
    output wire miso     // SPI Master-In Slave-Out
);

    // -------------------------------------------------------------------------
    // Explicit CDC & Static MCP Interconnect (u_spi_handler <-> u_rom)
    // -------------------------------------------------------------------------
    wire [15:0] cmd_frame; // Static latched command frame (MCP: sclk -> rom_clk)
    wire        cmd_tog;   // 1-bit toggle CDC strobe (sclk -> rom_clk)
    wire [15:0] rsp_frame; // Static response frame (MCP: rom_clk -> sclk)

    // -------------------------------------------------------------------------
    // Submodule 1: SPI Mode 0 Slave Physical Handler (sclk domain)
    // -------------------------------------------------------------------------
    spi_rom_handler u_spi_handler (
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
    // Submodule 2: 1 MHz ROM Memory Core, CDC Synchronizer & CRC Builder
    // -------------------------------------------------------------------------
    spi_rom_core #(
        .INIT_TRIM (INIT_TRIM)
    ) u_rom (
        .rom_clk   (rom_clk),
        .rst_n     (rst_n),
        .cmd_tog   (cmd_tog),
        .cmd_frame (cmd_frame),
        .rsp_frame (rsp_frame)
    );

endmodule
