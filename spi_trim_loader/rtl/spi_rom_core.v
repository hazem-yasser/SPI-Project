// =============================================================================
// Module      : spi_rom_core
// Description : 1 MHz ROM Clock Domain Synchronizer, 16x8 Memory & CRC Builder
//               Synchronizes 1-bit cmd_tog via 2-FF sync + edge detector, then
//               reads static MCP bus cmd_frame[15:0] while sclk is stopped
//               during master WAIT_PROC, computes response CRC-3, and latches
//               rsp_frame_buf[15:0] (rsp_frame).
// =============================================================================
`timescale 1ns/1ps

module spi_rom_core #(
    parameter [7:0] INIT_TRIM = 8'h23
) (
    input  wire        rom_clk,   // Internal 1 MHz ROM clock
    input  wire        rst_n,     // Active-low asynchronous reset
    input  wire        cmd_tog,   // 1-bit toggle CDC signal from spi_rom_handler
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] cmd_frame, // Static MCP command frame (bits [10:0] reserved)
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [15:0] rsp_frame  // Static 16-bit response frame to spi_rom_handler
);

    // -------------------------------------------------------------------------
    // 16 x 8-bit ROM Memory Array
    //   Words 0..14 hold deterministic non-zero patterns to detect address bugs;
    //   Word 15 (4'b1111) holds the chip trimming byte.
    // -------------------------------------------------------------------------
    reg [7:0] rom_mem [0:15];
    integer init_idx;

    initial begin
        for (init_idx = 0; init_idx < 15; init_idx = init_idx + 1) begin
            rom_mem[init_idx] = 8'h10 + init_idx[7:0];
        end
        rom_mem[4'b1111] = INIT_TRIM;
    end

    // -------------------------------------------------------------------------
    // CRC-3 Functions: G(x) = x^3 + x + 1 (4'b1011), Seed = 3'b000
    // -------------------------------------------------------------------------
    function [2:0] crc3_step;
        input [2:0] crc_cur;
        input       d_in;
        reg         fb;
        begin
            fb        = crc_cur[2] ^ d_in;
            crc3_step = {crc_cur[1], crc_cur[0] ^ fb, fb};
        end
    endfunction

    function [2:0] calc_crc3_13;
        input [12:0] payload;
        integer      idx;
        reg   [2:0]  crc_acc;
        begin
            crc_acc = 3'b000;
            for (idx = 12; idx >= 0; idx = idx - 1) begin
                crc_acc = crc3_step(crc_acc, payload[idx]);
            end
            calc_crc3_13 = crc_acc;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Domain 2: 1 MHz ROM Clock Synchronizer, Lookup & Response Builder
    //   2-FF sync on cmd_tog + edge detector -> safe static MCP read of
    //   cmd_frame[15:0] while sclk is stopped during WAIT_PROC.
    // -------------------------------------------------------------------------
    reg        cmd_tog_sync1;
    reg        cmd_tog_sync2;
    reg        cmd_tog_prev;
    reg [15:0] rsp_frame_buf;

    wire        cmd_tog_edge = cmd_tog_sync2 ^ cmd_tog_prev;
    wire [3:0]  cmd_addr     = cmd_frame[15:12];
    wire        cmd_rw       = cmd_frame[11];
    wire [7:0]  rom_rd_data  = rom_mem[cmd_addr];
    wire [12:0] rsp_payload  = {cmd_addr, cmd_rw, rom_rd_data};
    wire [2:0]  rsp_crc3     = calc_crc3_13(rsp_payload);
    wire [15:0] next_rsp     = {rsp_payload, rsp_crc3};

    always @(posedge rom_clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_tog_sync1 <= 1'b0;
            cmd_tog_sync2 <= 1'b0;
            cmd_tog_prev  <= 1'b0;
            rsp_frame_buf <= 16'h0000;
        end else begin
            cmd_tog_sync1 <= cmd_tog;
            cmd_tog_sync2 <= cmd_tog_sync1;
            cmd_tog_prev  <= cmd_tog_sync2;
            if (cmd_tog_edge && cmd_rw) begin
                rsp_frame_buf <= next_rsp;
            end
        end
    end

    assign rsp_frame = rsp_frame_buf;

endmodule
