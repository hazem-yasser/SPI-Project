// =============================================================================
// Module      : spi_slave_core
// Description : 1 MHz Clock Domain Synchronizer, 16x8 R/W RAM & CRC Builder
//               Synchronizes 1-bit cmd_tog via 2-FF sync + edge detector, then
//               reads static MCP bus cmd_frame[15:0] while sclk is stopped
//               during master WAIT_PROC:
//                 - cmd_rw == 1 (Read)  : reads mem[cmd_addr] and builds
//                   {cmd_addr, 1'b1, mem[cmd_addr], crc3}
//                 - cmd_rw == 0 (Write) : writes mem[cmd_addr] <= cmd_data and
//                   builds ACK {cmd_addr, 1'b0, cmd_data, crc3}
//               Memory initializes on reset: 0..14 -> 8'h10+i, 15 -> INIT_TRIM.
// =============================================================================
`timescale 1ns/1ps

module spi_slave_core #(
    parameter [7:0] INIT_TRIM = 8'h23
) (
    input  wire        clk_1m,    // Internal 1 MHz slave clock
    input  wire        rst_n,     // Active-low asynchronous reset
    input  wire        cmd_tog,   // 1-bit toggle CDC signal from spi_slave_handler
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] cmd_frame, // Static MCP command frame ([2:0] already CRC-checked)
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [15:0] rsp_frame  // Static 16-bit response frame to spi_slave_handler
);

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
    // 16 x 8-bit R/W RAM Array + 2-FF Toggle Synchronizer (1 MHz clk_1m)
    // -------------------------------------------------------------------------
    reg [7:0] mem [0:15];

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_tog_sync1;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_tog_sync2;
    reg        cmd_tog_prev;
    reg [15:0] rsp_frame_buf;

    wire        cmd_tog_edge = cmd_tog_sync2 ^ cmd_tog_prev;
    wire [3:0]  cmd_addr     = cmd_frame[15:12];
    wire        cmd_rw       = cmd_frame[11];
    wire [7:0]  cmd_data     = cmd_frame[10:3];
    wire [7:0]  mem_rd_data  = mem[cmd_addr];
    wire [7:0]  rsp_data     = cmd_rw ? mem_rd_data : cmd_data;
    wire [12:0] rsp_payload  = {cmd_addr, cmd_rw, rsp_data};
    wire [2:0]  rsp_crc3     = calc_crc3_13(rsp_payload);
    wire [15:0] next_rsp     = {rsp_payload, rsp_crc3};

    always @(posedge clk_1m or negedge rst_n) begin
        if (!rst_n) begin : reset_init
            integer init_idx;
            cmd_tog_sync1 <= 1'b0;
            cmd_tog_sync2 <= 1'b0;
            cmd_tog_prev  <= 1'b0;
            rsp_frame_buf <= 16'h0000;
            for (init_idx = 0; init_idx < 15; init_idx = init_idx + 1) begin
                mem[init_idx] <= 8'h10 + init_idx[7:0];
            end
            mem[15] <= INIT_TRIM;
        end else begin
            cmd_tog_sync1 <= cmd_tog;
            cmd_tog_sync2 <= cmd_tog_sync1;
            cmd_tog_prev  <= cmd_tog_sync2;
            if (cmd_tog_edge) begin
                if (!cmd_rw) begin
                    mem[cmd_addr] <= cmd_data;
                end
                rsp_frame_buf <= next_rsp;
            end
        end
    end

    assign rsp_frame = rsp_frame_buf;

endmodule
