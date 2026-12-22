// =============================================================================
// Module      : spi_trim_fsm
// Description : Autonomous Boot Control FSM for spi_trim_master
//               Sequences reset release synchronization, Frame 1 Read command,
//               72-clk stopped-SCLK ROM processing wait (WAIT_PROC), Frame 2
//               response capture, CRC-3 + header-echo verification, retries up
//               to MAX_RETRIES, and output latching (trim_reg/trim_valid/crc_err).
//
// Clocking    : Single clock domain (posedge clk), async active-low rst_n.
// =============================================================================
`timescale 1ns/1ps

module spi_trim_fsm #(
    parameter [3:0] TRIM_ADDR        = 4'b1111, // Target ROM entry (default word 15)
    parameter [3:0] MAX_RETRIES      = 4'd3,    // Retries after initial fail
    parameter [6:0] WAIT_PROC_CYCLES = 7'd72    // Stopped-SCLK ROM proc wait
) (
    input  wire        clk,         // System clock (7.2..16.8 MHz)
    input  wire        rst_n,       // Active-low asynchronous reset
    input  wire        spi_done,    // 1-cycle done strobe from spi_master_handler
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] rx_data,     // Captured 16-bit response frame ([2:0] checked via rx_crc)
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [2:0]  rx_crc,      // Running CRC-3 syndrome of captured frame
    output reg         spi_start,   // Combinational start strobe to spi_master_handler
    output reg         spi_rx_mode, // 0: TX spi_tx_data, 1: RX with dummy MOSI=1
    output wire [15:0] spi_tx_data, // Static 16-bit Read command frame
    output reg  [7:0]  trim_reg,    // Latched 8-bit trimming value
    output reg         trim_valid,  // High once trim_reg passes CRC + echo check
    output reg         crc_err      // High if verification fails > MAX_RETRIES
);

    // -------------------------------------------------------------------------
    // FSM State Encoding
    // -------------------------------------------------------------------------
    localparam [2:0] ST_IDLE      = 3'd0;
    localparam [2:0] ST_TX_CMD    = 3'd1;
    localparam [2:0] ST_WAIT_PROC = 3'd2;
    localparam [2:0] ST_RX_RSP    = 3'd3;
    localparam [2:0] ST_VERIFY    = 3'd4;
    localparam [2:0] ST_DONE      = 3'd5;
    localparam [2:0] ST_ERROR     = 3'd6;

    // -------------------------------------------------------------------------
    // CRC-3 Generator: G(x) = x^3 + x + 1 (4'b1011), Seed = 3'b000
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
    // Static 16-bit Read Command Frame: {ADDR[15:12], R/W=1[11], DATA=0[10:3], CRC3[2:0]}
    // -------------------------------------------------------------------------
    wire [12:0] tx_cmd_payload = {TRIM_ADDR, 1'b1, 8'h00};
    wire [2:0]  tx_cmd_crc     = calc_crc3_13(tx_cmd_payload);
    assign      spi_tx_data    = {tx_cmd_payload, tx_cmd_crc};

    // -------------------------------------------------------------------------
    // Safe Cycle Terminal Count (guards against 0 - 1 = 127 unsigned wrap)
    // -------------------------------------------------------------------------
    localparam [6:0] WAIT_PROC_LAST = (WAIT_PROC_CYCLES != 7'd0) ? (WAIT_PROC_CYCLES - 7'd1) : 7'd0;

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [1:0] rst_sync;   // 2-FF reset release synchronizer
    reg [2:0] state;      // Current boot FSM state
    reg [6:0] wait_cnt;   // Cycle counter for WAIT_PROC
    reg [3:0] retry_cnt;  // Retry attempt counter (0..MAX_RETRIES)

    wire rx_frame_ok = (rx_crc == 3'b000) && (rx_data[15:11] == {TRIM_ADDR, 1'b1});

    // -------------------------------------------------------------------------
    // Reset Bridge: Immediate Async Assert, Synchronous Deassert
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_sync <= 2'b00;
        end else begin
            rst_sync <= {rst_sync[0], 1'b1};
        end
    end

    // -------------------------------------------------------------------------
    // Zero-Latency Combinational Handshake to spi_master_handler
    //   Depends strictly on registered state/counters (zero combinational loop
    //   with spi_done) so cs_n asserts on the exact same posedge clk as before.
    // -------------------------------------------------------------------------
    always @(*) begin
        spi_start   = 1'b0;
        spi_rx_mode = 1'b0;

        case (state)
            ST_IDLE: begin
                if (rst_sync[1]) begin
                    spi_start   = 1'b1;
                    spi_rx_mode = 1'b0;
                end
            end

            ST_WAIT_PROC: begin
                if (wait_cnt == WAIT_PROC_LAST) begin
                    spi_start   = 1'b1;
                    spi_rx_mode = 1'b1;
                end
            end

            ST_VERIFY: begin
                if (!rx_frame_ok && (retry_cnt < MAX_RETRIES)) begin
                    spi_start   = 1'b1;
                    spi_rx_mode = 1'b0;
                end
            end

            default: begin
                spi_start   = 1'b0;
                spi_rx_mode = 1'b0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Sequential Boot Protocol FSM & Output Latch
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            wait_cnt   <= 7'd0;
            retry_cnt  <= 4'd0;
            trim_reg   <= 8'h00;
            trim_valid <= 1'b0;
            crc_err    <= 1'b0;
        end else begin
            case (state)
                // IDLE: Wait for synchronized reset release, then launch Frame 1
                ST_IDLE: begin
                    trim_valid <= 1'b0;
                    crc_err    <= 1'b0;
                    if (rst_sync[1]) begin
                        state     <= ST_TX_CMD;
                        wait_cnt  <= 7'd0;
                        retry_cnt <= 4'd0;
                    end
                end

                // TX_CMD: Wait for spi_master_handler to complete Frame 1 (CSS + 16b + CSH)
                ST_TX_CMD: begin
                    if (spi_done) begin
                        state    <= ST_WAIT_PROC;
                        wait_cnt <= 7'd0;
                    end
                end

                // WAIT_PROC: Hold SPI bus idle (cs_n=1, sclk=0) for WAIT_PROC_CYCLES (72 clks)
                // so 1 MHz ROM safely completes 2-FF cmd_tog CDC and lookup.
                ST_WAIT_PROC: begin
                    if (wait_cnt == WAIT_PROC_LAST) begin
                        state    <= ST_RX_RSP;
                        wait_cnt <= 7'd0;
                    end else begin
                        wait_cnt <= wait_cnt + 7'd1;
                    end
                end

                // RX_RSP: Wait for spi_master_handler to complete Frame 2 response capture
                ST_RX_RSP: begin
                    if (spi_done) begin
                        state <= ST_VERIFY;
                    end
                end

                // VERIFY: Check CRC-3 == 3'b000 AND echoed {ADDR, R/W=1}
                ST_VERIFY: begin
                    if (rx_frame_ok) begin
                        trim_reg   <= rx_data[10:3];
                        trim_valid <= 1'b1;
                        crc_err    <= 1'b0;
                        state      <= ST_DONE;
                    end else if (retry_cnt < MAX_RETRIES) begin
                        retry_cnt <= retry_cnt + 4'd1;
                        state     <= ST_TX_CMD;
                    end else begin
                        trim_valid <= 1'b0;
                        crc_err    <= 1'b1;
                        state      <= ST_ERROR;
                    end
                end

                // DONE / ERROR: Hold latched result until next async reset
                ST_DONE: begin
                end

                ST_ERROR: begin
                end

                default: begin
                    state      <= ST_IDLE;
                    wait_cnt   <= 7'd0;
                    retry_cnt  <= 4'd0;
                    trim_valid <= 1'b0;
                    crc_err    <= 1'b0;
                end
            endcase
        end
    end

endmodule
