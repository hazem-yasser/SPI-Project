// =============================================================================
// Module      : spi_master_fsm
// Description : Runtime Read/Write + Autonomous Boot Control FSM for spi_master
//               1. On reset release, automatically runs a Read transaction from
//                  BOOT_ADDR (default 4'hF).
//               2. In ST_IDLE, accepts runtime i_start rising edge with:
//                    i_rw    : 1 = Read, 0 = Write
//                    i_addr  : 4-bit target RAM slot (0..15)
//                    i_wdata : 8-bit write data (forced to 8'h00 on Read)
//               3. Sequences Frame 1 ({addr, rw, wdata_or_0, crc3}), waits
//                  WAIT_PROC_CYCLES (72 clks = 6 us @ 12 MHz), sends Frame 2
//                  dummy 16'hFFFF to capture slave response, verifies CRC-3 == 0
//                  and {addr, rw} echo (plus wdata echo when rw==0), and retries
//                  up to MAX_RETRIES times before asserting o_valid or o_crc_err.
//
// Clocking    : Single clock domain (posedge clk, 12 MHz), async active-low rst_n.
// =============================================================================
`timescale 1ns/1ps

module spi_master_fsm #(
    parameter [3:0] BOOT_ADDR        = 4'hF,  // Auto-boot target address on reset
    parameter [3:0] MAX_RETRIES      = 4'd3,  // Retries after initial fail
    parameter [6:0] WAIT_PROC_CYCLES = 7'd72  // Stopped-SCLK slave proc wait
) (
    input  wire        clk,         // 12 MHz master clock
    input  wire        rst_n,       // Active-low asynchronous reset

    // Runtime command interface
    input  wire        i_start,     // Rising-edge triggered transaction start
    input  wire        i_rw,        // 1 = Read, 0 = Write
    input  wire [3:0]  i_addr,      // 4-bit target slave address
    input  wire [7:0]  i_wdata,     // 8-bit write data (ignored on Read)

    // Status & data outputs
    output wire        o_busy,      // High while boot or runtime transaction active
    output reg         o_done,      // 1-cycle completion strobe (success or fail)
    output reg  [7:0]  o_rdata,     // Latched 8-bit read data (updated on valid Read)
    output reg         o_valid,     // High when last completed transaction passed
    output reg         o_crc_err,   // High when last transaction failed > MAX_RETRIES
    output reg  [3:0]  o_retry_cnt, // Retry count for current/last transaction
    output wire [2:0]  o_fsm_state, // Current FSM state for diagnostics/probing

    // Handler interface
    input  wire        spi_done,    // 1-cycle done strobe from spi_master_handler
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] rx_data,     // Captured 16-bit response frame ([2:0] checked via rx_crc)
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [2:0]  rx_crc,      // Running CRC-3 syndrome of captured frame
    output reg         spi_start,   // Combinational start strobe to spi_master_handler
    output reg         spi_rx_mode, // 0: TX spi_tx_data, 1: RX with dummy MOSI=1
    output wire [15:0] spi_tx_data  // Dynamic 16-bit command frame
);

    // -------------------------------------------------------------------------
    // FSM State Encoding
    // -------------------------------------------------------------------------
    localparam [2:0] ST_BOOT_WAIT = 3'd0;
    localparam [2:0] ST_IDLE      = 3'd1;
    localparam [2:0] ST_LAUNCH    = 3'd2;
    localparam [2:0] ST_TX_CMD    = 3'd3;
    localparam [2:0] ST_WAIT_PROC = 3'd4;
    localparam [2:0] ST_RX_RSP    = 3'd5;
    localparam [2:0] ST_VERIFY    = 3'd6;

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
    // Safe Cycle Terminal Count (guards against 0 - 1 = 127 unsigned wrap)
    // -------------------------------------------------------------------------
    localparam [6:0] WAIT_PROC_LAST = (WAIT_PROC_CYCLES != 7'd0) ? (WAIT_PROC_CYCLES - 7'd1) : 7'd0;

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [1:0] rst_sync;   // 2-FF reset release synchronizer
    reg [2:0] state;      // Current FSM state
    reg [6:0] wait_cnt;   // Cycle counter for WAIT_PROC
    reg [3:0] retry_cnt;  // Retry attempt counter (0..MAX_RETRIES)
    reg       start_prev; // Rising-edge detector for i_start

    // Active latched transaction parameters
    reg [3:0] act_addr;
    reg       act_rw;
    reg [7:0] act_wdata;

    // Dynamic 16-bit Command Frame: {ADDR[15:12], R/W[11], WDATA_OR_0[10:3], CRC3[2:0]}
    wire [7:0]  tx_wdata_eff   = act_rw ? 8'h00 : act_wdata;
    wire [12:0] tx_cmd_payload = {act_addr, act_rw, tx_wdata_eff};
    wire [2:0]  tx_cmd_crc     = calc_crc3_13(tx_cmd_payload);
    assign      spi_tx_data    = {tx_cmd_payload, tx_cmd_crc};

    // Response Verification: CRC == 0, {addr, rw} echo, and wdata echo on Write
    wire rx_crc_ok   = (rx_crc == 3'b000);
    wire rx_hdr_ok   = (rx_data[15:11] == {act_addr, act_rw});
    wire rx_data_ok  = act_rw ? 1'b1 : (rx_data[10:3] == act_wdata);
    wire rx_frame_ok = rx_crc_ok && rx_hdr_ok && rx_data_ok;

    wire start_rise  = i_start && !start_prev;

    assign o_busy      = (state != ST_IDLE);
    assign o_fsm_state = state;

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
    //   with spi_done).
    // -------------------------------------------------------------------------
    always @(*) begin
        spi_start   = 1'b0;
        spi_rx_mode = 1'b0;

        case (state)
            ST_BOOT_WAIT: begin
                if (rst_sync[1]) begin
                    spi_start   = 1'b1;
                    spi_rx_mode = 1'b0;
                end
            end

            ST_LAUNCH: begin
                spi_start   = 1'b1;
                spi_rx_mode = 1'b0;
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
    // Sequential Protocol FSM & Output Latch
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_BOOT_WAIT;
            wait_cnt    <= 7'd0;
            retry_cnt   <= 4'd0;
            start_prev  <= 1'b0;

            act_addr    <= BOOT_ADDR;
            act_rw      <= 1'b1;
            act_wdata   <= 8'h00;

            o_done      <= 1'b0;
            o_rdata     <= 8'h00;
            o_valid     <= 1'b0;
            o_crc_err   <= 1'b0;
            o_retry_cnt <= 4'd0;
        end else begin
            start_prev <= i_start;
            o_done     <= 1'b0;

            case (state)
                // BOOT_WAIT: Wait for synchronized reset release, then launch boot Read
                ST_BOOT_WAIT: begin
                    if (rst_sync[1]) begin
                        act_addr    <= BOOT_ADDR;
                        act_rw      <= 1'b1;
                        act_wdata   <= 8'h00;
                        wait_cnt    <= 7'd0;
                        retry_cnt   <= 4'd0;
                        o_retry_cnt <= 4'd0;
                        state       <= ST_TX_CMD;
                    end
                end

                // IDLE: Ready for runtime Read/Write commands
                ST_IDLE: begin
                    if (start_rise) begin
                        act_addr    <= i_addr;
                        act_rw      <= i_rw;
                        act_wdata   <= i_rw ? 8'h00 : i_wdata;
                        wait_cnt    <= 7'd0;
                        retry_cnt   <= 4'd0;
                        o_retry_cnt <= 4'd0;
                        o_valid     <= 1'b0;
                        o_crc_err   <= 1'b0;
                        state       <= ST_LAUNCH;
                    end
                end

                // LAUNCH: Frame 1 TX data stably registered; assert spi_start to handler
                ST_LAUNCH: begin
                    state <= ST_TX_CMD;
                end

                // TX_CMD: Wait for spi_master_handler to complete Frame 1 (CSS + 16b + CSH)
                ST_TX_CMD: begin
                    if (spi_done) begin
                        state    <= ST_WAIT_PROC;
                        wait_cnt <= 7'd0;
                    end
                end

                // WAIT_PROC: Hold SPI bus idle (cs_n=1, sclk=0) for WAIT_PROC_CYCLES (72 clks)
                // so 1 MHz slave safely completes 2-FF cmd_tog CDC and RAM operation.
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

                // VERIFY: Check CRC-3 == 3'b000, echoed {ADDR, R/W}, and WDATA on Write
                ST_VERIFY: begin
                    if (rx_frame_ok) begin
                        if (act_rw) begin
                            o_rdata <= rx_data[10:3];
                        end
                        o_valid   <= 1'b1;
                        o_crc_err <= 1'b0;
                        o_done    <= 1'b1;
                        state     <= ST_IDLE;
                    end else if (retry_cnt < MAX_RETRIES) begin
                        retry_cnt   <= retry_cnt + 4'd1;
                        o_retry_cnt <= retry_cnt + 4'd1;
                        state       <= ST_TX_CMD;
                    end else begin
                        o_valid   <= 1'b0;
                        o_crc_err <= 1'b1;
                        o_done    <= 1'b1;
                        state     <= ST_IDLE;
                    end
                end

                default: begin
                    state     <= ST_IDLE;
                    wait_cnt  <= 7'd0;
                    retry_cnt <= 4'd0;
                    o_done    <= 1'b0;
                end
            endcase
        end
    end

endmodule
