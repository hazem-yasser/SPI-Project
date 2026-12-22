// =============================================================================
// Module      : spi_gen_master_ctrl
// Project     : spi_generic
// Description : Master PROTOCOL layer. Sits on top of spi_ip_master (the PHY)
//               and knows nothing about SCLK, modes or chip selects.
//
//   Wire format (16-bit word, same as spi_fpga):
//     {ADDR[15:12], RW[11] (1 = read), DATA[10:3], CRC3[2:0]}
//
//   Full duplex, one outstanding command:
//     Frame A : MOSI = command          MISO = whatever the slave had queued
//                                              (the "false frame": not checked)
//     Frame B : MOSI = NOP (0xFFFF)     MISO = the answer to the command
//   There is NO fixed processing wait between A and B. The slave has its
//   answer queued (valid/ready) long before frame B starts; if it ever has
//   not, it sends 0xFFFF, the CRC check fails and we retry.
//
//   Checks on the answer (all three must pass):
//     CRC remainder == 0, {ADDR, RW} echo, and on a write the DATA echo.
//   A failed check retries the whole access, up to MAX_RETRIES times.
//
//   Interfaces
//     cmd_* : valid/ready (AXI-Stream rules). A command is never dropped:
//             it waits in the caller's register until cmd_ready.
//     res_* : one res_valid pulse per command.
//     phy_* : straight to spi_ip_master tx_* / rx_*.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_gen_master_ctrl #(
    parameter integer MAX_RETRIES = 3,          // 0 .. 15
    parameter [15:0]  NOP_WORD    = 16'hFFFF    // its CRC is not 0: never a command
) (
    input  wire        clk,
    input  wire        rst_n,

    // ---- command stream ----------------------------------------------------
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire        cmd_rw,          // 1 = read, 0 = write
    input  wire [3:0]  cmd_addr,
    input  wire [7:0]  cmd_wdata,

    // ---- result --------------------------------------------------------------
    output reg         res_valid,       // 1-cycle pulse
    output reg         res_ok,          // 1 = checked answer, 0 = gave up
    output reg  [7:0]  res_rdata,       // read data (or the echoed write data)
    output reg  [3:0]  res_retries,     // retries used by this command

    // ---- status --------------------------------------------------------------
    output wire        busy,
    output wire        answer_frame,    // 1 while the frame carrying the answer is queued/in flight

    // ---- PHY (spi_ip_master) -------------------------------------------------
    output wire        phy_tx_valid,
    input  wire        phy_tx_ready,
    output wire [15:0] phy_tx_data,
    output wire        phy_tx_last,
    input  wire        phy_rx_valid,
    input  wire [15:0] phy_rx_data
);

    generate
        if ((MAX_RETRIES < 0) || (MAX_RETRIES > 15)) begin : g_bad_retries
            spi_gen_master_ctrl__PARAM_ERROR__MAX_RETRIES_must_be_0_to_15 u_param_error ();
        end
    endgenerate

    /* verilator lint_off WIDTHTRUNC */
    localparam [3:0] RETRY_MAX = MAX_RETRIES;
    /* verilator lint_on WIDTHTRUNC */

    localparam [2:0] S_IDLE   = 3'd0,  // waiting for a command
                     S_CMD    = 3'd1,  // frame A queued at the PHY
                     S_CMD_RX = 3'd2,  // frame A on the wire (its MISO is ignored)
                     S_NOP    = 3'd3,  // frame B queued at the PHY
                     S_RSP    = 3'd4;  // frame B on the wire, answer arriving

    reg  [2:0] state;
    reg        act_rw;
    reg  [3:0] act_addr;
    reg  [7:0] act_wdata;
    reg  [3:0] retries;

    // ---- command frame: payload + CRC ---------------------------------------
    wire [12:0] payload = {act_addr, act_rw, (act_rw ? 8'h00 : act_wdata)};
    wire [2:0]  pay_crc;

    crc_parallel #(.DATA_W(13), .CRC_W(3), .POLY(3'b011)) u_crc_gen (
        .data (payload),
        .crc  (pay_crc)
    );

    // ---- answer checks --------------------------------------------------------
    wire [2:0] rx_rem;

    crc_parallel #(.DATA_W(16), .CRC_W(3), .POLY(3'b011)) u_crc_chk (
        .data (phy_rx_data),
        .crc  (rx_rem)
    );

    wire crc_ok  = (rx_rem == 3'b000);
    wire hdr_ok  = (phy_rx_data[15:11] == {act_addr, act_rw});
    wire data_ok = act_rw | (phy_rx_data[10:3] == act_wdata);
    wire ans_ok  = crc_ok & hdr_ok & data_ok;

    // ---- outputs --------------------------------------------------------------
    assign cmd_ready    = (state == S_IDLE);
    assign busy         = (state != S_IDLE);
    assign answer_frame = (state == S_NOP) || (state == S_RSP);

    assign phy_tx_valid = (state == S_CMD) || (state == S_NOP);
    assign phy_tx_data  = (state == S_CMD) ? {payload, pay_crc} : NOP_WORD;
    assign phy_tx_last  = 1'b1;         // every word is its own CS frame

    wire phy_fire = phy_tx_valid & phy_tx_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            act_rw      <= 1'b1;
            act_addr    <= 4'h0;
            act_wdata   <= 8'h00;
            retries     <= 4'd0;
            res_valid   <= 1'b0;
            res_ok      <= 1'b0;
            res_rdata   <= 8'h00;
            res_retries <= 4'd0;
        end else begin
            res_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (cmd_valid) begin
                        act_rw    <= cmd_rw;
                        act_addr  <= cmd_addr;
                        act_wdata <= cmd_wdata;
                        retries   <= 4'd0;
                        state     <= S_CMD;
                    end
                end

                S_CMD:    if (phy_fire)     state <= S_CMD_RX;

                // The word that comes back with the command is whatever the
                // slave had queued before it saw this command: never checked.
                S_CMD_RX: if (phy_rx_valid) state <= S_NOP;

                S_NOP:    if (phy_fire)     state <= S_RSP;

                S_RSP: begin
                    if (phy_rx_valid) begin
                        if (ans_ok || (retries == RETRY_MAX)) begin
                            res_valid   <= 1'b1;
                            res_ok      <= ans_ok;
                            res_rdata   <= phy_rx_data[10:3];
                            res_retries <= retries;
                            state       <= S_IDLE;
                        end else begin
                            retries <= retries + 4'd1;
                            state   <= S_CMD;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
