// =============================================================================
// Module      : spi_gen_slave_core
// Project     : spi_generic
// Description : Slave PROTOCOL layer + 16 x 8 register file. Sits on top of
//               spi_ip_slave (the PHY); runs entirely on the slave clock.
//
//   For every word the PHY receives (rx_valid):
//     * CRC remainder != 0  -> not a command. The NOP word (0xFFFF) is the
//                              expected filler; anything else counts as bad.
//     * read  {A, 1, x, c}  -> answer {A, 1, mem[A], crc}
//     * write {A, 0, D, c}  -> mem[A] <= D, answer {A, 0, D, crc}
//   The answer is queued with valid/ready. The PHY sends it in the NEXT frame
//   the master clocks, so no fixed wait is needed. If the master clocks a
//   frame before an answer is queued, the PHY sends TX_DEFAULT (0xFFFF),
//   whose CRC fails at the master: it can never pass as a stale answer.
//
//   The register file is loaded by reset (0x10 + i, INIT_TRIM at address F)
//   so KEY0 restores the demo values. Fine at 16 x 8; a larger memory would
//   use an initialised RAM block instead.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_gen_slave_core #(
    parameter [7:0]  INIT_TRIM = 8'h23,
    parameter [7:0]  INIT_BASE = 8'h10,     // mem[i] = INIT_BASE + i  (i = 0..14)
    parameter [15:0] NOP_WORD  = 16'hFFFF
) (
    input  wire        clk,
    input  wire        rst_n,

    // ---- from spi_ip_slave -----------------------------------------------------
    input  wire        rx_valid,
    input  wire [15:0] rx_data,
    output wire        tx_valid,
    input  wire        tx_ready,
    output wire [15:0] tx_data,

    // ---- status (1-cycle pulses) ------------------------------------------------
    output reg         cmd_done,   // a command was executed
    output reg         cmd_bad     // a word with a bad CRC that was not the NOP
);

    reg  [7:0]  mem [0:15];
    reg         ans_valid;
    reg  [15:0] ans_data;

    // ---- checks on the received word -------------------------------------------
    wire [2:0] rx_rem;

    crc_parallel #(.DATA_W(16), .CRC_W(3), .POLY(3'b011)) u_crc_chk (
        .data (rx_data),
        .crc  (rx_rem)
    );

    wire       rx_good = (rx_rem == 3'b000);
    wire [3:0] rx_addr = rx_data[15:12];
    wire       rx_rw   = rx_data[11];
    wire [7:0] rx_wd   = rx_data[10:3];

    // ---- answer payload + CRC ---------------------------------------------------
    wire [12:0] ans_pay = {rx_addr, rx_rw, (rx_rw ? mem[rx_addr] : rx_wd)};
    wire [2:0]  ans_crc;

    crc_parallel #(.DATA_W(13), .CRC_W(3), .POLY(3'b011)) u_crc_gen (
        .data (ans_pay),
        .crc  (ans_crc)
    );

    assign tx_valid = ans_valid;
    assign tx_data  = ans_data;

    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 15; i = i + 1)
                mem[i] <= INIT_BASE + i[7:0];
            mem[15]   <= INIT_TRIM;
            ans_valid <= 1'b0;
            ans_data  <= NOP_WORD;
            cmd_done  <= 1'b0;
            cmd_bad   <= 1'b0;
        end else begin
            cmd_done <= 1'b0;
            cmd_bad  <= 1'b0;

            // The PHY took the queued answer.
            if (ans_valid && tx_ready)
                ans_valid <= 1'b0;

            if (rx_valid) begin
                if (rx_good) begin
                    if (!rx_rw)
                        mem[rx_addr] <= rx_wd;
                    ans_data  <= {ans_pay, ans_crc};
                    ans_valid <= 1'b1;   // a newer answer replaces an unsent one
                    cmd_done  <= 1'b1;
                end else if (rx_data != NOP_WORD) begin
                    cmd_bad <= 1'b1;
                end
            end
        end
    end

endmodule

`default_nettype wire
