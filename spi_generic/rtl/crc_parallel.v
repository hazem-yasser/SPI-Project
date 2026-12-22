// =============================================================================
// Module      : crc_parallel
// Project     : spi_generic
// Description : Combinational (parallel) CRC over a whole word, MSB first.
//
//   One module for BOTH jobs, so the polynomial lives in one place:
//     * Generate : feed the payload (e.g. 13 bits)  -> crc = check bits to append
//     * Check    : feed the full frame {payload, crc} -> crc == 0 means clean
//
//   The loop is the same LFSR step the old design ran once per SCLK edge
//   (crc3_step). Here it is unrolled DATA_W times, so synthesis builds a small
//   XOR tree and the answer is ready in the same clock. That suits this design:
//   the SPI IP hands the protocol layer whole words (rx_valid), so there is no
//   bit stream to run a serial CRC on any more.
//
//   POLY is written without its top bit: x^3 + x + 1 -> 3'b011.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module crc_parallel #(
    parameter integer        DATA_W = 13,      // bits fed in            (>= 1)
    parameter integer        CRC_W  = 3,       // CRC width              (>= 1)
    parameter [CRC_W-1:0]    POLY   = 3'b011,  // x^3 + x + 1
    parameter [CRC_W-1:0]    INIT   = 3'b000   // seed
) (
    input  wire [DATA_W-1:0] data,
    output reg  [CRC_W-1:0]  crc
);

    generate
        if (DATA_W < 1) begin : g_bad_dw
            crc_parallel__PARAM_ERROR__DATA_W_must_be_ge_1 u_param_error ();
        end
        if (CRC_W < 1) begin : g_bad_cw
            crc_parallel__PARAM_ERROR__CRC_W_must_be_ge_1 u_param_error ();
        end
    endgenerate

    integer   i;
    reg       fb;

    always @(*) begin
        crc = INIT;
        for (i = DATA_W - 1; i >= 0; i = i - 1) begin
            fb  = crc[CRC_W-1] ^ data[i];
            crc = (crc << 1) ^ (fb ? POLY : {CRC_W{1'b0}});
        end
    end

endmodule

`default_nettype wire
