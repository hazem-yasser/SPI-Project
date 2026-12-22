// =============================================================================
// Module      : spi_ip_sync
// Project     : spi_ip  (generic SPI soft IP)
// Description : Multi-stage flip-flop synchronizer for single-bit, independent
//               asynchronous signals. Every bit is synchronized on its own:
//               DO NOT use it to transfer a multi-bit bus (use a toggle /
//               handshake for that, as spi_ip_slave_sclk does).
//
//               All CDC flops of the IP live in this one module so a single
//               set of vendor attributes / SDC rules covers them:
//                 * Xilinx : ASYNC_REG
//                 * Intel  : SYNCHRONIZER_IDENTIFICATION
//
// Clocking    : clk. Reset is asynchronous, active low.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_ip_sync #(
    parameter integer          WIDTH   = 1,               // number of independent bits
    parameter integer          STAGES  = 2,               // flops per bit (>= 2)
    parameter [WIDTH-1:0]      RST_VAL = {WIDTH{1'b0}}    // value while in reset
) (
    input  wire                clk,
    input  wire                rst_n,
    input  wire [WIDTH-1:0]    d,     // asynchronous inputs
    output wire [WIDTH-1:0]    q      // synchronized outputs
);

    // -------------------------------------------------------------------------
    // Elaboration-time parameter check (an unknown module name stops every tool)
    // -------------------------------------------------------------------------
    generate
        if (STAGES < 2) begin : g_bad_stages
            spi_ip_sync__PARAM_ERROR__STAGES_must_be_ge_2 u_param_error ();
        end
    endgenerate

    // Stage k occupies bits [k*WIDTH +: WIDTH]; stage 0 is the first flop.
    (* ASYNC_REG = "TRUE", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [WIDTH*STAGES-1:0] sync_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_r <= {STAGES{RST_VAL}};
        end else begin
            sync_r <= {sync_r[WIDTH*(STAGES-1)-1:0], d};
        end
    end

    assign q = sync_r[WIDTH*STAGES-1 -: WIDTH];

endmodule

`default_nettype wire
