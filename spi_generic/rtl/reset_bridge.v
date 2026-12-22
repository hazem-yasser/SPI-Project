// =============================================================================
// Module      : reset_bridge
// Project     : spi_generic
// Description : Reset synchronizer, one per clock domain.
//               Asserts asynchronously (the domain resets even with no clock),
//               releases synchronously (every flop in the domain leaves reset
//               on the same clock edge, so recovery/removal can be timed).
//
//   Every flop of the domain must use rst_n_out, never the raw input. That is
//   the fix for the spi_trim_loader finding, where flops still used raw rst_n.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module reset_bridge #(
    parameter integer STAGES = 2   // >= 2
) (
    input  wire clk,
    input  wire arst_n,     // asynchronous, active low (button & PLL lock)
    output wire rst_n_out   // async assert, sync release
);

    generate
        if (STAGES < 2) begin : g_bad_stages
            reset_bridge__PARAM_ERROR__STAGES_must_be_ge_2 u_param_error ();
        end
    endgenerate

    (* ASYNC_REG = "TRUE", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [STAGES-1:0] sync_r;

    always @(posedge clk or negedge arst_n) begin
        if (!arst_n) sync_r <= {STAGES{1'b0}};
        else         sync_r <= {sync_r[STAGES-2:0], 1'b1};
    end

    assign rst_n_out = sync_r[STAGES-1];

endmodule

`default_nettype wire
