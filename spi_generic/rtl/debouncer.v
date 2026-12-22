// =============================================================================
// Module      : debouncer
// Description : Active-Low Pushbutton Debouncer for DE10-Standard KEY Inputs
//               2-FF metastability synchronizer + stability counter.
//               Resets cleanly to unpressed IDLE_STATE (default 1'b1) and emits
//               both debounced level (o_btn) and a 1-clock active-low press
//               pulse (o_press_pulse on 1 -> 0 transition).
// =============================================================================
`timescale 1ns/1ps

module debouncer #(
    parameter integer DEBOUNCE_CYCLES = 500_000, // 10 ms @ 50 MHz; override in TB
    parameter [0:0]   IDLE_STATE      = 1'b1     // Unpressed level (1'b1 for active-low KEY)
) (
    input  wire clk,           // System clock (e.g. 50 MHz)
    input  wire rst_n,         // Active-low asynchronous reset
    input  wire i_btn,         // Raw asynchronous pushbutton input
    output reg  o_btn,         // Debounced pushbutton state
    output reg  o_press_pulse  // 1-cycle strobe when o_btn transitions 1 -> 0
);

    localparam integer EFF_CYCLES = (DEBOUNCE_CYCLES < 1) ? 1 : DEBOUNCE_CYCLES;
    localparam integer CNT_WIDTH  = (EFF_CYCLES <= 2) ? 1 : $clog2(EFF_CYCLES);
    localparam integer CNT_MAX_I  = EFF_CYCLES - 1;
    localparam [CNT_WIDTH-1:0] CNT_MAX = CNT_MAX_I[CNT_WIDTH-1:0];

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg btn_sync1_r;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg btn_sync2_r;
    reg                 btn_state_r;
    reg [CNT_WIDTH-1:0] counter_r;

    // -------------------------------------------------------------------------
    // 2-FF Input Synchronizer
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn_sync1_r <= IDLE_STATE;
            btn_sync2_r <= IDLE_STATE;
        end else begin
            btn_sync1_r <= i_btn;
            btn_sync2_r <= btn_sync1_r;
        end
    end

    // -------------------------------------------------------------------------
    // Stability Counter & Debounced Output / Press Pulse Generator
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn_state_r   <= IDLE_STATE;
            o_btn         <= IDLE_STATE;
            o_press_pulse <= 1'b0;
            counter_r     <= {CNT_WIDTH{1'b0}};
        end else begin
            o_press_pulse <= 1'b0;
            if (btn_sync2_r != btn_state_r) begin
                if (counter_r == CNT_MAX) begin
                    btn_state_r   <= btn_sync2_r;
                    o_btn         <= btn_sync2_r;
                    o_press_pulse <= (btn_state_r == 1'b1) && (btn_sync2_r == 1'b0);
                    counter_r     <= {CNT_WIDTH{1'b0}};
                end else begin
                    counter_r <= counter_r + {{(CNT_WIDTH-1){1'b0}}, 1'b1};
                end
            end else begin
                counter_r <= {CNT_WIDTH{1'b0}};
            end
        end
    end

endmodule
