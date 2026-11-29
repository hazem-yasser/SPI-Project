// =============================================================================
// Module      : seven_seg_hex
// Description : 7-Segment Decoder for DE10-Standard (Common Anode, Active-Low)
//               Supports 4-bit hex 0..F (i_code[4]=0) plus status characters:
//                 5'h10 : 'd' (Done)
//                 5'h11 : 'r' (Read)
//                 5'h12 : 'W' (Write, rendered as cup/U-shape)
//                 5'h13 : 'E' (Error)
//                 5'h14 : '-' (Dash)
//                 5'h1F : Blank (all segments off)
//               Segment bit order: o_seg[6:0] = {g, f, e, d, c, b, a}
// =============================================================================
`timescale 1ns/1ps

module seven_seg_hex #(
    parameter COMMON_ANODE = 1
) (
    input  wire [4:0] i_code, // 0x00..0x0F: hex 0..F; 0x10..0x1F: special glyphs
    output reg  [6:0] o_seg   // [6:0] = {g, f, e, d, c, b, a}
);

    localparam [4:0] CODE_D     = 5'h10;
    localparam [4:0] CODE_R     = 5'h11;
    localparam [4:0] CODE_W     = 5'h12;
    localparam [4:0] CODE_E     = 5'h13;
    localparam [4:0] CODE_DASH  = 5'h14;
    localparam [4:0] CODE_BLANK = 5'h1F;

    reg [6:0] seg_ah; // Active-high intermediate: {g, f, e, d, c, b, a}

    always @(*) begin
        case (i_code)
            5'h00:     seg_ah = 7'b0111111; // 0
            5'h01:     seg_ah = 7'b0000110; // 1
            5'h02:     seg_ah = 7'b1011011; // 2
            5'h03:     seg_ah = 7'b1001111; // 3
            5'h04:     seg_ah = 7'b1100110; // 4
            5'h05:     seg_ah = 7'b1101101; // 5
            5'h06:     seg_ah = 7'b1111101; // 6
            5'h07:     seg_ah = 7'b0000111; // 7
            5'h08:     seg_ah = 7'b1111111; // 8
            5'h09:     seg_ah = 7'b1101111; // 9
            5'h0A:     seg_ah = 7'b1110111; // A
            5'h0B:     seg_ah = 7'b1111100; // b
            5'h0C:     seg_ah = 7'b0111001; // C
            5'h0D:     seg_ah = 7'b1011110; // d
            5'h0E:     seg_ah = 7'b1111001; // E
            5'h0F:     seg_ah = 7'b1110001; // F
            CODE_D:    seg_ah = 7'b1011110; // d (done)
            CODE_R:    seg_ah = 7'b1010000; // r (read)
            CODE_W:    seg_ah = 7'b0111110; // W (write)
            CODE_E:    seg_ah = 7'b1111001; // E (error)
            CODE_DASH:  seg_ah = 7'b1000000; // - (dash)
            CODE_BLANK: seg_ah = 7'b0000000; // blank
            default:    seg_ah = 7'b0000000; // blank
        endcase

        if (COMMON_ANODE) begin
            o_seg = ~seg_ah;
        end else begin
            o_seg = seg_ah;
        end
    end

endmodule
