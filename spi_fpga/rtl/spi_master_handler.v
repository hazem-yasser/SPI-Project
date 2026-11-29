// =============================================================================
// Module      : spi_master_handler
// Description : Single-Clock-Domain SPI Mode 0 (CPOL=0, CPHA=0) 16-bit Engine
//               Executes one complete SPI frame per start pulse (12 MHz clk):
//                 SPI_CSS   : Assert cs_n=0 for CSS_CYCLES (t_CSS setup wait)
//                 SPI_SHIFT : Shift 16 bits MSB-first at sclk = clk / 24 (500 kHz)
//                             using DIV_HALF (div==11) & DIV_FULL (div==23)
//                 SPI_CSH   : Hold cs_n=0 after last sclk fall for CSH_CYCLES
//               In rx_mode=1, drives MOSI=1 (dummy 16'hFFFF, CRC!=0) and captures
//               MISO into rx_shift[15:0] alongside running CRC-3 checker rx_crc.
//
// Clocking    : Strictly single clock domain (posedge clk). sclk, cs_n, and mosi
//               are registered direct FF outputs (zero combinational glitches).
// =============================================================================
`timescale 1ns/1ps

module spi_master_handler #(
    parameter [6:0] CSS_CYCLES = 7'd12, // t_CSS setup duration (clk cycles)
    parameter [6:0] CSH_CYCLES = 7'd12  // t_CSH hold duration (clk cycles)
) (
    input  wire        clk,     // 12 MHz master clock
    input  wire        rst_n,   // Active-low asynchronous reset

    input  wire        start,   // Start 16-bit SPI transaction (sampled in SPI_IDLE)
    input  wire        rx_mode, // 0: TX tx_data; 1: RX miso while driving MOSI=1

    input  wire [15:0] tx_data, // 16-bit outgoing frame when rx_mode == 0
    output wire        done,    // Asserted on final cycle of SPI_CSH (1-clk pulse)

    output wire [15:0] rx_data, // Captured 16-bit incoming frame
    output reg  [2:0]  rx_crc,  // Running CRC-3 syndrome over captured frame

    input  wire        miso,    // SPI Master-In Slave-Out
    output reg         sclk,    // SPI Clock = clk / 24 (500 kHz @ 12 MHz, 50% duty)
    output reg         cs_n,    // Active-low SPI Chip Select
    output reg         mosi     // SPI Master-Out Slave-In (MSB-first)
);

    // -------------------------------------------------------------------------
    // SPI Handler Sub-States & Timing Constants (12 MHz -> 500 kHz SCLK)
    // -------------------------------------------------------------------------
    localparam [1:0] SPI_IDLE  = 2'd0;
    localparam [1:0] SPI_CSS   = 2'd1;
    localparam [1:0] SPI_SHIFT = 2'd2;
    localparam [1:0] SPI_CSH   = 2'd3;

    localparam [4:0] DIV_HALF  = 5'd11; // Half-period count (12 clk cycles low)
    localparam [4:0] DIV_FULL  = 5'd23; // Full-period count (24 clk cycles total)

    // -------------------------------------------------------------------------
    // CRC-3 Step Function: G(x) = x^3 + x + 1 (4'b1011)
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

    // -------------------------------------------------------------------------
    // Safe Cycle Terminal Counts (guards against 0 - 1 = 127 unsigned wrap)
    // -------------------------------------------------------------------------
    localparam [6:0] CSS_LAST = (CSS_CYCLES != 7'd0) ? (CSS_CYCLES - 7'd1) : 7'd0;
    localparam [6:0] CSH_LAST = (CSH_CYCLES != 7'd0) ? (CSH_CYCLES - 7'd1) : 7'd0;

    // -------------------------------------------------------------------------
    // Internal Registers (All clocked strictly by posedge clk)
    // -------------------------------------------------------------------------
    reg [1:0]  spi_state;
    reg        rx_mode_reg;
    reg [4:0]  div_cnt;   // Modulo-24 clock divider counter (0..23)
    reg [6:0]  cs_cnt;    // Cycle counter for CSS_CYCLES and CSH_CYCLES
    reg [3:0]  bit_cnt;   // Bit index (0..15) within 16-bit frame
    reg [15:0] tx_shift;  // Outgoing TX shift register
    reg [15:0] rx_shift;  // Incoming RX shift register

    // -------------------------------------------------------------------------
    // Single-Cycle Clock-Enable Strobes from Modulo-24 Counter
    // -------------------------------------------------------------------------
    wire       shift_active = (spi_state == SPI_SHIFT);
    wire       half_tick    = shift_active && (div_cnt == DIV_HALF); // Rising SCLK + MISO sample
    wire       full_tick    = shift_active && (div_cnt == DIV_FULL); // Falling SCLK + MOSI launch
    wire [2:0] rx_crc_next  = crc3_step(rx_crc, miso);

    assign rx_data = rx_shift;
    assign done    = (spi_state == SPI_CSH) && (cs_cnt == CSH_LAST);

    // -------------------------------------------------------------------------
    // Sequential SPI Mode 0 Engine
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_state   <= SPI_IDLE;
            rx_mode_reg <= 1'b0;

            div_cnt     <= 5'd0;
            cs_cnt      <= 7'd0;
            bit_cnt     <= 4'd0;

            tx_shift    <= 16'h0000;
            rx_shift    <= 16'h0000;
            rx_crc      <= 3'b000;

            sclk        <= 1'b0;
            cs_n        <= 1'b1;
            mosi        <= 1'b0;
        end else begin
            // Modulo-24 divider runs strictly during active 16-bit shift phase
            if (shift_active) begin
                div_cnt <= full_tick ? 5'd0 : (div_cnt + 5'd1);
            end else begin
                div_cnt <= 5'd0;
            end

            case (spi_state)
                // IDLE: Bus parked (cs_n=1, sclk=0, mosi=0); start latches mode & MSB
                SPI_IDLE: begin
                    sclk <= 1'b0;
                    cs_n <= 1'b1;
                    mosi <= 1'b0;
                    if (start) begin
                        spi_state   <= SPI_CSS;
                        rx_mode_reg <= rx_mode;
                        cs_n        <= 1'b0;
                        cs_cnt      <= 7'd0;
                        if (rx_mode) begin
                            // Drive MOSI=1 (dummy 16'hFFFF, CRC!=0) during RX so slave
                            // never sees 16'h0000 (whose CRC-3 == 0) as a false command.
                            mosi <= 1'b1;
                        end else begin
                            tx_shift <= tx_data;
                            mosi     <= tx_data[15];
                        end
                    end
                end

                // CSS: Hold cs_n=0, sclk=0 for CSS_CYCLES (cs_cnt counts 0..CSS_LAST)
                SPI_CSS: begin
                    sclk <= 1'b0;
                    cs_n <= 1'b0;
                    mosi <= rx_mode_reg ? 1'b1 : tx_shift[15];
                    if (cs_cnt == CSS_LAST) begin
                        spi_state <= SPI_SHIFT;
                        bit_cnt   <= 4'd0;
                        cs_cnt    <= 7'd0;
                        if (rx_mode_reg) begin
                            rx_shift <= 16'h0000;
                            rx_crc   <= 3'b000;
                        end
                    end else begin
                        cs_cnt <= cs_cnt + 7'd1;
                    end
                end

                // SHIFT: 16 bits x 24 clks = 384 clks in SPI Mode 0
                //   half_tick (div==11): sclk rises -> slave samples MOSI / master samples MISO
                //   full_tick (div==23): sclk falls -> master shifts out next MOSI bit
                SPI_SHIFT: begin
                    cs_n <= 1'b0;
                    if (half_tick) begin
                        sclk <= 1'b1;
                        if (rx_mode_reg) begin
                            rx_shift <= {rx_shift[14:0], miso};
                            rx_crc   <= rx_crc_next;
                        end
                    end else if (full_tick) begin
                        sclk <= 1'b0;
                        if (bit_cnt == 4'd15) begin
                            mosi      <= 1'b0;
                            spi_state <= SPI_CSH;
                            cs_cnt    <= 7'd0;
                        end else begin
                            bit_cnt <= bit_cnt + 4'd1;
                            if (rx_mode_reg) begin
                                mosi <= 1'b1;
                            end else begin
                                tx_shift <= {tx_shift[14:0], 1'b0};
                                mosi     <= tx_shift[14];
                            end
                        end
                    end else if (rx_mode_reg) begin
                        mosi <= 1'b1;
                    end
                end

                // CSH: Hold cs_n=0, sclk=0, mosi=0 for CSH_CYCLES after last fall
                SPI_CSH: begin
                    sclk <= 1'b0;
                    cs_n <= 1'b0;
                    mosi <= 1'b0;
                    if (cs_cnt == CSH_LAST) begin
                        cs_n      <= 1'b1;
                        spi_state <= SPI_IDLE;
                        cs_cnt    <= 7'd0;
                    end else begin
                        cs_cnt <= cs_cnt + 7'd1;
                    end
                end

                default: begin
                    spi_state <= SPI_IDLE;
                    sclk      <= 1'b0;
                    cs_n      <= 1'b1;
                    mosi      <= 1'b0;
                    cs_cnt    <= 7'd0;
                end
            endcase
        end
    end

endmodule
