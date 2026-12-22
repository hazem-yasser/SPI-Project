// =============================================================================
// Module      : spi_rom_handler
// Description : SPI Mode 0 Slave Physical Handler & CDC Endpoint (sclk domain)
//               1. Captures MOSI directly on posedge sclk (async reset on cs_n)
//                  with saturating bit counter and running CRC-3 checker.
//               2. On the 16th posedge sclk, if CRC-3 == 3'b000, latches static
//                  latched_cmd[15:0] (cmd_frame) and toggles 1-bit cmd_tog
//                  (async reset ONLY on rst_n so data persists during WAIT_PROC).
//               3. Glitch-free MISO preload & TX shift on negedge sclk: muxes
//                  rsp_frame[15] onto MISO until 1st negedge sclk (zero $aldff).
// =============================================================================
`timescale 1ns/1ps

module spi_rom_handler (
    input  wire        rst_n,     // Active-low asynchronous reset
    input  wire        sclk,      // SPI Clock from master (Mode 0: CPOL=0, CPHA=0)
    input  wire        cs_n,      // Active-low SPI Chip Select
    input  wire        mosi,      // SPI Master-Out Slave-In
    output wire        miso,      // SPI Master-In Slave-Out
    input  wire [15:0] rsp_frame, // Static response frame from 1 MHz ROM core
    output wire [15:0] cmd_frame, // Static latched command frame to ROM core
    output reg         cmd_tog    // 1-bit toggle CDC strobe to ROM core
);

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
    // Domain 1: SPI SCLK Receive Shift Register & Running CRC-3 (posedge sclk)
    //   Asynchronously reset whenever cs_n == 1 (between SPI frames).
    // -------------------------------------------------------------------------
    reg [14:0] spi_rx_shift; // Holds bits [15:1]; bit 0 arrives directly on mosi
    reg [2:0]  spi_rx_crc;
    reg [4:0]  spi_bit_cnt;  // Counts 0..16 (saturates at 16 to avoid wrap)

    wire [15:0] next_rx_shift = {spi_rx_shift, mosi};
    wire [2:0]  next_rx_crc   = crc3_step(spi_rx_crc, mosi);

    always @(posedge sclk or posedge cs_n) begin
        if (cs_n) begin
            spi_rx_shift <= 15'd0;
            spi_rx_crc   <= 3'b000;
            spi_bit_cnt  <= 5'd0;
        end else begin
            spi_rx_shift <= next_rx_shift[14:0];
            spi_rx_crc   <= next_rx_crc;
            if (spi_bit_cnt < 5'd16) begin
                spi_bit_cnt <= spi_bit_cnt + 5'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // CDC Launch Registers (posedge sclk, async reset ONLY on rst_n)
    //   Must NOT reset on cs_n==1 because rom_clk samples these while cs_n==1!
    //   Note: spi_bit_cnt==15 is reachable only when cs_n==0 (cs_n==1 forces 0).
    // -------------------------------------------------------------------------
    reg [15:0] latched_cmd;

    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            latched_cmd <= 16'h0000;
            cmd_tog     <= 1'b0;
        end else if ((spi_bit_cnt == 5'd15) && (next_rx_crc == 3'b000)) begin
            latched_cmd <= next_rx_shift;
            cmd_tog     <= ~cmd_tog;
        end
    end

    assign cmd_frame = latched_cmd;

    // -------------------------------------------------------------------------
    // Domain 3: SPI SCLK Transmit Shift Register (negedge sclk, async reset cs_n)
    //   Glitch-free MISO preload:
    //   - Before the 1st negedge sclk (spi_tx_started == 0, covering both
    //     spi_bit_cnt == 0 before 1st posedge sclk AND the entire 1st sclk==1
    //     high half-cycle), mux rsp_frame[15] directly onto MISO (zero
    //     async-load flip-flops and full half-period hold after 1st posedge).
    //   - On 1st negedge sclk (!spi_tx_started), load {rsp_frame[14:0], 1'b0}
    //     into rsp_shift and assert spi_tx_started <= 1'b1 so rsp_shift[15]
    //     immediately presents bit 14.
    //   - On subsequent negedge sclk edges, shift left by 1 bit.
    // -------------------------------------------------------------------------
    reg [15:0] rsp_shift;
    reg        spi_tx_started;

    always @(negedge sclk or posedge cs_n) begin
        if (cs_n) begin
            rsp_shift      <= 16'h0000;
            spi_tx_started <= 1'b0;
        end else if (!spi_tx_started) begin
            rsp_shift      <= {rsp_frame[14:0], 1'b0};
            spi_tx_started <= 1'b1;
        end else begin
            rsp_shift      <= {rsp_shift[14:0], 1'b0};
        end
    end

    assign miso = cs_n ? 1'b0 : (spi_tx_started ? rsp_shift[15] : rsp_frame[15]);

endmodule
