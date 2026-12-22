// =============================================================================
// Module      : spi_ip_slave_sclk
// Project     : spi_ip  (generic SPI soft IP)
// Description : Generic SPI slave, SCLK-CLOCKED architecture (the generic form
//               of spi_slave_handler / spi_rom_handler).
//
//   The shift registers are clocked by SCLK itself, so SCLK may be as fast
//   as, or faster than, the user clock. Use it when the user clock is too
//   slow for spi_ip_slave (f_clk < 8 x f_sclk), e.g. a 1 MHz always-on core.
//
//   Two clock domains:
//     S domain : SCLK edges, frame state cleared asynchronously by CS_n high
//     U domain : clk, everything the user sees
//   Crossings:
//     RX : word -> rx_hold (S) + toggle -> sync -> rx_valid/rx_data (U)
//     TX : tx_data (U) is a QUASI-STATIC input read by the S domain at each
//          word start; a toggle -> sync -> tx_load (U) says "taken, you may
//          change tx_data now". See INTEGRATION_GUIDE.md for the timing
//          window; there is no valid/ready on TX because SCLK is not running
//          between frames, so a handshake cannot be made safe there.
//
//   Requirements (U = clk period, S = SCLK period, W = DATA_WIDTH)
//     RX       : W*S  > (SYNC_STAGES + 2) * U
//     TX       : after tx_load, the next tx_data must be in place
//                within (W-1)*S - (SYNC_STAGES + 2)*U  (in-frame)
//     CS_n     : t_CSS, t_CSH >= half an SCLK period (async clear of S regs)
//     SDC      : SCLK must be constrained as a clock (create_clock)
//
// Clocking    : spi_sclk (S) and clk (U); rst_n asynchronous, released
//               synchronously to clk while SCLK is idle.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_ip_slave_sclk #(
    parameter integer DATA_WIDTH  = 8,  // bits per word (>= 2)
    parameter integer CPOL        = 0,  // SPI mode = {CPOL, CPHA}
    parameter integer CPHA        = 0,
    parameter integer LSB_FIRST   = 0,  // 0: MSB first, 1: LSB first
    parameter integer SYNC_STAGES = 2   // U-domain synchronizer depth (>= 2)
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // ---- SPI pins -----------------------------------------------------------
    input  wire                  spi_sclk,
    /* verilator lint_off SYNCASYNCNET */ // async clear and qualifier, intended (see ack_tog)
    input  wire                  spi_cs_n,
    /* verilator lint_on SYNCASYNCNET */
    input  wire                  spi_mosi,
    output wire                  spi_miso,
    output wire                  spi_miso_oe,  // 1 while selected; use for a tri-state pad

    // ---- transmit (quasi-static) -------------------------------------------
    input  wire [DATA_WIDTH-1:0] tx_data,      // word to send next; hold it until tx_load
    output reg                   tx_load,      // pulse: tx_data was taken for a word

    // ---- receive -----------------------------------------------------------
    output reg                   rx_valid,     // 1-cycle pulse per received word
    output reg  [DATA_WIDTH-1:0] rx_data,

    // ---- status ------------------------------------------------------------
    output wire                  cs_active,    // synchronized "selected"
    output reg                   frame_start,  // pulse: CS_n asserted
    output reg                   frame_end     // pulse: CS_n released
);

    // -------------------------------------------------------------------------
    // Elaboration-time parameter checks
    // -------------------------------------------------------------------------
    generate
        if (DATA_WIDTH < 2) begin : g_bad_dw
            spi_ip_slave_sclk__PARAM_ERROR__DATA_WIDTH_must_be_ge_2 u_param_error ();
        end
        if (SYNC_STAGES < 2) begin : g_bad_sync
            spi_ip_slave_sclk__PARAM_ERROR__SYNC_STAGES_must_be_ge_2 u_param_error ();
        end
        if ((CPOL < 0) || (CPOL > 1) || (CPHA < 0) || (CPHA > 1)) begin : g_bad_mode
            spi_ip_slave_sclk__PARAM_ERROR__CPOL_CPHA_must_be_0_or_1 u_param_error ();
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Constants and helpers
    // -------------------------------------------------------------------------
    localparam integer   BCW      = $clog2(DATA_WIDTH);
    /* verilator lint_off WIDTHTRUNC */   // integer -> sized constant, intended
    localparam [BCW-1:0] LAST_BIT = DATA_WIDTH - 1;
    localparam [BCW-1:0] BIT_ONE  = 1;
    /* verilator lint_on WIDTHTRUNC */
    // Sampling edge = posedge of sclk_i. Modes 0/3 sample on rising SCLK,
    // modes 1/2 on falling SCLK (sclk_i is then the inverted pin; synthesis
    // folds the inverter into the flop clock polarity).
    localparam           SMP_INV  = (CPOL != CPHA);

    function [DATA_WIDTH-1:0] bitrev;
        input [DATA_WIDTH-1:0] v;
        integer i;
        begin
            for (i = 0; i < DATA_WIDTH; i = i + 1)
                bitrev[i] = v[DATA_WIDTH-1-i];
        end
    endfunction

    wire                  sclk_i = spi_sclk ^ SMP_INV;
    wire [DATA_WIDTH-1:0] tx_ord = (LSB_FIRST != 0) ? bitrev(tx_data) : tx_data;

    // =========================================================================
    // S domain : receive (sampling edge = posedge sclk_i)
    // =========================================================================
    reg  [DATA_WIDTH-2:0] rx_shift;   // bits received so far (newest in LSB)
    reg  [BCW-1:0]        rx_cnt;
    wire [DATA_WIDTH-1:0] rx_word = {rx_shift, spi_mosi};

    always @(posedge sclk_i or posedge spi_cs_n) begin
        if (spi_cs_n) begin
            rx_shift <= {(DATA_WIDTH-1){1'b0}};
            rx_cnt   <= {BCW{1'b0}};
        end else begin
            rx_shift <= rx_word[DATA_WIDTH-2:0];
            rx_cnt   <= (rx_cnt == LAST_BIT) ? {BCW{1'b0}} : (rx_cnt + 1'b1);
        end
    end

    // Word hand-off registers: NOT cleared by CS_n, the U domain reads them
    // after the frame has ended. rx_cnt is held at 0 while deselected, so
    // SCLK activity for another slave never fires this.
    reg [DATA_WIDTH-1:0] rx_hold;
    reg                  rx_tog;

    always @(posedge sclk_i or negedge rst_n) begin
        if (!rst_n) begin
            rx_hold <= {DATA_WIDTH{1'b0}};
            rx_tog  <= 1'b0;
        end else if (rx_cnt == LAST_BIT) begin
            rx_hold <= rx_word;
            rx_tog  <= ~rx_tog;
        end
    end

    // =========================================================================
    // S domain : transmit (drive edge = negedge sclk_i)
    // =========================================================================
    reg [DATA_WIDTH-1:0] tx_shift;
    reg [BCW-1:0]        tx_idx;
    reg                  ack_tog;    // toggles once per word taken from tx_data
    wire                 tx_take;    // the current drive edge takes tx_data

    generate
        if (CPHA == 0) begin : g_tx_cpha0
            // Bit 0 of a word must be on MISO before the word's first edge, so
            // it is shown straight from tx_data ("preview"); the rest is
            // loaded on the first drive edge, which is also when the word
            // counts as taken. A preview the master never clocks (frame end)
            // is not taken, so tx_data still holds it for the next frame.
            reg pv;

            always @(negedge sclk_i or posedge spi_cs_n) begin
                if (spi_cs_n) begin
                    pv       <= 1'b1;
                    tx_idx   <= {BCW{1'b0}};
                    tx_shift <= {DATA_WIDTH{1'b0}};
                end else if (pv) begin
                    pv       <= 1'b0;
                    tx_shift <= {tx_ord[DATA_WIDTH-2:0], 1'b0};
                    tx_idx   <= BIT_ONE;
                end else if (tx_idx == LAST_BIT) begin
                    pv       <= 1'b1;
                    tx_idx   <= {BCW{1'b0}};
                end else begin
                    tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                    tx_idx   <= tx_idx + 1'b1;
                end
            end

            assign tx_take  = pv;
            assign spi_miso = pv ? tx_ord[DATA_WIDTH-1] : tx_shift[DATA_WIDTH-1];

        end else begin : g_tx_cpha1
            // Each word is loaded on its first leading (drive) edge.
            always @(negedge sclk_i or posedge spi_cs_n) begin
                if (spi_cs_n) begin
                    tx_idx   <= {BCW{1'b0}};
                    tx_shift <= {DATA_WIDTH{1'b0}};
                end else begin
                    if (tx_idx == {BCW{1'b0}})
                        tx_shift <= tx_ord;
                    else
                        tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                    tx_idx <= (tx_idx == LAST_BIT) ? {BCW{1'b0}} : (tx_idx + 1'b1);
                end
            end

            assign tx_take  = (tx_idx == {BCW{1'b0}});
            assign spi_miso = tx_shift[DATA_WIDTH-1];
        end
    endgenerate

    // Not cleared by CS_n (must survive between frames). spi_cs_n is used as a
    // qualifier: it is stable around SCLK edges by the SPI protocol, and it
    // stops SCLK activity for another slave from counting here.
    /* verilator lint_off SYNCASYNCNET */
    always @(negedge sclk_i or negedge rst_n) begin
        if (!rst_n)
            ack_tog <= 1'b0;
        else if (!spi_cs_n && tx_take)
            ack_tog <= ~ack_tog;
    end
    /* verilator lint_on SYNCASYNCNET */

    assign spi_miso_oe = ~spi_cs_n;

    // =========================================================================
    // U domain : synchronizers and user-side outputs
    // =========================================================================
    wire rx_tog_s, ack_tog_s, cs_n_s;

    spi_ip_sync #(
        .WIDTH   (3),
        .STAGES  (SYNC_STAGES),
        .RST_VAL (3'b001)
    ) u_sync (
        .clk   (clk),
        .rst_n (rst_n),
        .d     ({rx_tog,   ack_tog,   spi_cs_n}),
        .q     ({rx_tog_s, ack_tog_s, cs_n_s})
    );

    reg rx_tog_d, ack_tog_d, cs_n_d;

    assign cs_active = ~cs_n_s;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_tog_d    <= 1'b0;
            ack_tog_d   <= 1'b0;
            cs_n_d      <= 1'b1;
            rx_valid    <= 1'b0;
            rx_data     <= {DATA_WIDTH{1'b0}};
            tx_load     <= 1'b0;
            frame_start <= 1'b0;
            frame_end   <= 1'b0;
        end else begin
            rx_tog_d    <= rx_tog_s;
            ack_tog_d   <= ack_tog_s;
            cs_n_d      <= cs_n_s;
            rx_valid    <= rx_tog_s ^ rx_tog_d;
            tx_load     <= ack_tog_s ^ ack_tog_d;
            frame_start <= cs_n_d & ~cs_n_s;
            frame_end   <= ~cs_n_d & cs_n_s;
            // rx_hold has been stable for >= SYNC_STAGES-1 clk periods here
            // (multicycle path, see the SDC notes in the guide).
            if (rx_tog_s ^ rx_tog_d)
                rx_data <= (LSB_FIRST != 0) ? bitrev(rx_hold) : rx_hold;
        end
    end

endmodule

`default_nettype wire
