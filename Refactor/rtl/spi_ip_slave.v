// =============================================================================
// Module      : spi_ip_slave
// Project     : spi_ip  (generic SPI soft IP)
// Description : Generic SPI slave, OVERSAMPLING architecture.
//
//   SCLK, CS_n and MOSI are synchronized into the user clock (clk) and their
//   edges are detected digitally. Everything, including the user interface,
//   runs on clk: no SCLK clock domain, no SCLK timing constraints, no CDC
//   for the user to think about. This is the default slave to use.
//
//   Requirement : f_clk >= 2 * (SYNC_STAGES + 2) * f_sclk
//                 (8x for SYNC_STAGES = 2). If your clock is slower than that,
//                 use spi_ip_slave_sclk instead.
//
// User interface
//   tx_* : valid/ready, one-word buffer. A word written before a word
//          boundary is sent in that word; if none is waiting, TX_DEFAULT is
//          sent and tx_underrun pulses. A word that was only pre-loaded for a
//          word the master never clocked (frame ended) is NOT lost: it stays
//          buffered for the next word.
//   rx_* : one rx_valid pulse per received word, no back-pressure.
//
// Word boundaries (the moment the next TX word is picked)
//   CPHA = 0 : CS_n falling edge, and the drive edge after each word's last bit
//   CPHA = 1 : the first (leading) SCLK edge of each word
//
// Clocking    : clk; rst_n asynchronous assert, synchronous release.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_ip_slave #(
    parameter integer          DATA_WIDTH  = 8,                    // bits per word (>= 2)
    parameter integer          CPOL        = 0,                    // SPI mode = {CPOL, CPHA}
    parameter integer          CPHA        = 0,
    parameter integer          LSB_FIRST   = 0,                    // 0: MSB first, 1: LSB first
    parameter integer          SYNC_STAGES = 2,                    // input synchronizer depth (>= 2)
    parameter [DATA_WIDTH-1:0] TX_DEFAULT  = {DATA_WIDTH{1'b0}}    // sent on TX underrun
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // ---- SPI pins (asynchronous to clk) -----------------------------------
    input  wire                  spi_sclk,
    input  wire                  spi_cs_n,
    input  wire                  spi_mosi,
    output wire                  spi_miso,
    output wire                  spi_miso_oe,  // 1 while selected; use for a tri-state pad

    // ---- transmit (valid/ready, one-word buffer) ---------------------------
    input  wire                  tx_valid,
    output wire                  tx_ready,
    input  wire [DATA_WIDTH-1:0] tx_data,

    // ---- receive -----------------------------------------------------------
    output reg                   rx_valid,     // 1-cycle pulse per received word
    output reg  [DATA_WIDTH-1:0] rx_data,

    // ---- status ------------------------------------------------------------
    output wire                  cs_active,    // synchronized "selected"
    output reg                   frame_start,  // pulse: CS_n asserted
    output reg                   frame_end,    // pulse: CS_n released
    output reg                   tx_underrun,  // pulse: a word went out as TX_DEFAULT
    output reg                   rx_partial    // pulse: CS_n released in the middle of a word
);

    // -------------------------------------------------------------------------
    // Elaboration-time parameter checks
    // -------------------------------------------------------------------------
    generate
        if (DATA_WIDTH < 2) begin : g_bad_dw
            spi_ip_slave__PARAM_ERROR__DATA_WIDTH_must_be_ge_2 u_param_error ();
        end
        if (SYNC_STAGES < 2) begin : g_bad_sync
            spi_ip_slave__PARAM_ERROR__SYNC_STAGES_must_be_ge_2 u_param_error ();
        end
        if ((CPOL < 0) || (CPOL > 1) || (CPHA < 0) || (CPHA > 1)) begin : g_bad_mode
            spi_ip_slave__PARAM_ERROR__CPOL_CPHA_must_be_0_or_1 u_param_error ();
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Constants and helpers
    // -------------------------------------------------------------------------
    localparam integer   BCW      = $clog2(DATA_WIDTH);
    /* verilator lint_off WIDTHTRUNC */   // integer -> sized constant, intended
    localparam [BCW-1:0] LAST_BIT = DATA_WIDTH - 1;
    /* verilator lint_on WIDTHTRUNC */
    localparam           SCLK_IDL = (CPOL != 0);
    localparam           SMP_RISE = (CPOL == CPHA);          // modes 0 and 3 sample on rising SCLK
    localparam [2:0]     SYNC_RST = {SCLK_IDL, 1'b1, 1'b0};  // {sclk, cs_n, mosi} at reset

    function [DATA_WIDTH-1:0] bitrev;
        input [DATA_WIDTH-1:0] v;
        integer i;
        begin
            for (i = 0; i < DATA_WIDTH; i = i + 1)
                bitrev[i] = v[DATA_WIDTH-1-i];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Input synchronizers and edge detection
    // -------------------------------------------------------------------------
    wire sclk_s, cs_n_s, mosi_s;

    spi_ip_sync #(
        .WIDTH   (3),
        .STAGES  (SYNC_STAGES),
        .RST_VAL (SYNC_RST)
    ) u_sync (
        .clk   (clk),
        .rst_n (rst_n),
        .d     ({spi_sclk, spi_cs_n, spi_mosi}),
        .q     ({sclk_s,   cs_n_s,   mosi_s})
    );

    reg sclk_d;
    reg cs_n_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_d <= SCLK_IDL;
            cs_n_d <= 1'b1;
        end else begin
            sclk_d <= sclk_s;
            cs_n_d <= cs_n_s;
        end
    end

    wire sel       = ~cs_n_s;
    wire sel_q     = ~cs_n_s & ~cs_n_d;   // selected for > 1 cycle
    wire sclk_rise =  sclk_s & ~sclk_d;
    wire sclk_fall = ~sclk_s &  sclk_d;
    // SCLK edges are ignored on the cycle CS_n is seen falling: a master that
    // moves SCLK to its idle level just before asserting CS_n must not be
    // mistaken for a data edge (real edges come >= t_CSS later).
    wire smp_edge  = sel_q & (SMP_RISE ? sclk_rise : sclk_fall);  // capture MOSI
    wire drv_edge  = sel_q & (SMP_RISE ? sclk_fall : sclk_rise);  // update MISO
    wire cs_fall   = sel & cs_n_d;
    wire cs_rise   = cs_n_s & ~cs_n_d;

    assign cs_active   = sel;
    assign spi_miso_oe = ~spi_cs_n;   // direct from the pin: releases the bus at once

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_start <= 1'b0;
            frame_end   <= 1'b0;
        end else begin
            frame_start <= cs_fall;
            frame_end   <= cs_rise;
        end
    end

    // -------------------------------------------------------------------------
    // Receive path
    // -------------------------------------------------------------------------
    reg  [DATA_WIDTH-2:0] rx_shift;   // bits received so far (newest in LSB)
    reg  [BCW-1:0]        rx_cnt;
    wire [DATA_WIDTH-1:0] rx_word = {rx_shift, mosi_s};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_shift   <= {(DATA_WIDTH-1){1'b0}};
            rx_cnt     <= {BCW{1'b0}};
            rx_valid   <= 1'b0;
            rx_data    <= {DATA_WIDTH{1'b0}};
            rx_partial <= 1'b0;
        end else begin
            rx_valid   <= 1'b0;
            rx_partial <= 1'b0;
            if (!sel) begin
                rx_cnt <= {BCW{1'b0}};
                if (cs_rise && (rx_cnt != {BCW{1'b0}}))
                    rx_partial <= 1'b1;
            end else if (smp_edge) begin
                rx_shift <= rx_word[DATA_WIDTH-2:0];
                if (rx_cnt == LAST_BIT) begin
                    rx_cnt   <= {BCW{1'b0}};
                    rx_valid <= 1'b1;
                    rx_data  <= (LSB_FIRST != 0) ? bitrev(rx_word) : rx_word;
                end else begin
                    rx_cnt <= rx_cnt + 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Transmit path
    //   tx_hold/tx_full : one-word user buffer (stored MSB-first on the wire)
    //   tx_shift        : MSB drives MISO
    //   pend (CPHA=0)   : the previewed word came from tx_hold and is consumed
    //                     only once the master clocks its first bit
    // -------------------------------------------------------------------------
    reg  [DATA_WIDTH-1:0] tx_hold;
    reg                   tx_full;
    reg  [DATA_WIDTH-1:0] tx_shift;
    reg  [BCW-1:0]        tx_idx;     // bit of the current word on MISO
    reg                   pend;

    wire [DATA_WIDTH-1:0] tx_def_ord = (LSB_FIRST != 0) ? bitrev(TX_DEFAULT) : TX_DEFAULT;
    wire [DATA_WIDTH-1:0] tx_in_ord  = (LSB_FIRST != 0) ? bitrev(tx_data)    : tx_data;
    wire [DATA_WIDTH-1:0] tx_next    = tx_full ? tx_hold : tx_def_ord;
    wire                  tx_wr      = tx_valid & ~tx_full;

    assign tx_ready = ~tx_full;
    assign spi_miso = tx_shift[DATA_WIDTH-1];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_hold     <= {DATA_WIDTH{1'b0}};
            tx_full     <= 1'b0;
            tx_shift    <= {DATA_WIDTH{1'b0}};
            tx_idx      <= {BCW{1'b0}};
            pend        <= 1'b0;
            tx_underrun <= 1'b0;
        end else begin
            tx_underrun <= 1'b0;

            if (!sel) begin
                tx_idx <= {BCW{1'b0}};
                pend   <= 1'b0;                 // a preview that was never clocked is dropped
            end else if (CPHA == 0) begin
                // Bit 0 must already be on MISO before the word's first edge.
                if (cs_fall || (drv_edge && (tx_idx == LAST_BIT))) begin
                    tx_shift <= tx_next;          // preview the next word
                    pend     <= tx_full;
                    tx_idx   <= {BCW{1'b0}};
                end else if (drv_edge) begin
                    tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                    tx_idx   <= tx_idx + 1'b1;
                    if (tx_idx == {BCW{1'b0}}) begin   // bit 0 was clocked: commit
                        if (pend) tx_full     <= 1'b0;
                        else      tx_underrun <= 1'b1;
                        pend <= 1'b0;
                    end
                end
            end else begin
                // CPHA = 1: each word starts on its first leading edge.
                if (drv_edge) begin
                    if (tx_idx == {BCW{1'b0}}) begin
                        tx_shift <= tx_next;
                        if (tx_full) tx_full     <= 1'b0;
                        else         tx_underrun <= 1'b1;
                    end else begin
                        tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                    end
                    tx_idx <= (tx_idx == LAST_BIT) ? {BCW{1'b0}} : (tx_idx + 1'b1);
                end
            end

            // User write. Never collides with a consume: a consume needs
            // tx_full = 1, a write needs tx_full = 0.
            if (tx_wr) begin
                tx_hold <= tx_in_ord;
                tx_full <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
