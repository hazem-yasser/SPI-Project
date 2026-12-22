// =============================================================================
// Module      : spi_ip_master
// Project     : spi_ip  (generic SPI soft IP)
// Description : Generic, full-duplex SPI master.
//
//   * One clock domain (clk). SCLK, MOSI and CS_n are driven straight from
//     flip-flops (no glitches, clean output timing).
//   * Full duplex: every word shifted out returns one word on rx_*.
//   * Chosen at run time, per burst: SPI mode (CPOL/CPHA), bit order, SCLK
//     divider and target chip select. Tie the cfg_* ports to constants for a
//     fixed set-up; synthesis then removes the unused logic.
//   * Bursts: any number of words under one CS assertion. tx_last = 1 on a
//     word releases CS after that word. If the next word of a burst is late,
//     SCLK pauses at its idle level with CS still asserted.
//   * Programmable CS set-up / hold / idle times and MISO sample delay.
//
// User interface
//   tx_* : valid/ready stream (AXI-Stream rules: a word moves on a clock edge
//          where tx_valid && tx_ready; tx_valid must not wait for tx_ready).
//   rx_* : one rx_valid pulse per word, no back-pressure.
//   cfg_*: sampled together with the FIRST word of every burst.
//
// Timing (all in clk cycles, D = max(cfg_sclk_div, 1))
//   SCLK half period         : D            -> f_sclk = f_clk / (2*D)
//   CS_n low -> first edge   : CS_SETUP + D
//   last edge -> CS_n high   : CS_HOLD
//   CS_n high between bursts : >= CS_IDLE + 1  (also after an SCLK polarity
//                              change, so SCLK settles before CS_n falls)
//   MISO sampled             : MISO_DLY cycles after the sampling edge leaves
//                              the master (raise it when the board round trip
//                              eats the half period)
//
// Clocking    : clk; rst_n asynchronous assert, must be released synchronously
//               to clk (see INTEGRATION_GUIDE.md).
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_ip_master #(
    parameter integer DATA_WIDTH = 8,  // bits per word                (>= 2)
    parameter integer NUM_CS     = 1,  // chip-select outputs          (>= 1)
    parameter integer DIV_W      = 8,  // width of cfg_sclk_div        (>= 1)
    parameter integer CS_SETUP   = 1,  // CS low before SCLK phase     (>= 0)
    parameter integer CS_HOLD    = 1,  // last edge to CS high         (>= 1)
    parameter integer CS_IDLE    = 2,  // min CS high between bursts   (>= 1)
    parameter integer MISO_DLY   = 0   // MISO sample delay  (0 .. CS_HOLD)
) (
    input  wire                                     clk,
    input  wire                                     rst_n,

    // ---- configuration: sampled with the first word of each burst ---------
    input  wire                                     cfg_cpol,      // SCLK idle level
    input  wire                                     cfg_cpha,      // 0: sample on leading edge, 1: on trailing edge
    input  wire                                     cfg_lsb_first, // 0: MSB first, 1: LSB first
    input  wire [DIV_W-1:0]                         cfg_sclk_div,  // SCLK half period in clk cycles (0 acts as 1)
    input  wire [((NUM_CS > 1) ? $clog2(NUM_CS) : 1)-1:0] cfg_cs_sel, // which spi_cs_n bit to assert

    // ---- transmit stream ---------------------------------------------------
    input  wire                                     tx_valid,
    output wire                                     tx_ready,
    input  wire [DATA_WIDTH-1:0]                    tx_data,
    input  wire                                     tx_last,       // 1: release CS after this word

    // ---- receive stream ----------------------------------------------------
    output reg                                      rx_valid,      // 1-cycle pulse per received word
    output reg  [DATA_WIDTH-1:0]                    rx_data,

    // ---- status ------------------------------------------------------------
    output wire                                     busy,          // burst in progress (incl. CS idle time)
    output reg                                      done,          // 1-cycle pulse when CS is released

    // ---- SPI pins ----------------------------------------------------------
    output reg                                      spi_sclk,
    output reg                                      spi_mosi,
    input  wire                                     spi_miso,
    output reg  [NUM_CS-1:0]                        spi_cs_n
);

    // -------------------------------------------------------------------------
    // Elaboration-time parameter checks (an unknown module name stops any tool)
    // -------------------------------------------------------------------------
    generate
        if (DATA_WIDTH < 2) begin : g_bad_dw
            spi_ip_master__PARAM_ERROR__DATA_WIDTH_must_be_ge_2 u_param_error ();
        end
        if (NUM_CS < 1) begin : g_bad_cs
            spi_ip_master__PARAM_ERROR__NUM_CS_must_be_ge_1 u_param_error ();
        end
        if (DIV_W < 1) begin : g_bad_div
            spi_ip_master__PARAM_ERROR__DIV_W_must_be_ge_1 u_param_error ();
        end
        if ((CS_SETUP < 0) || (CS_HOLD < 1) || (CS_IDLE < 1)) begin : g_bad_cs_t
            spi_ip_master__PARAM_ERROR__CS_SETUP_ge_0_CS_HOLD_ge_1_CS_IDLE_ge_1 u_param_error ();
        end
        if ((MISO_DLY < 0) || (MISO_DLY > CS_HOLD)) begin : g_bad_dly
            spi_ip_master__PARAM_ERROR__MISO_DLY_must_be_0_to_CS_HOLD u_param_error ();
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Derived constants
    // -------------------------------------------------------------------------
    localparam integer ECW      = $clog2(2 * DATA_WIDTH);   // SCLK edge counter
    localparam integer BCW      = $clog2(DATA_WIDTH);       // RX bit counter
    localparam integer CS_MAX   = (CS_SETUP > CS_HOLD) ?
                                  ((CS_SETUP > CS_IDLE) ? CS_SETUP : CS_IDLE) :
                                  ((CS_HOLD  > CS_IDLE) ? CS_HOLD  : CS_IDLE);
    localparam integer CSC_W    = $clog2(CS_MAX + 1);
    localparam integer TMR_W    = (DIV_W > CSC_W) ? DIV_W : CSC_W;

    /* verilator lint_off WIDTHTRUNC */   // integer -> sized constant, intended
    localparam [ECW-1:0]    LAST_EDGE  = 2 * DATA_WIDTH - 1;
    localparam [BCW-1:0]    LAST_BIT   = DATA_WIDTH - 1;
    localparam [TMR_W-1:0]  SETUP_LAST = (CS_SETUP > 0) ? (CS_SETUP - 1) : 0;
    localparam [TMR_W-1:0]  HOLD_LAST  = CS_HOLD - 1;
    localparam [TMR_W-1:0]  GAP_LAST   = (CS_IDLE > 1) ? (CS_IDLE - 2) : 0;
    localparam [NUM_CS-1:0] CS_ONE     = 1;
    localparam [DIV_W-1:0]  DIV_ONE    = 1;
    /* verilator lint_on WIDTHTRUNC */

    localparam [2:0] ST_IDLE  = 3'd0,  // CS high, waiting for the first word
                     ST_SETUP = 3'd1,  // CS low, CS_SETUP cycles before SCLK phase
                     ST_SHIFT = 3'd2,  // generating 2*DATA_WIDTH SCLK edges
                     ST_PAUSE = 3'd3,  // CS low, SCLK idle, waiting for next word
                     ST_HOLD  = 3'd4,  // CS low, CS_HOLD cycles after last edge
                     ST_GAP   = 3'd5;  // CS high, CS_IDLE recovery

    // -------------------------------------------------------------------------
    // Bit reversal (LSB-first words are reversed once at the boundary so the
    // shift logic is always MSB-first)
    // -------------------------------------------------------------------------
    function [DATA_WIDTH-1:0] bitrev;
        input [DATA_WIDTH-1:0] v;
        integer i;
        begin
            for (i = 0; i < DATA_WIDTH; i = i + 1)
                bitrev[i] = v[DATA_WIDTH-1-i];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Registers
    // -------------------------------------------------------------------------
    reg  [2:0]            state;
    reg  [TMR_W-1:0]      tmr;       // shared timer: CS times and SCLK half period
    reg  [ECW-1:0]        edge_cnt;  // SCLK edge index inside the current word
    reg  [DATA_WIDTH-1:0] tx_shift;  // MSB is the next bit to drive
    reg                   cpha_q;
    reg                   lsb_q;
    reg                   last_q;    // current word ends the burst
    reg  [DIV_W-1:0]      div_q;     // effective half period (>= 1)

    // -------------------------------------------------------------------------
    // Control decode
    // -------------------------------------------------------------------------
    wire [DIV_W-1:0] div_in    = (cfg_sclk_div == {DIV_W{1'b0}}) ? DIV_ONE : cfg_sclk_div;
    wire [TMR_W-1:0] half_last = div_q - 1'b1;

    wire tick      = (state == ST_SHIFT) && (tmr == half_last);  // an SCLK edge is generated now
    wire last_edge = (edge_cnt == LAST_EDGE);
    // Even edges are leading, odd edges trailing. CPHA=0 samples on leading,
    // CPHA=1 on trailing; data is driven on the other edge. For CPHA=0 the
    // last trailing edge is the word boundary, where the next word is loaded.
    wire smp_edge  = tick && (edge_cnt[0] == cpha_q);
    wire drv_edge  = tick && (edge_cnt[0] != cpha_q) && !last_edge;

    // Words are accepted: in IDLE (once SCLK already sits at the requested
    // idle level), at a word boundary inside a burst, or while paused.
    wire accept_idle  = (state == ST_IDLE) && (spi_sclk == cfg_cpol);
    wire accept_chain = (state == ST_PAUSE) || (tick && last_edge && !last_q);

    assign tx_ready = accept_idle || accept_chain;
    assign busy     = (state != ST_IDLE);

    wire                  tx_fire  = tx_valid && tx_ready;
    wire                  lsb_eff  = (state == ST_IDLE) ? cfg_lsb_first : lsb_q;
    wire                  cpha_eff = (state == ST_IDLE) ? cfg_cpha      : cpha_q;
    wire [DATA_WIDTH-1:0] tx_word  = lsb_eff ? bitrev(tx_data) : tx_data;
    wire [NUM_CS-1:0]     cs_onehot = CS_ONE << cfg_cs_sel;

    // -------------------------------------------------------------------------
    // Main FSM, SCLK / MOSI / CS generation
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= ST_IDLE;
            tmr      <= {TMR_W{1'b0}};
            edge_cnt <= {ECW{1'b0}};
            tx_shift <= {DATA_WIDTH{1'b0}};
            cpha_q   <= 1'b0;
            lsb_q    <= 1'b0;
            last_q   <= 1'b1;
            div_q    <= DIV_ONE;
            done     <= 1'b0;
            spi_sclk <= 1'b0;
            spi_mosi <= 1'b0;
            spi_cs_n <= {NUM_CS{1'b1}};
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    spi_mosi <= 1'b0;
                    if (spi_sclk != cfg_cpol) begin
                        // New idle polarity: move SCLK while every CS is high,
                        // then keep CS high for CS_IDLE more cycles so no slave
                        // sees this SCLK edge next to its CS falling edge.
                        spi_sclk <= cfg_cpol;
                        tmr      <= {TMR_W{1'b0}};
                        if (CS_IDLE > 1) state <= ST_GAP;
                    end else if (tx_fire) begin
                        cpha_q   <= cfg_cpha;
                        lsb_q    <= cfg_lsb_first;
                        div_q    <= div_in;
                        spi_cs_n <= ~cs_onehot;
                        tmr      <= {TMR_W{1'b0}};
                        edge_cnt <= {ECW{1'b0}};
                        state    <= (CS_SETUP == 0) ? ST_SHIFT : ST_SETUP;
                    end
                end

                ST_SETUP: begin
                    if (tmr == SETUP_LAST) begin
                        tmr   <= {TMR_W{1'b0}};
                        state <= ST_SHIFT;
                    end else begin
                        tmr <= tmr + 1'b1;
                    end
                end

                ST_SHIFT: begin
                    if (tick) begin
                        tmr      <= {TMR_W{1'b0}};
                        spi_sclk <= ~spi_sclk;
                        if (drv_edge) begin
                            spi_mosi <= tx_shift[DATA_WIDTH-1];
                            tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                        end
                        if (last_edge) begin
                            edge_cnt <= {ECW{1'b0}};
                            if (last_q)
                                state <= ST_HOLD;
                            else if (!tx_valid)
                                state <= ST_PAUSE;
                            // else: next word is loaded below, stay in SHIFT
                        end else begin
                            edge_cnt <= edge_cnt + 1'b1;
                        end
                    end else begin
                        tmr <= tmr + 1'b1;
                    end
                end

                ST_PAUSE: begin
                    if (tx_valid) begin                // tx_ready is 1 here
                        tmr   <= {TMR_W{1'b0}};
                        state <= ST_SHIFT;
                    end
                end

                ST_HOLD: begin
                    if (tmr == HOLD_LAST) begin
                        tmr      <= {TMR_W{1'b0}};
                        spi_cs_n <= {NUM_CS{1'b1}};
                        done     <= 1'b1;
                        state    <= (CS_IDLE > 1) ? ST_GAP : ST_IDLE;
                    end else begin
                        tmr <= tmr + 1'b1;
                    end
                end

                ST_GAP: begin
                    if (tmr == GAP_LAST) begin
                        tmr   <= {TMR_W{1'b0}};
                        state <= ST_IDLE;
                    end else begin
                        tmr <= tmr + 1'b1;
                    end
                end

                default: begin
                    state    <= ST_IDLE;
                    tmr      <= {TMR_W{1'b0}};
                    spi_cs_n <= {NUM_CS{1'b1}};
                end
            endcase

            // Word load (start of burst, word boundary or end of pause).
            // CPHA=0 puts bit 0 on MOSI now (one half period before the first
            // sampling edge); CPHA=1 drives it on the first leading edge.
            if (tx_fire) begin
                last_q <= tx_last;
                if (!cpha_eff) begin
                    spi_mosi <= tx_word[DATA_WIDTH-1];
                    tx_shift <= {tx_word[DATA_WIDTH-2:0], 1'b0};
                end else begin
                    tx_shift <= tx_word;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // MISO capture (optionally delayed sampling strobe)
    // -------------------------------------------------------------------------
    wire cap;

    generate
        if (MISO_DLY == 0) begin : g_cap_direct
            assign cap = smp_edge;
        end else begin : g_cap_delayed
            reg [MISO_DLY-1:0] smp_pipe;
            integer k;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    smp_pipe <= {MISO_DLY{1'b0}};
                end else begin
                    smp_pipe[0] <= smp_edge;
                    for (k = 1; k < MISO_DLY; k = k + 1)
                        smp_pipe[k] <= smp_pipe[k-1];
                end
            end
            assign cap = smp_pipe[MISO_DLY-1];
        end
    endgenerate

    reg  [DATA_WIDTH-2:0] rx_shift;   // bits received so far (newest in LSB)
    reg  [BCW-1:0]        rx_cnt;
    wire [DATA_WIDTH-1:0] rx_word = {rx_shift, spi_miso};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_shift <= {(DATA_WIDTH-1){1'b0}};
            rx_cnt   <= {BCW{1'b0}};
            rx_valid <= 1'b0;
            rx_data  <= {DATA_WIDTH{1'b0}};
        end else begin
            rx_valid <= 1'b0;
            if (cap) begin
                rx_shift <= rx_word[DATA_WIDTH-2:0];
                if (rx_cnt == LAST_BIT) begin
                    rx_cnt   <= {BCW{1'b0}};
                    rx_valid <= 1'b1;
                    rx_data  <= lsb_q ? bitrev(rx_word) : rx_word;
                end else begin
                    rx_cnt <= rx_cnt + 1'b1;
                end
            end else if (state == ST_IDLE) begin
                rx_cnt <= {BCW{1'b0}};                 // re-align every burst
            end
        end
    end

endmodule

`default_nettype wire
