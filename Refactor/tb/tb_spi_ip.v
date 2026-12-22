// =============================================================================
// Testbench   : tb_spi_ip
// Description : Self-checking loopback of the spi_ip master against 8 slaves
//               sharing one SPI bus (8 chip selects):
//                 CS 0..3 : spi_ip_slave      (oversampled)  in modes 0..3
//                 CS 4..7 : spi_ip_slave_sclk (SCLK-clocked) in modes 0..3
//               Bit order is mixed so both MSB- and LSB-first run on both
//               slave types. Three unrelated clocks:
//                 mclk 100 MHz (master), oclk ~73.5 MHz (oversampled slaves),
//                 uclk 8 MHz (SCLK-clocked slaves: slower than SCLK!)
//
//   Random phase : random target, burst length (1..5), SCLK divider, random
//                  mid-burst stalls (CS held, SCLK parked) and idle gaps.
//                  Every word in both directions is checked against a
//                  per-slave scoreboard, in order, so a lost / duplicated /
//                  reordered word is caught.
//   Directed     : slave 0's TX feeder is stopped -> the next burst must
//                  return the one buffered word, then TX_DEFAULT words, with
//                  exactly one tx_underrun per default word.
//
// Run          : see ../sim/run.sh  (iverilog -g2005)
// Parameters   : W, MISO_DLY, N_BURSTS, SEED
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_spi_ip;

    parameter integer W        = 8;
    parameter integer MISO_DLY = 0;
    parameter integer N_BURSTS = 400;
    parameter integer SEED     = 1;

    localparam integer NS = 8;      // slaves / chip selects
    localparam integer QD = 8192;   // scoreboard depth per slave

    // -------------------------------------------------------------------------
    // Clocks and reset
    // -------------------------------------------------------------------------
    reg mclk = 1'b0;  always #5.0  mclk = ~mclk;   // 100 MHz
    reg oclk = 1'b0;  always #6.8  oclk = ~oclk;   // ~73.5 MHz
    reg uclk = 1'b0;  always #62.5 uclk = ~uclk;   // 8 MHz
    reg rst_n = 1'b0;

    // -------------------------------------------------------------------------
    // Master
    // -------------------------------------------------------------------------
    reg           cfg_cpol, cfg_cpha, cfg_lsb;
    reg  [15:0]   cfg_div;
    reg  [2:0]    cfg_cs;
    reg           tx_valid, tx_last;
    reg  [W-1:0]  tx_data;
    wire          tx_ready, rx_valid, busy, done;
    wire [W-1:0]  rx_data;
    wire          sclk, mosi;
    wire [NS-1:0] cs_n;
    tri0          miso;             // pulled low when no slave drives

    spi_ip_master #(
        .DATA_WIDTH (W),
        .NUM_CS     (NS),
        .DIV_W      (16),
        .CS_SETUP   (4),
        .CS_HOLD    (4),
        .CS_IDLE    (8),
        .MISO_DLY   (MISO_DLY)
    ) u_master (
        .clk           (mclk),
        .rst_n         (rst_n),
        .cfg_cpol      (cfg_cpol),
        .cfg_cpha      (cfg_cpha),
        .cfg_lsb_first (cfg_lsb),
        .cfg_sclk_div  (cfg_div),
        .cfg_cs_sel    (cfg_cs),
        .tx_valid      (tx_valid),
        .tx_ready      (tx_ready),
        .tx_data       (tx_data),
        .tx_last       (tx_last),
        .rx_valid      (rx_valid),
        .rx_data       (rx_data),
        .busy          (busy),
        .done          (done),
        .spi_sclk      (sclk),
        .spi_mosi      (mosi),
        .spi_miso      (miso),
        .spi_cs_n      (cs_n)
    );

    // -------------------------------------------------------------------------
    // Per-slave configuration (must match the generate block below)
    // -------------------------------------------------------------------------
    function integer f_cpol; input integer i; f_cpol = (i % 4) / 2; endfunction
    function integer f_cpha; input integer i; f_cpha = (i % 4) % 2; endfunction
    function integer f_lsb;
        input integer i;
        f_lsb = (((i % 4) == 1) || ((i % 4) == 2)) ? (i < 4) : (i >= 4);
    endfunction

    // -------------------------------------------------------------------------
    // Scoreboards: m2s = master -> slave, s2m = slave -> master
    // -------------------------------------------------------------------------
    reg [W-1:0] m2s_q [0:NS*QD-1];
    reg [W-1:0] s2m_q [0:NS*QD-1];
    integer     m2s_wp [0:NS-1];
    integer     m2s_rp [0:NS-1];
    integer     s2m_wp [0:NS-1];
    integer     s2m_rp [0:NS-1];
    integer     n_underrun [0:NS-1];
    integer     errors   = 0;
    integer     seed_v   = SEED;
    integer     cur_tgt  = 0;
    reg         directed = 1'b0;
    reg [NS-1:0] feed_en = {NS{1'b1}};

    // -------------------------------------------------------------------------
    // Slaves
    // -------------------------------------------------------------------------
    wire [NS-1:0] s_miso, s_oe;

    genvar gi;
    generate
        for (gi = 0; gi < NS; gi = gi + 1) begin : g_s
            localparam integer MODE  = gi % 4;
            localparam integer P_POL = MODE / 2;
            localparam integer P_PHA = MODE % 2;
            localparam integer P_LSB = (((MODE == 1) || (MODE == 2)) ? (gi < 4) : (gi >= 4)) ? 1 : 0;

            assign miso = s_oe[gi] ? s_miso[gi] : 1'bz;

            wire         rxv;
            wire [W-1:0] rxd;

            if (gi < 4) begin : g_os
                // ---------------- oversampled slave ---------------------------
                reg          tv;
                reg  [W-1:0] td;
                wire         tr, und, part, fs, fe, act;

                spi_ip_slave #(
                    .DATA_WIDTH (W),
                    .CPOL       (P_POL),
                    .CPHA       (P_PHA),
                    .LSB_FIRST  (P_LSB)
                ) u_slave (
                    .clk         (oclk),
                    .rst_n       (rst_n),
                    .spi_sclk    (sclk),
                    .spi_cs_n    (cs_n[gi]),
                    .spi_mosi    (mosi),
                    .spi_miso    (s_miso[gi]),
                    .spi_miso_oe (s_oe[gi]),
                    .tx_valid    (tv & feed_en[gi]),
                    .tx_ready    (tr),
                    .tx_data     (td),
                    .rx_valid    (rxv),
                    .rx_data     (rxd),
                    .cs_active   (act),
                    .frame_start (fs),
                    .frame_end   (fe),
                    .tx_underrun (und),
                    .rx_partial  (part)
                );

                // Feeder: keep the one-word TX buffer full; log accepted words.
                always @(posedge oclk or negedge rst_n) begin
                    if (!rst_n) begin
                        tv <= 1'b0;
                        td <= {W{1'b0}};
                    end else begin
                        if (tv && feed_en[gi] && tr) begin
                            s2m_q[gi*QD + s2m_wp[gi]] = td;
                            s2m_wp[gi]                = s2m_wp[gi] + 1;
                        end
                        if (!tv || (feed_en[gi] && tr)) begin
                            tv <= 1'b1;
                            td <= $random(seed_v);
                        end
                    end
                end

                always @(posedge oclk) begin
                    if (rst_n && und) begin
                        n_underrun[gi] = n_underrun[gi] + 1;
                        if (!directed) begin
                            $display("%t ERROR slave %0d: unexpected tx_underrun", $time, gi);
                            errors = errors + 1;
                        end
                    end
                    if (rst_n && part) begin
                        $display("%t ERROR slave %0d: rx_partial", $time, gi);
                        errors = errors + 1;
                    end
                    if (rxv) check_m2s(gi, rxd);
                end

            end else begin : g_sc
                // ---------------- SCLK-clocked slave --------------------------
                reg  [W-1:0] td;
                reg  [W-1:0] nw;
                reg          primed;
                wire         tl, fs, fe, act;

                spi_ip_slave_sclk #(
                    .DATA_WIDTH (W),
                    .CPOL       (P_POL),
                    .CPHA       (P_PHA),
                    .LSB_FIRST  (P_LSB)
                ) u_slave (
                    .clk         (uclk),
                    .rst_n       (rst_n),
                    .spi_sclk    (sclk),
                    .spi_cs_n    (cs_n[gi]),
                    .spi_mosi    (mosi),
                    .spi_miso    (s_miso[gi]),
                    .spi_miso_oe (s_oe[gi]),
                    .tx_data     (td),
                    .tx_load     (tl),
                    .rx_valid    (rxv),
                    .rx_data     (rxd),
                    .cs_active   (act),
                    .frame_start (fs),
                    .frame_end   (fe)
                );

                // tx_data is quasi-static: replace it right after each tx_load.
                always @(posedge uclk or negedge rst_n) begin
                    if (!rst_n) begin
                        primed <= 1'b0;
                        td     <= {W{1'b0}};
                    end else if (!primed || tl) begin
                        nw                        = $random(seed_v);
                        td                       <= nw;
                        s2m_q[gi*QD + s2m_wp[gi]] = nw;
                        s2m_wp[gi]                = s2m_wp[gi] + 1;
                        primed                   <= 1'b1;
                    end
                end

                always @(posedge uclk) begin
                    if (rxv) check_m2s(gi, rxd);
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Checkers
    // -------------------------------------------------------------------------
    task check_m2s;
        input integer   s;
        input [W-1:0]   got;
        begin
            if (m2s_rp[s] >= m2s_wp[s]) begin
                $display("%t ERROR slave %0d: received %h but master sent nothing", $time, s, got);
                errors = errors + 1;
            end else if (got !== m2s_q[s*QD + m2s_rp[s]]) begin
                $display("%t ERROR slave %0d: received %h, expected %h", $time, s, got, m2s_q[s*QD + m2s_rp[s]]);
                errors = errors + 1;
            end
            m2s_rp[s] = m2s_rp[s] + 1;
        end
    endtask

    // Master receive: next word from the current target's TX log, or (only in
    // the directed underrun test) TX_DEFAULT = 0 once that log is empty.
    always @(posedge mclk) begin
        if (rx_valid) begin
            if (s2m_rp[cur_tgt] < s2m_wp[cur_tgt]) begin
                if (rx_data !== s2m_q[cur_tgt*QD + s2m_rp[cur_tgt]]) begin
                    $display("%t ERROR master from slave %0d: got %h, expected %h",
                             $time, cur_tgt, rx_data, s2m_q[cur_tgt*QD + s2m_rp[cur_tgt]]);
                    errors = errors + 1;
                end
                s2m_rp[cur_tgt] = s2m_rp[cur_tgt] + 1;
            end else if (!(directed && (rx_data === {W{1'b0}}))) begin
                $display("%t ERROR master from slave %0d: got %h, slave TX log empty", $time, cur_tgt, rx_data);
                errors = errors + 1;
            end
        end
    end

    // Bus checks: one MISO driver at a time; SCLK at idle level on CS edges.
    always @(s_oe) begin
        if ((s_oe & (s_oe - 1'b1)) != {NS{1'b0}}) begin
            $display("%t ERROR MISO contention, oe=%b", $time, s_oe);
            errors = errors + 1;
        end
    end

    genvar ci;
    generate
        for (ci = 0; ci < NS; ci = ci + 1) begin : g_cs_chk
            always @(cs_n[ci]) begin
                if (rst_n && (sclk !== f_cpol(ci))) begin
                    $display("%t ERROR CS%0d edge with SCLK=%b (CPOL=%0d)", $time, ci, sclk, f_cpol(ci));
                    errors = errors + 1;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stimulus
    // -------------------------------------------------------------------------
    integer b, k, nwords, tgt, i;
    reg [W-1:0] d;

    task run_burst;
        input integer t;
        input integer n;
        input integer div;
        input integer stalls;
        begin
            @(posedge mclk);
            cfg_cpol <= f_cpol(t);
            cfg_cpha <= f_cpha(t);
            cfg_lsb  <= f_lsb(t);
            cfg_div  <= div;
            cfg_cs   <= t;
            cur_tgt   = t;
            @(posedge mclk);
            for (k = 0; k < n; k = k + 1) begin
                d = $random(seed_v);
                tx_valid <= 1'b1;
                tx_data  <= d;
                tx_last  <= (k == n - 1);
                @(posedge mclk);
                while (!tx_ready) @(posedge mclk);
                m2s_q[t*QD + m2s_wp[t]] = d;
                m2s_wp[t]               = m2s_wp[t] + 1;
                tx_valid <= 1'b0;
                if (stalls && (({$random(seed_v)} % 4) == 0))
                    repeat (1 + ({$random(seed_v)} % 300)) @(posedge mclk);   // CS held, SCLK parked
            end
            @(posedge mclk);
            while (busy) @(posedge mclk);
        end
    endtask

    initial begin
        for (i = 0; i < NS; i = i + 1) begin
            m2s_wp[i] = 0; m2s_rp[i] = 0; s2m_wp[i] = 0; s2m_rp[i] = 0; n_underrun[i] = 0;
        end
        tx_valid = 1'b0; tx_last = 1'b0; tx_data = {W{1'b0}};
        cfg_cpol = 1'b0; cfg_cpha = 1'b0; cfg_lsb = 1'b0; cfg_div = 16'd8; cfg_cs = 3'd0;

        #1003 rst_n = 1'b1;
        #2000;

        // ---------------- random phase --------------------------------------
        for (b = 0; b < N_BURSTS; b = b + 1) begin
            tgt    = {$random(seed_v)} % NS;
            nwords = 1 + ({$random(seed_v)} % 5);
            // Oversampled slaves: f_oclk >= 8 x f_sclk -> div >= 8 at 100 MHz.
            // SCLK-clocked slaves: div 6..12 -> SCLK 4.2..8.3 MHz vs 8 MHz uclk.
            run_burst(tgt, nwords, (tgt < 4) ? (8 + {$random(seed_v)} % 7) : (6 + {$random(seed_v)} % 7), 1);
            if (({$random(seed_v)} % 3) == 0) repeat ({$random(seed_v)} % 500) @(posedge mclk);
        end

        // ---------------- directed: TX underrun on slave 0 --------------------
        repeat (200) @(posedge mclk);
        feed_en[0] = 1'b0;                 // buffer keeps its one word, no refill
        repeat (200) @(posedge mclk);
        directed = 1'b1;
        n_underrun[0] = 0;
        run_burst(0, 3, 8, 0);             // expect: buffered word, 0, 0
        repeat (200) @(posedge mclk);
        if (n_underrun[0] != 2) begin
            $display("ERROR directed: expected 2 tx_underrun on slave 0, saw %0d", n_underrun[0]);
            errors = errors + 1;
        end
        directed = 1'b0;

        // ---------------- drain and report -----------------------------------
        #20000;
        for (i = 0; i < NS; i = i + 1) begin
            if (m2s_rp[i] != m2s_wp[i]) begin
                $display("ERROR slave %0d: master sent %0d words, slave received %0d", i, m2s_wp[i], m2s_rp[i]);
                errors = errors + 1;
            end
            if (m2s_wp[i] == 0) begin
                $display("ERROR slave %0d was never exercised", i);
                errors = errors + 1;
            end
            $display("  slave %0d (%s, mode %0d, %s): m->s %0d words, s->m %0d words",
                     i, (i < 4) ? "oversampled " : "sclk-clocked", i % 4,
                     f_lsb(i) ? "LSB" : "MSB", m2s_rp[i], s2m_rp[i]);
        end
        if (errors == 0) $display("TB_SPI_IP PASS  (W=%0d MISO_DLY=%0d bursts=%0d seed=%0d)", W, MISO_DLY, N_BURSTS, SEED);
        else             $display("TB_SPI_IP FAIL  errors=%0d (W=%0d MISO_DLY=%0d seed=%0d)", errors, W, MISO_DLY, SEED);
        $finish;
    end

    // Watchdog
    initial begin
        #200_000_000;
        $display("TB_SPI_IP FAIL  watchdog timeout");
        $finish;
    end

endmodule

`default_nettype wire
