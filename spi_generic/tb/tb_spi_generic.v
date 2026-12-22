// =============================================================================
// Testbench   : tb_spi_generic
// Description : Self-checking system test of de10_spi_generic_top.
//
//   Run once per SPI mode:  iverilog ... -P tb_spi_generic.SPI_MODE=<0..3>
//
//   A second slave (same IP + core, its own 40 MHz clock, different memory
//   contents) sits on CS1 and shares the MISO wire with the on-chip slave.
//   It can be unplugged (slave1_en = 0) to show the "empty slot" case.
//
//   A bus monitor decodes every frame from the pins (in the selected mode)
//   and the tests check, per access:
//     * frame A: MOSI = command, MISO = 0xFFFF (the unchecked "false frame")
//     * frame B: MOSI = NOP 0xFFFF, MISO = the expected answer
//     * 2 frames per attempt, CS-high gap between frames < 2 us (no WAIT_PROC)
//     * MISO is released (pulled up) whenever no enabled slave is selected
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_spi_generic;

    parameter integer SPI_MODE = 0;

    localparam integer CPOL     = (SPI_MODE >> 1) & 1;
    localparam integer CPHA     = SPI_MODE & 1;
    localparam         SMP_RISE = (CPOL == CPHA);
    localparam integer DEB      = 4;

    // ---------------------------------------------------------------------
    // Clocks, board I/O
    // ---------------------------------------------------------------------
    reg clk50 = 1'b0;
    always #10 clk50 = ~clk50;          // 50 MHz board clock

    reg clk40 = 1'b0;
    always #12.5 clk40 = ~clk40;        // slave 1's own clock

    reg  [3:0] KEY = 4'hF;
    reg  [9:0] SW  = 10'h000;
    wire [9:0] LEDR;
    wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5;
    wire       sclk_w, cs0_w, mosi_w, cs1_w;
    tri        miso_w;
    pullup (miso_w);                    // the board pin's weak pull-up

    de10_spi_generic_top #(
        .DEBOUNCE_CYCLES (DEB),
        .SPI_MODE        (SPI_MODE)
    ) dut (
        .CLOCK_50  (clk50),
        .KEY       (KEY),
        .SW        (SW),
        .LEDR      (LEDR),
        .HEX0 (HEX0), .HEX1 (HEX1), .HEX2 (HEX2),
        .HEX3 (HEX3), .HEX4 (HEX4), .HEX5 (HEX5),
        .SPI_SCLK  (sclk_w),
        .SPI_CS0_N (cs0_w),
        .SPI_MOSI  (mosi_w),
        .SPI_MISO  (miso_w),
        .SPI_CS1_N (cs1_w)
    );

    // ---------------------------------------------------------------------
    // Slave 1 on CS1 (external chip model built from the same IP)
    // ---------------------------------------------------------------------
    reg         slave1_en = 1'b0;
    reg         s1_rst_n  = 1'b0;
    wire        s1_cs_n   = slave1_en ? cs1_w : 1'b1;
    wire        s1_miso, s1_oe, s1_rx_valid, s1_tx_valid, s1_tx_ready;
    wire [15:0] s1_rx_data, s1_tx_data;

    spi_ip_slave #(
        .DATA_WIDTH (16), .CPOL (CPOL), .CPHA (CPHA), .LSB_FIRST (0),
        .SYNC_STAGES (2), .TX_DEFAULT (16'hFFFF)
    ) u_s1_phy (
        .clk (clk40), .rst_n (s1_rst_n),
        .spi_sclk (sclk_w), .spi_cs_n (s1_cs_n), .spi_mosi (mosi_w),
        .spi_miso (s1_miso), .spi_miso_oe (s1_oe),
        .tx_valid (s1_tx_valid), .tx_ready (s1_tx_ready), .tx_data (s1_tx_data),
        .rx_valid (s1_rx_valid), .rx_data (s1_rx_data),
        .cs_active (), .frame_start (), .frame_end (), .tx_underrun (), .rx_partial ()
    );

    spi_gen_slave_core #(.INIT_TRIM (8'h99), .INIT_BASE (8'h80)) u_s1_core (
        .clk (clk40), .rst_n (s1_rst_n),
        .rx_valid (s1_rx_valid), .rx_data (s1_rx_data),
        .tx_valid (s1_tx_valid), .tx_ready (s1_tx_ready), .tx_data (s1_tx_data),
        .cmd_done (), .cmd_bad ()
    );

    assign miso_w = s1_oe ? s1_miso : 1'bz;

    // ---------------------------------------------------------------------
    // Reference model helpers
    // ---------------------------------------------------------------------
    function [2:0] crc_n;
        input [15:0] d;
        input integer n;          // bits used, MSB first, from d[n-1]
        integer i;
        reg [2:0] c;
        reg fb;
        begin
            c = 3'b000;
            for (i = n - 1; i >= 0; i = i - 1) begin
                fb = c[2] ^ d[i];
                c  = {c[1], c[0] ^ fb, fb};
            end
            crc_n = c;
        end
    endfunction

    function [15:0] frame;
        input [3:0] a;
        input       rw;
        input [7:0] d;
        reg  [12:0] p;
        begin
            p     = {a, rw, d};
            frame = {p, crc_n({3'b000, p}, 13)};
        end
    endfunction

    // ---------------------------------------------------------------------
    // Score keeping
    // ---------------------------------------------------------------------
    integer checks = 0;
    integer errors = 0;
    integer mon_errors = 0;

    task check;
        input        cond;
        input [8*96-1:0] msg;
        begin
            checks = checks + 1;
            if (cond) $display("  [PASS] %0s", msg);
            else begin
                errors = errors + 1;
                $display("  [FAIL] %0s   (t=%0t)", msg, $time);
            end
        end
    endtask

    // ---------------------------------------------------------------------
    // Bus monitor (decodes from the pins, mode aware)
    // ---------------------------------------------------------------------
    integer     nframes = 0;
    reg  [15:0] f_mosi [0:1023];
    reg  [15:0] f_miso [0:1023];
    reg  [15:0] sh_mosi, sh_miso;
    integer     nbits;
    realtime    t_cs_rise = 0.0, t_cs_fall = 0.0;
    realtime    max_gap = 0.0, min_gap = 1.0e12;
    reg         in_access = 1'b0;   // gaps are only measured inside one access
    reg         allow_partial = 1'b0;  // test 9 cuts a frame with reset on purpose
    reg         gap_ref = 1'b0;        // a frame of this access has ended
    realtime    t_acc0 = 0.0;          // CS fall of this access's first frame
    wire        any_cs = ~cs0_w | ~cs1_w;

    always @(posedge any_cs) begin   // frame start
        sh_mosi   = 16'h0;
        sh_miso   = 16'h0;
        nbits     = 0;
        t_cs_fall = $realtime;
        if (in_access && !gap_ref) t_acc0 = $realtime;
        if (in_access && gap_ref) begin
            if (t_cs_fall - t_cs_rise > max_gap) max_gap = t_cs_fall - t_cs_rise;
            if (t_cs_fall - t_cs_rise < min_gap) min_gap = t_cs_fall - t_cs_rise;
        end
    end

    always @(sclk_w) begin
        if (any_cs && ((sclk_w == 1'b1) == SMP_RISE)) begin
            sh_mosi = {sh_mosi[14:0], mosi_w};
            sh_miso = {sh_miso[14:0], miso_w};
            nbits   = nbits + 1;
            if (miso_w !== 1'b0 && miso_w !== 1'b1) begin
                mon_errors = mon_errors + 1;
                $display("  [MON] MISO is %b at a sampling edge (t=%0t)", miso_w, $time);
            end
        end
    end

    always @(negedge any_cs) begin   // frame end
        t_cs_rise = $realtime;
        gap_ref   = in_access;
        if ((nbits != 16) && !allow_partial) begin
            mon_errors = mon_errors + 1;
            $display("  [MON] frame with %0d bits (t=%0t)", nbits, $time);
        end
        f_mosi[nframes] = sh_mosi;
        f_miso[nframes] = sh_miso;
        nframes = nframes + 1;
    end

    // Never two chip selects at once; MISO released when nothing drives it
    always @(cs0_w or cs1_w) begin
        if (!cs0_w && !cs1_w) begin
            mon_errors = mon_errors + 1;
            $display("  [MON] CS0 and CS1 low together (t=%0t)", $time);
        end
    end

    always @(posedge clk50) begin
        if (cs0_w && dut.s_miso_oe) begin
            mon_errors = mon_errors + 1;
            $display("  [MON] on-chip slave drives MISO while CS0 is high (t=%0t)", $time);
        end
        if (cs0_w && !s1_oe && (miso_w !== 1'b1)) begin
            mon_errors = mon_errors + 1;
            $display("  [MON] MISO not released (= %b) with no slave selected (t=%0t)", miso_w, $time);
        end
    end

    // ---------------------------------------------------------------------
    // Result capture
    // ---------------------------------------------------------------------
    integer    nres = 0;
    reg        r_ok;
    reg  [7:0] r_data;
    reg  [3:0] r_retries;

    always @(posedge dut.clk_12m) begin
        if (dut.res_valid) begin
            nres      = nres + 1;
            r_ok      = dut.res_ok;
            r_data    = dut.res_rdata;
            r_retries = dut.res_retries;
        end
    end

    // ---------------------------------------------------------------------
    // Board actions
    // ---------------------------------------------------------------------
    task press;
        input integer k;
        begin
            KEY[k] = 1'b0;
            repeat (DEB + 6) @(posedge dut.clk_12m);
            KEY[k] = 1'b1;
            repeat (DEB + 6) @(posedge dut.clk_12m);
        end
    endtask

    task wait_result;
        input integer before;
        integer guard;
        begin
            guard = 0;
            while ((nres == before) && (guard < 20000)) begin
                @(posedge dut.clk_12m);
                guard = guard + 1;
            end
            if (guard >= 20000) begin
                errors = errors + 1;
                $display("  [FAIL] timeout waiting for a result");
            end
            repeat (80) @(posedge dut.clk_12m);   // let CS rise after the last frame
        end
    endtask

    // One access from the switches; checks result and the frames on the bus
    task access;
        input       rw;
        input [3:0] a;
        input [7:0] d;           // write data, or expected read data
        input       cs;
        input       exp_ok;
        input [3:0] exp_retries;
        input [8*64-1:0] name;
        integer n0, r0, k, nf;
        reg   [15:0] exp_ans;
        reg          frames_ok;
        begin
            if (!rw) begin
                SW[7:0] = d;
                repeat (4) @(posedge dut.clk_12m);
                press(2);                         // latch write data
            end
            SW[3:0] = a;
            SW[8]   = rw;
            SW[9]   = cs;
            repeat (4) @(posedge dut.clk_12m);
            n0 = nframes;
            r0 = nres;
            gap_ref   = 1'b0;
            in_access = 1'b1;
            press(1);
            wait_result(r0);
            in_access = 1'b0;

            $display("%0s", name);
            check(r_ok == exp_ok, "result ok flag");
            if (exp_ok) check(r_data == d, "data");
            check(r_retries == exp_retries, "retry count");

            // frames of this access
            nf        = nframes - n0;
            exp_ans   = frame(a, rw, d);
            frames_ok = (nf == 2 * (exp_retries + 1));
            for (k = n0; k < nframes; k = k + 2) begin
                if (f_mosi[k]   !== frame(a, rw, rw ? 8'h00 : d)) frames_ok = 1'b0;
                if (f_miso[k]   !== 16'hFFFF)                     frames_ok = 1'b0;
                if (f_mosi[k+1] !== 16'hFFFF)                     frames_ok = 1'b0;
                if (exp_ok && (f_miso[k+1] !== exp_ans))          frames_ok = 1'b0;
            end
            if (nf >= 2)
                $display("    bus: A  MOSI=%h MISO=%h | B  MOSI=%h MISO=%h  (%0d frames)",
                         f_mosi[n0], f_miso[n0], f_mosi[n0+1], f_miso[n0+1], nf);
            check(frames_ok, "frames: A = command / 0xFFFF, B = NOP / answer");
        end
    endtask

    // ---------------------------------------------------------------------
    // Test sequence
    // ---------------------------------------------------------------------
    integer i, r0, nb, r_fail;
    realtime t0, t1;

    initial begin
        $dumpfile("sim/tb_spi_generic.vcd");
        $dumpvars(0, tb_spi_generic);

        $display("============================================================");
        $display(" spi_generic system test, SPI mode %0d (CPOL=%0d CPHA=%0d)", SPI_MODE, CPOL, CPHA);
        $display("============================================================");

        KEY = 4'hE;                               // KEY0 pressed = reset
        repeat (10) @(posedge clk50);
        s1_rst_n = 1'b1;
        KEY[0] = 1'b1;
        nb = nframes;

        // ---- 1. boot ------------------------------------------------------
        t0 = $realtime;
        wait_result(0);
        $display("Test 1: boot read of address F");
        check(r_ok && (r_data == 8'h23) && (r_retries == 0), "boot read F = 0x23");
        check(f_mosi[nb] == frame(4'hF, 1'b1, 8'h00) && f_miso[nb+1] == frame(4'hF, 1'b1, 8'h23),
              "boot frames on the bus");
        check(LEDR[0] && !LEDR[1], "LEDR0 on, LEDR1 off");

        // ---- 2. read every address ---------------------------------------
        $display("Test 2: read all 16 addresses");
        r_fail = 0;
        for (i = 0; i < 16; i = i + 1) begin
            SW[3:0] = i[3:0];
            SW[8]   = 1'b1;
            SW[9]   = 1'b0;
            repeat (4) @(posedge dut.clk_12m);
            r0 = nres;
            in_access = 1'b1;
            if (i == 3) t0 = $realtime;
            press(1);
            wait_result(r0);
            in_access = 1'b0;
            if (!(r_ok && (r_data == ((i == 15) ? 8'h23 : (8'h10 + i[7:0]))) && (r_retries == 0))) begin
                r_fail = r_fail + 1;
                $display("    read %h gave ok=%b data=%h", i, r_ok, r_data);
            end
        end
        check(r_fail == 0, "16 reads: 0x10 + address, 0x23 at F, no retries");

        // ---- 3. one access in detail + timing ----------------------------
        max_gap = 0.0;
        access(1'b1, 4'h3, 8'h13, 1'b0, 1'b1, 4'd0, "Test 3: read address 3");
        $display("    gap between frame A and frame B: %0.2f us (spi_fpga waited 6 us + CS times)",
                 max_gap / 1000.0);
        $display("    one access (frame A CS fall -> frame B CS rise): %0.2f us (spi_fpga: about 74 us)",
                 (t_cs_rise - t_acc0) / 1000.0);
        check(max_gap < 2000.0, "no processing wait between the frames");

        // ---- 4. writes and read-back ---------------------------------------
        access(1'b0, 4'h5, 8'hC3, 1'b0, 1'b1, 4'd0, "Test 4a: write 0xC3 to address 5");
        access(1'b1, 4'h5, 8'hC3, 1'b0, 1'b1, 4'd0, "Test 4b: read back address 5");
        access(1'b0, 4'h0, 8'h5A, 1'b0, 1'b1, 4'd0, "Test 4c: write 0x5A to address 0");
        access(1'b1, 4'h0, 8'h5A, 1'b0, 1'b1, 4'd0, "Test 4d: read back address 0");

        // ---- 5. one-shot fault -> one retry ------------------------------
        press(3);
        check(LEDR[8], "KEY3 arms the fault (LEDR8)");
        access(1'b1, 4'h5, 8'hC3, 1'b0, 1'b1, 4'd1, "Test 5: read 5 with one flipped MISO bit");
        check(!LEDR[8], "fault disarmed after one use");

        // ---- 6. a command is queued, not dropped -------------------------
        $display("Test 6: second Go while the first access is still running");
        SW[3:0] = 4'h2; SW[8] = 1'b1; SW[9] = 1'b0;
        repeat (4) @(posedge dut.clk_12m);
        r0 = nres;
        press(1);                                  // read 2 starts
        SW[3:0] = 4'h7;
        repeat (4) @(posedge dut.clk_12m);
        check(dut.ctrl_busy, "controller is busy when the 2nd Go comes");
        press(1);                                  // read 7 while busy
        wait_result(r0);
        check(r_ok && r_data == 8'h12, "first result: address 2 = 0x12");
        wait_result(r0 + 1);
        check(r_ok && r_data == 8'h17, "second result: address 7 = 0x17 (was queued)");

        // ---- 7. empty slot on CS1 -----------------------------------------
        access(1'b1, 4'h2, 8'h00, 1'b1, 1'b0, 4'd3, "Test 7: read from CS1 with no slave there");
        check(LEDR[1] && (LEDR[7:4] == 4'd3), "LEDR1 error, LEDR7:4 = 3 retries");
        check(HEX5 == 7'b0000110, "HEX5 shows E");

        // ---- 8. second slave plugged into CS1 -----------------------------
        slave1_en = 1'b1;
        access(1'b1, 4'h2, 8'h82, 1'b1, 1'b1, 4'd0, "Test 8a: read 2 from slave 1 (shared MISO)");
        access(1'b0, 4'h2, 8'hEE, 1'b1, 1'b1, 4'd0, "Test 8b: write 0xEE to slave 1, address 2");
        access(1'b1, 4'h2, 8'h12, 1'b0, 1'b1, 4'd0, "Test 8c: slave 0 address 2 unchanged");
        access(1'b1, 4'h2, 8'hEE, 1'b1, 1'b1, 4'd0, "Test 8d: slave 1 address 2 = 0xEE");
        slave1_en = 1'b0;

        // ---- 9. reset in the middle of an access ---------------------------
        $display("Test 9: KEY0 reset in the middle of a frame");
        SW[3:0] = 4'h5; SW[8] = 1'b1; SW[9] = 1'b0;
        repeat (4) @(posedge dut.clk_12m);
        press(1);
        wait (cs0_w == 1'b0);
        repeat (100) @(posedge dut.clk_12m);
        r0 = nres;
        allow_partial = 1'b1;
        KEY[0] = 1'b0;
        repeat (20) @(posedge clk50);
        check(cs0_w && cs1_w && (dut.s_miso_oe == 1'b0), "reset: CS high, MISO released");
        KEY[0] = 1'b1;
        allow_partial = 1'b0;
        wait_result(r0);
        check(r_ok && r_data == 8'h23 && r_retries == 0, "boot read after reset is clean");
        access(1'b1, 4'h5, 8'h15, 1'b0, 1'b1, 4'd0, "Test 9b: memory reloaded (address 5 = 0x15)");

        // ---- summary --------------------------------------------------------
        $display("============================================================");
        $display(" SPI mode         : %0d", SPI_MODE);
        $display(" Frames on bus    : %0d", nframes);
        $display(" Checks           : %0d", checks);
        $display(" Check errors     : %0d", errors);
        $display(" Monitor errors   : %0d", mon_errors);
        $display(" Sim time         : %0.2f ms", $realtime / 1.0e6);
        if ((errors == 0) && (mon_errors == 0))
            $display(" STATUS           : ALL TESTS PASSED");
        else
            $display(" STATUS           : FAILED");
        $display("============================================================");
        $finish;
    end

    initial begin
        #20_000_000;
        $display(" STATUS           : FAILED (global timeout)");
        $finish;
    end

endmodule

`default_nettype wire
