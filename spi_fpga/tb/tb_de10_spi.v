// =============================================================================
// Testbench   : tb_de10_spi
// Description : Self-checking verification suite for de10_spi_top on DE10-Standard.
//
// Coverage    :
//   - Test 1 : Power-on / Reset (KEY[0] press & release) -> auto-boot read of
//              BOOT_ADDR (0xF) returns INIT_TRIM (0x23); LEDR/HEX5..0 verified.
//   - Test 2 : Manual Read of default addresses (0x0->0x10, 0x5->0x15, 0xE->0x1E)
//              including live preview ('r', addr, blank data) before KEY[1] Go.
//   - Test 3 : Manual Write via KEY[2] latch (SW[7:0]=8'hA5 -> SW[8]=0, SW[3:0]=3)
//              verifying live preview ('W','3','A','5') before Go and completion.
//   - Test 4 : Read back 0x3 -> 0xA5 + GPIO[3:0] SPI bus protocol audit
//              (cs_n idle high, 16 sclk edges per frame, 500 kHz period, CRC-3).
//   - Test 5 : Full 16-address Write + Read-back sweep (0x0..0xF) with 0xC0+addr.
//   - Test 6 : Single-shot transient Fault Injection (KEY[3] arm + KEY[1] Read/Write)
//              verifying retry_cnt==1 (LEDR[7:4]==1), valid==1, crc_err==0, HEX5='d'.
//   - Test 7 : Continuous Fault Injection (SW[9]=1 + KEY[1]) verifying 4 failed
//              attempts -> LEDR[7:4]==3, crc_err==1, valid==0, HEX5='E', plus
//              clean recovery after SW[9]=0.
//   - Test 8 : Edge cases — boundary bytes 0x00 @ 0x0 and 0xFF @ 0xF, plus
//              sub-debounce glitch rejection on KEY[1].
// =============================================================================
`timescale 1ns/1ps

module tb_de10_spi;

    // -------------------------------------------------------------------------
    // Board Clocks & I/O
    // -------------------------------------------------------------------------
    reg        CLOCK_50;
    reg  [3:0] KEY;
    reg  [9:0] SW;
    wire [9:0] LEDR;
    wire [6:0] HEX0;
    wire [6:0] HEX1;
    wire [6:0] HEX2;
    wire [6:0] HEX3;
    wire [6:0] HEX4;
    wire [6:0] HEX5;
    wire [3:0] GPIO;

    // 50.000 MHz DE10-Standard Oscillator
    initial begin
        CLOCK_50 = 1'b0;
        forever #10.000 CLOCK_50 = ~CLOCK_50;
    end

    // -------------------------------------------------------------------------
    // DUT Instantiation
    // -------------------------------------------------------------------------
    de10_spi_top #(
        .DEBOUNCE_CYCLES (5),
        .BOOT_ADDR       (4'hF),
        .INIT_TRIM       (8'h23),
        .MAX_RETRIES     (4'd3)
    ) u_dut (
        .CLOCK_50 (CLOCK_50),
        .KEY      (KEY),
        .SW       (SW),
        .LEDR     (LEDR),
        .HEX0     (HEX0),
        .HEX1     (HEX1),
        .HEX2     (HEX2),
        .HEX3     (HEX3),
        .HEX4     (HEX4),
        .HEX5     (HEX5),
        .GPIO     (GPIO)
    );

    // -------------------------------------------------------------------------
    // Waveform Dump & Surfer Debug Helpers
    // -------------------------------------------------------------------------
    reg [3:0] test_step;
    integer   cs_idx;
    integer   sclk_idx;
    integer   mosi_idx;
    integer   miso_idx;

    wire tb_spi_cs_n = ((cs_idx   >= 0) && (cs_idx   < 4)) ? GPIO[cs_idx]   : 1'bx;
    wire tb_spi_sclk = ((sclk_idx >= 0) && (sclk_idx < 4)) ? GPIO[sclk_idx] : 1'bx;
    wire tb_spi_mosi = ((mosi_idx >= 0) && (mosi_idx < 4)) ? GPIO[mosi_idx] : 1'bx;
    wire tb_spi_miso = ((miso_idx >= 0) && (miso_idx < 4)) ? GPIO[miso_idx] : 1'bx;

    initial begin
        $dumpfile("sim/tb_de10_spi.vcd");
        $dumpvars(0, tb_de10_spi);
    end

    // -------------------------------------------------------------------------
    // Scoreboard & Monitor State
    // -------------------------------------------------------------------------
    integer test_pass_cnt;
    integer test_fail_cnt;
    integer proto_err_cnt;
    reg     monitor_en;

    // -------------------------------------------------------------------------
    // 7-Segment Common-Anode Active-Low Encoding: {g, f, e, d, c, b, a}
    // Matches seven_segment_decoder.v (COMMON_ANODE = 1)
    // -------------------------------------------------------------------------
    localparam [6:0] SEG_BLANK   = 7'b1111111;
    localparam [6:0] SEG_d       = 7'b0100001; // ~7'b1011110 (4'hD)
    localparam [6:0] SEG_E       = 7'b0000110; // ~7'b1111001 (4'hE)
    localparam [6:0] SEG_r       = 7'b0101111; // ~7'b1010000 (g, e lit)
    localparam [6:0] SEG_W_U     = 7'b1000001; // ~7'b0111110 (f,e,d,c,b lit)
    localparam [6:0] SEG_W_PRONG = 7'b1010101; // ~7'b0101010 (f,d,b lit)
    localparam [6:0] SEG_W_LOW   = 7'b1100011; // ~7'b0011100 (e,d,c lit)

    function [6:0] hex_to_7seg;
        input [3:0] nib;
        begin
            case (nib)
                4'h0: hex_to_7seg = ~7'b0111111; // 7'b1000000
                4'h1: hex_to_7seg = ~7'b0000110; // 7'b1111001
                4'h2: hex_to_7seg = ~7'b1011011; // 7'b0100100
                4'h3: hex_to_7seg = ~7'b1001111; // 7'b0110000
                4'h4: hex_to_7seg = ~7'b1100110; // 7'b0011001
                4'h5: hex_to_7seg = ~7'b1101101; // 7'b0010010
                4'h6: hex_to_7seg = ~7'b1111101; // 7'b0000010
                4'h7: hex_to_7seg = ~7'b0000111; // 7'b1111000
                4'h8: hex_to_7seg = ~7'b1111111; // 7'b0000000
                4'h9: hex_to_7seg = ~7'b1101111; // 7'b0010000
                4'hA: hex_to_7seg = ~7'b1110111; // 7'b0001000
                4'hB: hex_to_7seg = ~7'b1111100; // 7'b0000011 ('b')
                4'hC: hex_to_7seg = ~7'b0111001; // 7'b1000110 ('C')
                4'hD: hex_to_7seg = ~7'b1011110; // 7'b0100001 ('d')
                4'hE: hex_to_7seg = ~7'b1111001; // 7'b0000110 ('E')
                4'hF: hex_to_7seg = ~7'b1110001; // 7'b0001110 ('F')
                default: hex_to_7seg = 7'b1111111;
            endcase
        end
    endfunction

    function is_seg_W;
        input [6:0] seg;
        begin
            is_seg_W = (seg === SEG_W_U) || (seg === SEG_W_PRONG) || (seg === SEG_W_LOW);
        end
    endfunction

    function [7:0] seg_to_char;
        input [6:0] seg;
        begin
            case (seg)
                7'b1000000: seg_to_char = "0";
                7'b1111001: seg_to_char = "1";
                7'b0100100: seg_to_char = "2";
                7'b0110000: seg_to_char = "3";
                7'b0011001: seg_to_char = "4";
                7'b0010010: seg_to_char = "5";
                7'b0000010: seg_to_char = "6";
                7'b1111000: seg_to_char = "7";
                7'b0000000: seg_to_char = "8";
                7'b0010000: seg_to_char = "9";
                7'b0001000: seg_to_char = "A";
                7'b0000011: seg_to_char = "b";
                7'b1000110: seg_to_char = "C";
                7'b0100001: seg_to_char = "d";
                7'b0000110: seg_to_char = "E";
                7'b0001110: seg_to_char = "F";
                7'b0101111: seg_to_char = "r";
                7'b1000001: seg_to_char = "W";
                7'b1010101: seg_to_char = "W";
                7'b1100011: seg_to_char = "W";
                7'b1111111: seg_to_char = "_";
                default:    seg_to_char = "?";
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // CRC-3 Verification Helper: G(x) = x^3 + x + 1 (4'b1011), Seed = 3'b000
    // -------------------------------------------------------------------------
    function [2:0] tb_calc_crc3_16;
        input [15:0] frame;
        integer      idx;
        reg   [2:0]  c;
        reg          fb;
        begin
            c = 3'b000;
            for (idx = 15; idx >= 0; idx = idx - 1) begin
                fb = c[2] ^ frame[idx];
                c  = {c[1], c[0] ^ fb, fb};
            end
            tb_calc_crc3_16 = c;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Continuous Passive Invariant Monitor
    // -------------------------------------------------------------------------
    always @(posedge CLOCK_50) begin
        if (monitor_en) begin
            if ((LEDR[0] === 1'b1) && (LEDR[1] === 1'b1)) begin
                $display("[PROTO ERROR @ %0t] LEDR[0] (valid) and LEDR[1] (crc_err) both asserted!", $time);
                proto_err_cnt = proto_err_cnt + 1;
            end
            if ((cs_idx >= 0) && (sclk_idx >= 0)) begin
                if ((GPIO[cs_idx] === 1'b1) && (GPIO[sclk_idx] === 1'b1)) begin
                    $display("[PROTO ERROR @ %0t] SCLK high while CS_N idle high!", $time);
                    proto_err_cnt = proto_err_cnt + 1;
                end
            end
        end
    end

    always @(posedge tb_spi_sclk) begin
        if (monitor_en && (tb_spi_cs_n === 1'b1)) begin
            $display("[PROTO ERROR @ %0t] SCLK rising edge while CS_N=1!", $time);
            proto_err_cnt = proto_err_cnt + 1;
        end
    end

    // -------------------------------------------------------------------------
    // Dedicated GPIO[3:0] SPI Bus Audit Monitor (Enabled during Test 4)
    // -------------------------------------------------------------------------
    reg        audit_en;
    integer    audit_frames;
    integer    audit_cur_edges;
    integer    audit_frame_edges [0:3];
    integer    audit_period_errs;
    integer    audit_duty_errs;
    integer    audit_idle_errs;
    reg [15:0] audit_mosi_cap [0:3];
    reg [15:0] audit_miso_cap [0:3];
    realtime   audit_last_rise_ns;
    realtime   audit_cur_rise_ns;
    realtime   audit_period_ns;
    realtime   audit_high_ns;

    always @(negedge tb_spi_cs_n) begin
        if (audit_en) begin
            audit_cur_edges    = 0;
            audit_last_rise_ns = -1.0;
            if (audit_frames < 4) begin
                audit_mosi_cap[audit_frames] = 16'h0000;
                audit_miso_cap[audit_frames] = 16'h0000;
            end
            if (tb_spi_sclk !== 1'b0) begin
                $display("[AUDIT ERROR @ %0t] SCLK not 0 at CS_N falling edge!", $time);
                audit_idle_errs = audit_idle_errs + 1;
            end
        end
    end

    always @(posedge tb_spi_sclk) begin
        if (audit_en) begin
            if (tb_spi_cs_n !== 1'b0) begin
                $display("[AUDIT ERROR @ %0t] SCLK rose while CS_N != 0!", $time);
                audit_idle_errs = audit_idle_errs + 1;
            end else begin
                audit_cur_rise_ns = $realtime;
                if (audit_last_rise_ns >= 0.0) begin
                    audit_period_ns = audit_cur_rise_ns - audit_last_rise_ns;
                    // Nominal SCLK = 12 MHz / 24 = 500 kHz -> T = 2000.0 ns (+/- 20 ns)
                    if ((audit_period_ns < 1980.0) || (audit_period_ns > 2020.0)) begin
                        $display("[AUDIT ERROR @ %0t] SCLK period = %.2f ns (exp ~2000 ns / 500 kHz)!",
                                 $time, audit_period_ns);
                        audit_period_errs = audit_period_errs + 1;
                    end
                end
                audit_last_rise_ns = audit_cur_rise_ns;
                audit_cur_edges    = audit_cur_edges + 1;
                if (audit_frames < 4) begin
                    audit_mosi_cap[audit_frames] = {audit_mosi_cap[audit_frames][14:0], tb_spi_mosi};
                    audit_miso_cap[audit_frames] = {audit_miso_cap[audit_frames][14:0], tb_spi_miso};
                end
            end
        end
    end

    always @(negedge tb_spi_sclk) begin
        if (audit_en && (tb_spi_cs_n === 1'b0) && (audit_last_rise_ns >= 0.0)) begin
            audit_high_ns = $realtime - audit_last_rise_ns;
            if ((audit_high_ns < 990.0) || (audit_high_ns > 1010.0)) begin
                $display("[AUDIT ERROR @ %0t] SCLK high width = %.2f ns (exp ~1000 ns / 50%% duty)!",
                         $time, audit_high_ns);
                audit_duty_errs = audit_duty_errs + 1;
            end
        end
    end

    always @(posedge tb_spi_cs_n) begin
        if (audit_en) begin
            if (audit_frames < 4) begin
                audit_frame_edges[audit_frames] = audit_cur_edges;
            end
            audit_frames = audit_frames + 1;
        end
    end

    // -------------------------------------------------------------------------
    // Helper Tasks: Button Presses & Transaction Wait
    // -------------------------------------------------------------------------
    task press_key_pulse;
        input integer key_idx;
        input real    hold_ns;
        begin
            KEY[key_idx] = 1'b0;
            #(hold_ns);
            KEY[key_idx] = 1'b1;
            #1500.0;
        end
    endtask

    task latch_write_data;
        input [7:0] data_byte;
        begin
            SW[7:0] = data_byte;
            #1000.0;
            press_key_pulse(2, 2000.0);
        end
    endtask

    task trigger_go_and_wait;
        output reg timed_out;
        integer    poll_cyc;
        reg        saw_busy;
        reg        saw_cs_low;
        begin
            timed_out  = 1'b0;
            saw_busy   = 1'b0;
            saw_cs_low = 1'b0;

            KEY[1] = 1'b0;
            for (poll_cyc = 0; poll_cyc < 40; poll_cyc = poll_cyc + 1) begin
                #50.0;
                if ((LEDR[0] === 1'b0) && (LEDR[1] === 1'b0)) saw_busy   = 1'b1;
                if (GPIO[cs_idx] === 1'b0)                     saw_cs_low = 1'b1;
            end
            KEY[1] = 1'b1;

            // Wait up to 20 us for debounced release-triggered start if needed
            poll_cyc = 0;
            while ((!saw_busy || !saw_cs_low) && (poll_cyc < 400)) begin
                #50.0;
                if ((LEDR[0] === 1'b0) && (LEDR[1] === 1'b0)) saw_busy   = 1'b1;
                if (GPIO[cs_idx] === 1'b0)                     saw_cs_low = 1'b1;
                poll_cyc = poll_cyc + 1;
            end

            if (!saw_busy || !saw_cs_low) begin
                $display("[FAIL @ %0t] KEY[1] Go did not start SPI transaction (saw_busy=%b saw_cs_low=%b)",
                         $time, saw_busy, saw_cs_low);
                timed_out = 1'b1;
            end else begin
                // Wait up to 600 us for completion (covers 4 full retry attempts ~300 us)
                poll_cyc = 0;
                while ((!((LEDR[0] === 1'b1) || (LEDR[1] === 1'b1)) || (GPIO[cs_idx] !== 1'b1)) &&
                       (poll_cyc < 12000)) begin
                    #50.0;
                    poll_cyc = poll_cyc + 1;
                end
                if (!((LEDR[0] === 1'b1) || (LEDR[1] === 1'b1)) || (GPIO[cs_idx] !== 1'b1)) begin
                    timed_out = 1'b1;
                end
            end
            #200.0;
        end
    endtask

    task discover_gpio_mapping;
        integer     cyc;
        integer     b;
        reg [3:0]   prev_g;
        integer     rise_cnt [0:3];
        begin
            // Wait up to 50 us for Frame 1 CS_N falling edge
            cyc = 0;
            while ((GPIO[cs_idx] !== 1'b0) && (cyc < 2500)) begin
                @(posedge CLOCK_50);
                cyc = cyc + 1;
            end
            if (GPIO[cs_idx] !== 1'b0) begin
                $display("[FAIL @ %0t] GPIO[%0d] (cs_n) did not assert low after reset release!", $time, cs_idx);
                test_fail_cnt = test_fail_cnt + 1;
            end else begin
                for (b = 0; b < 4; b = b + 1) begin
                    rise_cnt[b] = 0;
                end
                prev_g = GPIO;
                // Sample Frame 1 until CS_N rises (with 100 us timeout)
                cyc = 0;
                while ((GPIO[cs_idx] === 1'b0) && (cyc < 5000)) begin
                    @(posedge CLOCK_50);
                    for (b = 0; b < 4; b = b + 1) begin
                        if ((b != cs_idx) && !prev_g[b] && GPIO[b]) begin
                            rise_cnt[b] = rise_cnt[b] + 1;
                        end
                    end
                    prev_g = GPIO;
                    cyc = cyc + 1;
                end

                // Find exact sclk_idx with 16 rising edges
                for (b = 0; b < 4; b = b + 1) begin
                    if ((b != cs_idx) && (rise_cnt[b] == 16)) begin
                        sclk_idx = b;
                    end
                end
            end
        end
    endtask

    task identify_mosi_miso_in_frame;
        input [3:0] expected_addr;
        integer     cyc;
        integer     b;
        reg [3:0]   prev_g;
        reg [15:0]  cap_bits [0:3];
        integer     sclk_edges;
        begin
            // Wait for next CS_N falling edge (Frame 1 of reboot or Frame 2 if ready)
            cyc = 0;
            while ((GPIO[cs_idx] !== 1'b0) && (cyc < 5000)) begin
                @(posedge CLOCK_50);
                cyc = cyc + 1;
            end
            for (b = 0; b < 4; b = b + 1) cap_bits[b] = 16'h0000;
            sclk_edges = 0;
            prev_g = GPIO;
            cyc = 0;
            while ((GPIO[cs_idx] === 1'b0) && (cyc < 5000)) begin
                @(posedge CLOCK_50);
                if (!prev_g[sclk_idx] && GPIO[sclk_idx]) begin
                    sclk_edges = sclk_edges + 1;
                    for (b = 0; b < 4; b = b + 1) begin
                        cap_bits[b] = {cap_bits[b][14:0], GPIO[b]};
                    end
                end
                prev_g = GPIO;
                cyc = cyc + 1;
            end
            for (b = 0; b < 4; b = b + 1) begin
                if ((b != cs_idx) && (b != sclk_idx)) begin
                    if ((cap_bits[b][15:11] === {expected_addr, 1'b1}) &&
                        (tb_calc_crc3_16(cap_bits[b]) === 3'b000)) begin
                        mosi_idx = b;
                    end else begin
                        miso_idx = b;
                    end
                end
            end
        end
    endtask

    task verify_hex5_to_2;
        input [255:0] label;
        input [6:0]   exp5;
        input [6:0]   exp4;
        input [6:0]   exp3;
        input [6:0]   exp2;
        begin
            if ((HEX5 === exp5) && (HEX4 === exp4) && (HEX3 === exp3) && (HEX2 === exp2)) begin
                $display("[PASS] %0s: HEX5..2 = '%s%s%s%s'",
                         label, seg_to_char(HEX5), seg_to_char(HEX4),
                         seg_to_char(HEX3), seg_to_char(HEX2));
                test_pass_cnt = test_pass_cnt + 1;
            end else begin
                $display("[FAIL] %0s: HEX5..2 = '%s%s%s%s' (%b_%b_%b_%b), exp '%s%s%s%s' (%b_%b_%b_%b)",
                         label,
                         seg_to_char(HEX5), seg_to_char(HEX4), seg_to_char(HEX3), seg_to_char(HEX2),
                         HEX5, HEX4, HEX3, HEX2,
                         seg_to_char(exp5), seg_to_char(exp4), seg_to_char(exp3), seg_to_char(exp2),
                         exp5, exp4, exp3, exp2);
                test_fail_cnt = test_fail_cnt + 1;
            end
        end
    endtask

    task verify_write_preview;
        input [255:0] label;
        input [3:0]   addr;
        input [7:0]   wdata;
        begin
            if (is_seg_W(HEX5) &&
                (HEX4 === hex_to_7seg(addr)) &&
                (HEX3 === hex_to_7seg(wdata[7:4])) &&
                (HEX2 === hex_to_7seg(wdata[3:0]))) begin
                $display("[PASS] %0s: Write Preview HEX5..2 = 'W%01h%02h' (HEX5=%b)",
                         label, addr, wdata, HEX5);
                test_pass_cnt = test_pass_cnt + 1;
            end else begin
                $display("[FAIL] %0s: Write Preview HEX5..2 = '%s%s%s%s' (%b_%b_%b_%b), exp 'W%01h%02h'",
                         label,
                         seg_to_char(HEX5), seg_to_char(HEX4), seg_to_char(HEX3), seg_to_char(HEX2),
                         HEX5, HEX4, HEX3, HEX2, addr, wdata);
                test_fail_cnt = test_fail_cnt + 1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    integer   idx;
    integer   sweep_errs;
    reg       timed_out;
    integer   wait_cyc;
    reg [7:0] pat_byte;
    reg       glitch_saw_cs_low;

    initial begin
        KEY               = 4'b1110; // Hold KEY[0] pressed (active-low reset) at power-on
        SW                = 10'b00_0000_0000;
        test_step         = 4'd0;
        cs_idx            = -1;
        sclk_idx          = -1;
        mosi_idx          = -1;
        miso_idx          = -1;
        test_pass_cnt     = 0;
        test_fail_cnt     = 0;
        proto_err_cnt     = 0;
        monitor_en        = 1'b0;
        audit_en          = 1'b0;
        audit_frames      = 0;
        audit_cur_edges   = 0;
        audit_period_errs = 0;
        audit_duty_errs   = 0;
        audit_idle_errs   = 0;

        $display("======================================================================");
        $display(" DE10-STANDARD SPI FPGA VERIFICATION SUITE");
        $display("======================================================================");

        // =====================================================================
        // TEST 1: Power-On / Reset (KEY[0] press & release) -> Auto-Boot 0xF->0x23
        // =====================================================================
        test_step = 4'd1;
        $display("\n--- Test 1: Power-On & KEY[0] Reset Auto-Boot (0xF -> 0x23) ---");
        #3000.0;

        // Identify idle-high cs_n bit inside GPIO[3:0]
        if ((GPIO === 4'b0001) || (GPIO === 4'b0010) || (GPIO === 4'b0100) || (GPIO === 4'b1000)) begin
            if (GPIO[0]) cs_idx = 0;
            else if (GPIO[1]) cs_idx = 1;
            else if (GPIO[2]) cs_idx = 2;
            else cs_idx = 3;
            $display("[PASS] Test 1 Reset Idle: GPIO[3:0]=%b -> cs_n=GPIO[%0d]", GPIO, cs_idx);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1 Reset Idle: GPIO[3:0]=%b (expected one-hot with cs_n=1)", GPIO);
            test_fail_cnt = test_fail_cnt + 1;
        end

        if ((LEDR[0] === 1'b0) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            $display("[PASS] Test 1 Reset LEDs cleared: valid=0, crc_err=0, retry_cnt=0");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1 Reset LEDs invalid: valid=%b crc_err=%b retries=%0d",
                     LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Release KEY[0] to launch auto-boot
        KEY[0] = 1'b1;
        if (cs_idx >= 0) begin
            discover_gpio_mapping();
        end

        wait_cyc = 0;
        while ((!((LEDR[0] === 1'b1) || (LEDR[1] === 1'b1))) && (wait_cyc < 10000)) begin
            #50.0;
            wait_cyc = wait_cyc + 1;
        end
        #200.0;

        if ((LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            $display("[PASS] Test 1A Power-On Auto-Boot LEDs: valid=1, crc_err=0, retries=0");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1A Power-On Auto-Boot LEDs: valid=%b crc_err=%b retries=%0d",
                     LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        verify_hex5_to_2("Test 1A Boot HEX5..2", SEG_d, hex_to_7seg(4'hF), hex_to_7seg(4'h2), hex_to_7seg(4'h3));

        if ((HEX1 === SEG_BLANK) && (HEX0 === SEG_BLANK)) begin
            $display("[PASS] Test 1A Unused HEX1:HEX0 blank (7'b1111111)");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1A Unused HEX1:HEX0 = %b_%b (expected 1111111_1111111)", HEX1, HEX0);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Active KEY[0] press & release after valid boot -> re-boot & discover mosi/miso
        KEY[0] = 1'b0;
        #3000.0;
        if ((LEDR[0] === 1'b0) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            $display("[PASS] Test 1B Active KEY[0] Press: cleared valid/crc_err/retries");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1B Active KEY[0] Press: LEDR did not clear (valid=%b err=%b retry=%0d)",
                     LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end
        KEY[0] = 1'b1;

        if ((cs_idx >= 0) && (sclk_idx >= 0)) begin
            identify_mosi_miso_in_frame(4'hF);
            $display("[INFO] GPIO[3:0] Auto-Map: cs_n=GPIO[%0d], sclk=GPIO[%0d], mosi=GPIO[%0d], miso=GPIO[%0d]",
                     cs_idx, sclk_idx, mosi_idx, miso_idx);
        end

        wait_cyc = 0;
        while ((!((LEDR[0] === 1'b1) || (LEDR[1] === 1'b1))) && (wait_cyc < 10000)) begin
            #50.0;
            wait_cyc = wait_cyc + 1;
        end
        #200.0;

        if ((LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            $display("[PASS] Test 1B KEY[0] Release Re-Boot LEDs: valid=1, crc_err=0, retries=0");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 1B KEY[0] Release Re-Boot LEDs: valid=%b crc_err=%b retries=%0d",
                     LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end
        verify_hex5_to_2("Test 1B Re-Boot HEX5..2", SEG_d, hex_to_7seg(4'hF), hex_to_7seg(4'h2), hex_to_7seg(4'h3));

        if ((cs_idx < 0) || (sclk_idx < 0) || (mosi_idx < 0) || (miso_idx < 0)) begin
            $display("[FAIL] Could not identify all 4 SPI pins on GPIO[3:0]: cs=%0d sclk=%0d mosi=%0d miso=%0d",
                     cs_idx, sclk_idx, mosi_idx, miso_idx);
            test_fail_cnt = test_fail_cnt + 1;
        end else begin
            monitor_en = 1'b1;
        end

        // =====================================================================
        // TEST 2: Manual Read of Default Addresses (0x0->0x10, 0x5->0x15, 0xE->0x1E)
        // =====================================================================
        test_step = 4'd2;
        $display("\n--- Test 2: Manual Read of Default Addresses + Live Preview ---");

        // 2A: Addr 0x0 -> 0x10
        SW[8]   = 1'b1;
        SW[3:0] = 4'h0;
        #2000.0;
        verify_hex5_to_2("Test 2A Live Preview (0x0)", SEG_r, hex_to_7seg(4'h0), SEG_BLANK, SEG_BLANK);
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            verify_hex5_to_2("Test 2A Read 0x0 -> 0x10", SEG_d, hex_to_7seg(4'h0), hex_to_7seg(4'h1), hex_to_7seg(4'h0));
        end else begin
            $display("[FAIL] Test 2A Read 0x0 failed: to=%b valid=%b err=%b retry=%0d",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2B: Addr 0x5 -> 0x15
        SW[8]   = 1'b1;
        SW[3:0] = 4'h5;
        #2000.0;
        verify_hex5_to_2("Test 2B Live Preview (0x5)", SEG_r, hex_to_7seg(4'h5), SEG_BLANK, SEG_BLANK);
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            verify_hex5_to_2("Test 2B Read 0x5 -> 0x15", SEG_d, hex_to_7seg(4'h5), hex_to_7seg(4'h1), hex_to_7seg(4'h5));
        end else begin
            $display("[FAIL] Test 2B Read 0x5 failed: to=%b valid=%b err=%b retry=%0d",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2C: Addr 0xE -> 0x1E
        SW[8]   = 1'b1;
        SW[3:0] = 4'hE;
        #2000.0;
        verify_hex5_to_2("Test 2C Live Preview (0xE)", SEG_r, hex_to_7seg(4'hE), SEG_BLANK, SEG_BLANK);
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            verify_hex5_to_2("Test 2C Read 0xE -> 0x1E", SEG_d, hex_to_7seg(4'hE), hex_to_7seg(4'h1), hex_to_7seg(4'hE));
        end else begin
            $display("[FAIL] Test 2C Read 0xE failed: to=%b valid=%b err=%b retry=%0d",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 3: Manual Write via KEY[2] Latch (0xA5 -> Addr 0x3)
        // =====================================================================
        test_step = 4'd3;
        $display("\n--- Test 3: Manual Write (KEY[2] Latch 0xA5 -> Addr 0x3) ---");

        latch_write_data(8'hA5);
        SW[8]   = 1'b0; // Write mode
        SW[3:0] = 4'h3;
        #2000.0;

        verify_write_preview("Test 3 Write Live Preview", 4'h3, 8'hA5);

        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            $display("[PASS] Test 3 Write Complete LEDs: valid=1, crc_err=0, retries=0");
            test_pass_cnt = test_pass_cnt + 1;
            verify_hex5_to_2("Test 3 Write HEX5..2", SEG_d, hex_to_7seg(4'h3), hex_to_7seg(4'hA), hex_to_7seg(4'h5));
        end else begin
            $display("[FAIL] Test 3 Write failed: to=%b valid=%b err=%b retry=%0d",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 4: Read Back 0x3 (-> 0xA5) + GPIO[3:0] SPI Bus Timing Audit
        // =====================================================================
        test_step = 4'd4;
        $display("\n--- Test 4: Read Back 0x3 (-> 0xA5) + GPIO[3:0] SPI Bus Audit ---");

        SW[8]   = 1'b1; // Read mode
        SW[3:0] = 4'h3;
        #2000.0;
        verify_hex5_to_2("Test 4 Read Live Preview (0x3)", SEG_r, hex_to_7seg(4'h3), SEG_BLANK, SEG_BLANK);

        if ((tb_spi_cs_n === 1'b1) && (tb_spi_sclk === 1'b0) &&
            (tb_spi_mosi === 1'b0) && (tb_spi_miso === 1'b0)) begin
            $display("[PASS] Test 4 Pre-Go SPI Idle: cs_n=1, sclk=0, mosi=0, miso=0");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 4 Pre-Go SPI Idle: cs_n=%b sclk=%b mosi=%b miso=%b",
                     tb_spi_cs_n, tb_spi_sclk, tb_spi_mosi, tb_spi_miso);
            test_fail_cnt = test_fail_cnt + 1;
        end

        audit_frames         = 0;
        audit_period_errs    = 0;
        audit_duty_errs      = 0;
        audit_idle_errs      = 0;
        audit_frame_edges[0] = 0;
        audit_frame_edges[1] = 0;
        audit_mosi_cap[0]    = 16'h0000;
        audit_mosi_cap[1]    = 16'h0000;
        audit_miso_cap[0]    = 16'h0000;
        audit_miso_cap[1]    = 16'h0000;
        audit_en             = 1'b1;
        trigger_go_and_wait(timed_out);
        audit_en          = 1'b0;

        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0)) begin
            verify_hex5_to_2("Test 4 Read-Back 0x3 -> 0xA5", SEG_d, hex_to_7seg(4'h3), hex_to_7seg(4'hA), hex_to_7seg(4'h5));
        end else begin
            $display("[FAIL] Test 4 Read-Back 0x3 failed: to=%b valid=%b err=%b retry=%0d",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        if ((audit_frames === 2) &&
            (audit_frame_edges[0] === 16) && (audit_frame_edges[1] === 16) &&
            (audit_period_errs === 0) && (audit_duty_errs === 0) && (audit_idle_errs === 0) &&
            (tb_spi_cs_n === 1'b1) && (tb_spi_sclk === 1'b0) &&
            (audit_mosi_cap[0][15:11] === {4'h3, 1'b1}) && (tb_calc_crc3_16(audit_mosi_cap[0]) === 3'b000) &&
            (audit_mosi_cap[1] === 16'hFFFF) &&
            (audit_miso_cap[1][15:3] === {4'h3, 1'b1, 8'hA5}) && (tb_calc_crc3_16(audit_miso_cap[1]) === 3'b000)) begin
            $display("[PASS] Test 4 GPIO[3:0] SPI Audit: 2 frames x 16 edges @ 500 kHz, Frame1=0x%04h, Frame2 MISO=0x%04h",
                     audit_mosi_cap[0], audit_miso_cap[1]);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 4 GPIO[3:0] Audit: frames=%0d edges=(%0d,%0d) per_err=%0d duty_err=%0d idle_err=%0d mosi=(0x%04h,0x%04h) miso1=0x%04h",
                     audit_frames, audit_frame_edges[0], audit_frame_edges[1],
                     audit_period_errs, audit_duty_errs, audit_idle_errs,
                     audit_mosi_cap[0], audit_mosi_cap[1], audit_miso_cap[1]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 5: Full 16-Address Write + Read-Back Sweep (0x0..0xF -> 0xC0+addr)
        // =====================================================================
        test_step = 4'd5;
        $display("\n--- Test 5: Full 16-Address Write + Read-Back Sweep (0x0..0xF) ---");
        sweep_errs = 0;

        for (idx = 0; idx < 16; idx = idx + 1) begin
            pat_byte = 8'hC0 + idx[7:0];

            // Write pat_byte to idx[3:0]
            latch_write_data(pat_byte);
            SW[8]   = 1'b0;
            SW[3:0] = idx[3:0];
            #1500.0;
            if (!is_seg_W(HEX5) || (HEX4 !== hex_to_7seg(idx[3:0])) ||
                (HEX3 !== hex_to_7seg(pat_byte[7:4])) || (HEX2 !== hex_to_7seg(pat_byte[3:0]))) begin
                $display("[FAIL] Test 5 Write Preview mismatch @ 0x%01h: HEX=%b_%b_%b_%b",
                         idx[3:0], HEX5, HEX4, HEX3, HEX2);
                sweep_errs = sweep_errs + 1;
            end
            trigger_go_and_wait(timed_out);
            if (timed_out || (LEDR[0] !== 1'b1) || (LEDR[1] !== 1'b0) || (LEDR[7:4] !== 4'd0) ||
                (HEX5 !== SEG_d) || (HEX4 !== hex_to_7seg(idx[3:0])) ||
                (HEX3 !== hex_to_7seg(pat_byte[7:4])) || (HEX2 !== hex_to_7seg(pat_byte[3:0]))) begin
                $display("[FAIL] Test 5 Write failed @ 0x%01h (data=0x%02h): to=%b valid=%b err=%b retry=%0d",
                         idx[3:0], pat_byte, timed_out, LEDR[0], LEDR[1], LEDR[7:4]);
                sweep_errs = sweep_errs + 1;
            end

            // Read back idx[3:0] and verify pat_byte
            SW[8]   = 1'b1;
            SW[3:0] = idx[3:0];
            #1500.0;
            if ((HEX5 !== SEG_r) || (HEX4 !== hex_to_7seg(idx[3:0])) ||
                (HEX3 !== SEG_BLANK) || (HEX2 !== SEG_BLANK)) begin
                $display("[FAIL] Test 5 Read Preview mismatch @ 0x%01h: HEX=%b_%b_%b_%b",
                         idx[3:0], HEX5, HEX4, HEX3, HEX2);
                sweep_errs = sweep_errs + 1;
            end
            trigger_go_and_wait(timed_out);
            if (timed_out || (LEDR[0] !== 1'b1) || (LEDR[1] !== 1'b0) || (LEDR[7:4] !== 4'd0) ||
                (HEX5 !== SEG_d) || (HEX4 !== hex_to_7seg(idx[3:0])) ||
                (HEX3 !== hex_to_7seg(pat_byte[7:4])) || (HEX2 !== hex_to_7seg(pat_byte[3:0]))) begin
                $display("[FAIL] Test 5 Read-Back failed @ 0x%01h (exp=0x%02h): to=%b valid=%b err=%b retry=%0d HEX=%b_%b_%b_%b",
                         idx[3:0], pat_byte, timed_out, LEDR[0], LEDR[1], LEDR[7:4], HEX5, HEX4, HEX3, HEX2);
                sweep_errs = sweep_errs + 1;
            end
        end

        if (sweep_errs == 0) begin
            $display("[PASS] Test 5 Full 16-Address Write + Read-Back Sweep (0x0..0xF -> 0xC0..0xCF)");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 5 Sweep had %0d error(s)", sweep_errs);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 6: Single-Shot Transient Fault Injection (KEY[3] Arm + KEY[1])
        // =====================================================================
        test_step = 4'd6;
        $display("\n--- Test 6: Single-Shot Transient Fault Injection (KEY[3] Arm) ---");

        // 6A: Armed Read of 0x5 (holds 0xC5)
        SW[8]   = 1'b1;
        SW[3:0] = 4'h5;
        #1500.0;
        press_key_pulse(3, 2000.0); // Arm single-shot fault
        trigger_go_and_wait(timed_out);

        if (!timed_out && (LEDR[7:4] === 4'd1) && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'h5)) &&
            (HEX3 === hex_to_7seg(4'hC)) && (HEX2 === hex_to_7seg(4'h5))) begin
            $display("[PASS] Test 6A Single-Shot Fault Read (0x5): retry_cnt=1, valid=1, crc_err=0, HEX='d5C5'");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 6A Single-Shot Fault Read: to=%b retry=%0d valid=%b err=%b HEX=%b_%b_%b_%b",
                     timed_out, LEDR[7:4], LEDR[0], LEDR[1], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 6B: Armed Write (0x5A -> 0xA) + Clean Read-Back verification
        latch_write_data(8'h5A);
        SW[8]   = 1'b0;
        SW[3:0] = 4'hA;
        #1500.0;
        press_key_pulse(3, 2000.0); // Arm single-shot fault
        trigger_go_and_wait(timed_out);

        if (!timed_out && (LEDR[7:4] === 4'd1) && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'hA)) &&
            (HEX3 === hex_to_7seg(4'h5)) && (HEX2 === hex_to_7seg(4'hA))) begin
            $display("[PASS] Test 6B Single-Shot Fault Write (0xA <= 0x5A): retry_cnt=1, valid=1, crc_err=0, HEX='dA5A'");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 6B Single-Shot Fault Write: to=%b retry=%0d valid=%b err=%b HEX=%b_%b_%b_%b",
                     timed_out, LEDR[7:4], LEDR[0], LEDR[1], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Clean read-back of 0xA to confirm auto-disarm & RAM update
        SW[8]   = 1'b1;
        SW[3:0] = 4'hA;
        #1500.0;
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[7:4] === 4'd0) && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'hA)) &&
            (HEX3 === hex_to_7seg(4'h5)) && (HEX2 === hex_to_7seg(4'hA))) begin
            $display("[PASS] Test 6C Auto-Disarm & RAM Verify (0xA): retries=0, data=0x5A");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 6C Auto-Disarm & RAM Verify: to=%b retry=%0d valid=%b err=%b HEX=%b_%b_%b_%b",
                     timed_out, LEDR[7:4], LEDR[0], LEDR[1], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 7: Continuous Fault Injection (SW[9]=1 + KEY[1]) & Recovery
        // =====================================================================
        test_step = 4'd7;
        $display("\n--- Test 7: Continuous Fault Injection (SW[9]=1) & Recovery ---");

        SW[9]   = 1'b1;
        SW[8]   = 1'b1;
        SW[3:0] = 4'h5;
        #1500.0;
        trigger_go_and_wait(timed_out);

        if (!timed_out && (LEDR[7:4] === 4'd3) && (LEDR[1] === 1'b1) && (LEDR[0] === 1'b0) &&
            (HEX5 === SEG_E)) begin
            $display("[PASS] Test 7A Continuous Fault (SW[9]=1): retry_cnt=3, crc_err=1, valid=0, HEX5='E'");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 7A Continuous Fault: to=%b retry=%0d crc_err=%b valid=%b HEX5=%b",
                     timed_out, LEDR[7:4], LEDR[1], LEDR[0], HEX5);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Clear SW[9]=0 and run a clean Read of 0x5 -> recovery
        SW[9]   = 1'b0;
        SW[8]   = 1'b1;
        SW[3:0] = 4'h5;
        #2000.0;
        trigger_go_and_wait(timed_out);

        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) && (LEDR[7:4] === 4'd0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'h5)) &&
            (HEX3 === hex_to_7seg(4'hC)) && (HEX2 === hex_to_7seg(4'h5))) begin
            $display("[PASS] Test 7B Recovery Clean Read (0x5): valid=1, crc_err=0, retries=0, HEX='d5C5'");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 7B Recovery Clean Read: to=%b valid=%b err=%b retry=%0d HEX=%b_%b_%b_%b",
                     timed_out, LEDR[0], LEDR[1], LEDR[7:4], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // =====================================================================
        // TEST 8: Edge Cases (0x00 @ 0x0, 0xFF @ 0xF, Sub-Debounce Glitch Reject)
        // =====================================================================
        test_step = 4'd8;
        $display("\n--- Test 8: Boundary Values (0x00, 0xFF) & Glitch Rejection ---");

        // 8A: Write & Read-Back 8'h00 at 4'h0 (tests 16'h0000 CRC=0 trap safety)
        latch_write_data(8'h00);
        SW[8]   = 1'b0;
        SW[3:0] = 4'h0;
        #1500.0;
        trigger_go_and_wait(timed_out);
        SW[8]   = 1'b1;
        SW[3:0] = 4'h0;
        #1500.0;
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'h0)) &&
            (HEX3 === hex_to_7seg(4'h0)) && (HEX2 === hex_to_7seg(4'h0))) begin
            $display("[PASS] Test 8A Boundary 0x00 @ 0x0 Write + Read-Back");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 8A Boundary 0x00 @ 0x0: to=%b valid=%b err=%b HEX=%b_%b_%b_%b",
                     timed_out, LEDR[0], LEDR[1], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 8B: Write & Read-Back 8'hFF at 4'hF
        latch_write_data(8'hFF);
        SW[8]   = 1'b0;
        SW[3:0] = 4'hF;
        #1500.0;
        trigger_go_and_wait(timed_out);
        SW[8]   = 1'b1;
        SW[3:0] = 4'hF;
        #1500.0;
        trigger_go_and_wait(timed_out);
        if (!timed_out && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0) &&
            (HEX5 === SEG_d) && (HEX4 === hex_to_7seg(4'hF)) &&
            (HEX3 === hex_to_7seg(4'hF)) && (HEX2 === hex_to_7seg(4'hF))) begin
            $display("[PASS] Test 8B Boundary 0xFF @ 0xF Write + Read-Back");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 8B Boundary 0xFF @ 0xF: to=%b valid=%b err=%b HEX=%b_%b_%b_%b",
                     timed_out, LEDR[0], LEDR[1], HEX5, HEX4, HEX3, HEX2);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 8C: Sub-debounce 40 ns glitch pulse on KEY[1] must NOT trigger SPI
        glitch_saw_cs_low = 1'b0;
        KEY[1] = 1'b0;
        #40.0;
        KEY[1] = 1'b1;
        for (wait_cyc = 0; wait_cyc < 200; wait_cyc = wait_cyc + 1) begin
            #25.0;
            if (tb_spi_cs_n !== 1'b1) glitch_saw_cs_low = 1'b1;
        end
        if (!glitch_saw_cs_low && (LEDR[0] === 1'b1) && (LEDR[1] === 1'b0)) begin
            $display("[PASS] Test 8C Debounce Glitch Rejection (40 ns KEY[1] pulse ignored)");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] Test 8C Debounce Glitch Rejection: saw_cs_low=%b valid=%b err=%b",
                     glitch_saw_cs_low, LEDR[0], LEDR[1]);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // Final Summary Report
        // ---------------------------------------------------------------------
        $display("\n======================================================================");
        $display(" VERIFICATION SUMMARY");
        $display("   Checks Passed           : %0d", test_pass_cnt);
        $display("   Checks Failed           : %0d", test_fail_cnt);
        $display("   Protocol Monitor Errors : %0d", proto_err_cnt);
        if ((test_fail_cnt == 0) && (proto_err_cnt == 0)) begin
            $display("   STATUS                  : ALL TESTS PASSED");
            $display("======================================================================");
        end else begin
            $display("   STATUS                  : VERIFICATION FAILED");
            $display("======================================================================");
            $fatal(1, "DE10 SPI verification failed (%0d functional failures, %0d protocol errors)",
                   test_fail_cnt, proto_err_cnt);
        end

        $finish;
    end

endmodule
