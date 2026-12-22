// =============================================================================
// Testbench   : tb_spi_trim_top
// Description : Self-checking verification suite for spi_trim_master paired
//               with spi_rom_model.
//
// Coverage    :
//   1. PVT Frequency Corner x Data Matrix:
//      clk in {7.2 MHz (-40%), 12.0 MHz (nom), 16.8 MHz (+40%)} vs 1.0 MHz rom_clk
//      ROM[4'b1111] in {8'h00, 8'hFF, 8'hA5, 8'h5A}
//   2. Fault Injection & Recovery:
//      - Transient single-bit flips (DATA field, CRC field)
//      - Multi-attempt transient failures (2 and 3 consecutive fails -> pass)
//      - Valid-CRC address echo spoofing (4'b1110) & R/W echo spoofing (1'b0)
//      - Persistent corruption across all retries -> crc_err==1, trim_valid==0
//   3. Asynchronous Reset & Re-boot Stress:
//      - Reset recovery from crc_err state
//      - Mid-Frame-1 and mid-WAIT_PROC asynchronous reset
//      - Post-valid reboot with updated ROM trim value
//   4. Continuous Automated Protocol Timing Assertions:
//      - sclk == 0 whenever cs_n == 1
//      - sclk 50% duty cycle (12 clk low / 12 clk high = 24 clk period)
//      - Exactly 16 sclk rising edges per cs_n active frame
//      - t_CSS >= 12 clk cycles, t_CSH >= 12 clk cycles
//      - WAIT_PROC == 72 clk cycles between Frame 1 and Frame 2
//      - Frame 1 MOSI command == 16'hF807 ({4'b1111, 1'b1, 8'h00, 3'b111})
//      - Mutual exclusion: !(trim_valid && crc_err)
// =============================================================================
`timescale 1ns/1ps

module tb_spi_trim_top;

    // -------------------------------------------------------------------------
    // Clocks, Reset & DUT Interconnect
    // -------------------------------------------------------------------------
    reg        clk;
    reg        rom_clk;
    reg        rst_n;
    real       clk_half_period_ns;
    real       rom_half_period_ns;

    wire       sclk;
    wire       cs_n;
    wire       mosi;
    wire       rom_miso;
    wire       master_miso;
    wire [7:0] trim_reg;
    wire       trim_valid;
    wire       crc_err;

    // -------------------------------------------------------------------------
    // Testbench Fault-Injection Controls (Zero multi-driver contention)
    // -------------------------------------------------------------------------
    reg        fault_xor_mask;      // 1 = invert MISO bit
    reg        fault_mosi_xor_mask; // 1 = invert MOSI bit (to ROM)
    reg        fault_override_en;   // 1 = force MISO to fault_override_bit
    reg        fault_override_bit;

    wire       rom_mosi    = mosi ^ fault_mosi_xor_mask;
    assign     master_miso = fault_override_en ? fault_override_bit : (rom_miso ^ fault_xor_mask);

    // -------------------------------------------------------------------------
    // DUT Instantiations
    // -------------------------------------------------------------------------
    spi_trim_master #(
        .TRIM_ADDR        (4'b1111),
        .MAX_RETRIES      (4'd3),
        .CSS_CYCLES       (7'd12),
        .CSH_CYCLES       (7'd12),
        .WAIT_PROC_CYCLES (7'd72)
    ) u_master (
        .clk        (clk),
        .rst_n      (rst_n),
        .miso       (master_miso),
        .sclk       (sclk),
        .cs_n       (cs_n),
        .mosi       (mosi),
        .trim_reg   (trim_reg),
        .trim_valid (trim_valid),
        .crc_err    (crc_err)
    );

    spi_rom_model #(
        .INIT_TRIM (8'hA5)
    ) u_rom (
        .rom_clk (rom_clk),
        .rst_n   (rst_n),
        .sclk    (sclk),
        .cs_n    (cs_n),
        .mosi    (rom_mosi),
        .miso    (rom_miso)
    );

    // -------------------------------------------------------------------------
    // Secondary Parameterized + Delayed-IO Instance Pair (TRIM_ADDR=4'h5, MAX_RETRIES=1)
    // Models realistic PCB/IO transport delays (10 ns on SCLK/CS_N/MOSI, 15 ns on MISO)
    // -------------------------------------------------------------------------
    reg        alt_rst_n;
    reg        alt_fault_en;
    wire       sclk_alt;
    wire       cs_n_alt;
    wire       mosi_alt;
    wire       rom_miso_alt;
    wire #10.0 sclk_alt_dly = sclk_alt;
    wire #10.0 cs_n_alt_dly = cs_n_alt;
    wire #10.0 mosi_alt_dly = mosi_alt;
    wire #15.0 miso_alt_dly = rom_miso_alt ^ alt_fault_en;
    wire [7:0] trim_reg_alt;
    wire       trim_valid_alt;
    wire       crc_err_alt;

    spi_trim_master #(
        .TRIM_ADDR        (4'h5),
        .MAX_RETRIES      (4'd1),
        .CSS_CYCLES       (7'd12),
        .CSH_CYCLES       (7'd12),
        .WAIT_PROC_CYCLES (7'd72)
    ) u_master_alt (
        .clk        (clk),
        .rst_n      (alt_rst_n),
        .miso       (miso_alt_dly),
        .sclk       (sclk_alt),
        .cs_n       (cs_n_alt),
        .mosi       (mosi_alt),
        .trim_reg   (trim_reg_alt),
        .trim_valid (trim_valid_alt),
        .crc_err    (crc_err_alt)
    );

    spi_rom_model #(
        .INIT_TRIM (8'hA5)
    ) u_rom_alt (
        .rom_clk (rom_clk),
        .rst_n   (alt_rst_n),
        .sclk    (sclk_alt_dly),
        .cs_n    (cs_n_alt_dly),
        .mosi    (mosi_alt_dly),
        .miso    (rom_miso_alt)
    );

    // -------------------------------------------------------------------------
    // Third Boundary Instance Pair (TRIM_ADDR=4'h0, MAX_RETRIES=0, Min CSS/CSH=1)
    // Verifies zero-retry boundary and minimum CSS/CSH/WAIT_PROC overrides.
    // -------------------------------------------------------------------------
    reg        zero_rst_n;
    reg        zero_fault_en;
    reg        zero_mosi_fault_en;
    wire       sclk_zero;
    wire       cs_n_zero;
    wire       mosi_zero;
    wire       rom_mosi_zero = mosi_zero ^ zero_mosi_fault_en;
    wire       rom_miso_zero;
    wire       miso_zero = rom_miso_zero ^ zero_fault_en;
    wire [7:0] trim_reg_zero;
    wire       trim_valid_zero;
    wire       crc_err_zero;

    spi_trim_master #(
        .TRIM_ADDR        (4'h0),
        .MAX_RETRIES      (4'd0),
        .CSS_CYCLES       (7'd1),
        .CSH_CYCLES       (7'd1),
        .WAIT_PROC_CYCLES (7'd60)
    ) u_master_zero (
        .clk        (clk),
        .rst_n      (zero_rst_n),
        .miso       (miso_zero),
        .sclk       (sclk_zero),
        .cs_n       (cs_n_zero),
        .mosi       (mosi_zero),
        .trim_reg   (trim_reg_zero),
        .trim_valid (trim_valid_zero),
        .crc_err    (crc_err_zero)
    );

    spi_rom_model #(
        .INIT_TRIM (8'hA5)
    ) u_rom_zero (
        .rom_clk (rom_clk),
        .rst_n   (zero_rst_n),
        .sclk    (sclk_zero),
        .cs_n    (cs_n_zero),
        .mosi    (rom_mosi_zero),
        .miso    (rom_miso_zero)
    );

    // -------------------------------------------------------------------------
    // Fourth Standalone Submodule Unit Bench:
    //   - u_mh_unit     : spi_master_handler (CSS=2, CSH=2)
    //   - u_mh_clamp    : spi_master_handler (CSS=0, CSH=0 -> 1-clk clamp check)
    //   - u_rom_default : spi_rom_model with DEFAULT INIT_TRIM (8'h23)
    // -------------------------------------------------------------------------
    reg         unit_rst_n;
    reg         unit_start;
    reg         unit_rx_mode;
    reg  [15:0] unit_tx_data;
    wire        unit_done;
    wire [15:0] unit_rx_data;
    wire [2:0]  unit_rx_crc;
    wire        unit_sclk;
    wire        unit_cs_n;
    wire        unit_mosi;
    wire        unit_miso;

    reg         bb_sel; // 0: u_mh_unit drives u_rom_default, 1: manual bit-bang drives u_rom_default
    reg         bb_sclk;
    reg         bb_cs_n;
    reg         bb_mosi;
    wire        rom_def_sclk = bb_sel ? bb_sclk : unit_sclk;
    wire        rom_def_cs_n = bb_sel ? bb_cs_n : unit_cs_n;
    wire        rom_def_mosi = bb_sel ? bb_mosi : unit_mosi;

    spi_master_handler #(
        .CSS_CYCLES (7'd2),
        .CSH_CYCLES (7'd2)
    ) u_mh_unit (
        .clk     (clk),
        .rst_n   (unit_rst_n),
        .start   (unit_start),
        .rx_mode (unit_rx_mode),
        .tx_data (unit_tx_data),
        .done    (unit_done),
        .rx_data (unit_rx_data),
        .rx_crc  (unit_rx_crc),
        .miso    (unit_miso),
        .sclk    (unit_sclk),
        .cs_n    (unit_cs_n),
        .mosi    (unit_mosi)
    );

    spi_rom_model u_rom_default (
        .rom_clk (rom_clk),
        .rst_n   (unit_rst_n),
        .sclk    (rom_def_sclk),
        .cs_n    (rom_def_cs_n),
        .mosi    (rom_def_mosi),
        .miso    (unit_miso)
    );

    reg         clamp_rst_n;
    reg         clamp_start;
    wire        clamp_done;
    wire [15:0] clamp_rx_data;
    wire [2:0]  clamp_rx_crc;
    wire        clamp_sclk;
    wire        clamp_cs_n;
    wire        clamp_mosi;

    spi_master_handler #(
        .CSS_CYCLES (7'd0),
        .CSH_CYCLES (7'd0)
    ) u_mh_clamp (
        .clk     (clk),
        .rst_n   (clamp_rst_n),
        .start   (clamp_start),
        .rx_mode (1'b0),
        .tx_data (16'hA55A),
        .done    (clamp_done),
        .rx_data (clamp_rx_data),
        .rx_crc  (clamp_rx_crc),
        .miso    (1'b0),
        .sclk    (clamp_sclk),
        .cs_n    (clamp_cs_n),
        .mosi    (clamp_mosi)
    );

    // -------------------------------------------------------------------------
    // Clock Generators
    //   rom_clk : Nominal 1.0 MHz (1000 ns period -> 500 ns half period)
    //   clk     : Programmable PVT corner frequency (7.2 / 12.0 / 16.8 MHz)
    // -------------------------------------------------------------------------
    initial begin
        clk_half_period_ns = 41.667; // Default 12.0 MHz nominal
        clk = 1'b0;
        forever #(clk_half_period_ns) clk = ~clk;
    end

    initial begin
        rom_half_period_ns = 500.0; // Default 1.0 MHz
        rom_clk = 1'b0;
        forever #(rom_half_period_ns) rom_clk = ~rom_clk;
    end

    // -------------------------------------------------------------------------
    // VCD Waveform Dump
    // -------------------------------------------------------------------------
    initial begin
        $dumpfile("sim/tb_spi_trim_top.vcd");
        $dumpvars(0, tb_spi_trim_top);
    end

    // -------------------------------------------------------------------------
    // Testbench Scoreboard & Protocol Monitor State
    // -------------------------------------------------------------------------
    integer test_pass_cnt;
    integer test_fail_cnt;
    integer proto_err_cnt;

    reg     monitor_en;
    reg     prev_cs_n;
    reg     prev_sclk;
    reg     expect_frame2;
    reg     seen_first_sclk_rise;
    integer clk_since_cs_fall;
    integer clk_since_sclk_fall;
    integer clk_wait_proc;
    integer sclk_high_clks;
    integer sclk_low_clks;
    integer sclk_edges_in_frame;
    reg [15:0] cap_mosi_frame;
    integer frame2_count;
    reg     miso_pre_rise;
    reg     mosi_pre_rise;

    // -------------------------------------------------------------------------
    // Helper Function: Compute CRC-3 over 13 payload bits
    // -------------------------------------------------------------------------
    function [2:0] tb_calc_crc3_13;
        input [12:0] payload;
        integer      idx;
        reg   [2:0]  c;
        reg          fb;
        begin
            c = 3'b000;
            for (idx = 12; idx >= 0; idx = idx - 1) begin
                fb = c[2] ^ payload[idx];
                c  = {c[1], c[0] ^ fb, fb};
            end
            tb_calc_crc3_13 = c;
        end
    endfunction

    // -------------------------------------------------------------------------
    // SPI Mode 0 Edge Stability Monitor (Zero glitch at posedge sclk)
    // -------------------------------------------------------------------------
    always @(posedge sclk) begin
        if (monitor_en && rst_n && !cs_n) begin
            #0.001; // 1 ps after NBA settles at posedge sclk
            if (monitor_en && rst_n && !cs_n && sclk) begin
                if (rom_miso !== miso_pre_rise) begin
                    $display("[PROTO ERROR @ %0t] SPI Mode 0 hold violation: rom_miso changed at posedge sclk (%b -> %b)!",
                             $time, miso_pre_rise, rom_miso);
                    proto_err_cnt = proto_err_cnt + 1;
                end
                if (mosi !== mosi_pre_rise) begin
                    $display("[PROTO ERROR @ %0t] SPI Mode 0 hold violation: mosi changed at posedge sclk (%b -> %b)!",
                             $time, mosi_pre_rise, mosi);
                    proto_err_cnt = proto_err_cnt + 1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Automated Protocol & Timing Assertion Monitor (Clocked on posedge clk)
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_cs_n            <= 1'b1;
            prev_sclk            <= 1'b0;
            expect_frame2        <= 1'b0;
            seen_first_sclk_rise <= 1'b0;
            clk_since_cs_fall    <= 0;
            clk_since_sclk_fall  <= 0;
            clk_wait_proc        <= 0;
            sclk_high_clks       <= 0;
            sclk_low_clks        <= 0;
            sclk_edges_in_frame  <= 0;
            cap_mosi_frame       <= 16'h0000;
            frame2_count         <= 0;
            miso_pre_rise        <= 1'b0;
            mosi_pre_rise        <= 1'b0;
        end else if (monitor_en) begin
            // 1. Mutual exclusion of trim_valid and crc_err
            if (trim_valid && crc_err) begin
                $display("[PROTO ERROR @ %0t] trim_valid and crc_err both asserted!", $time);
                proto_err_cnt = proto_err_cnt + 1;
            end

            // 1B. Internal modular handshake invariants (u_fsm <-> u_spi_handler)
            if (u_master.spi_start && (u_master.u_spi_handler.spi_state !== 2'd0)) begin
                $display("[PROTO ERROR @ %0t] spi_start asserted while u_spi_handler not SPI_IDLE (spi_state=%0d)!",
                         $time, u_master.u_spi_handler.spi_state);
                proto_err_cnt = proto_err_cnt + 1;
            end
            if (u_master.spi_done && (u_master.u_fsm.state !== 3'd1) && (u_master.u_fsm.state !== 3'd3)) begin
                $display("[PROTO ERROR @ %0t] spi_done asserted outside ST_TX_CMD/ST_RX_RSP (state=%0d)!",
                         $time, u_master.u_fsm.state);
                proto_err_cnt = proto_err_cnt + 1;
            end

            // 2. SCLK and ROM MISO must remain 0 while CS_N is high
            if (cs_n && sclk) begin
                $display("[PROTO ERROR @ %0t] SCLK toggled high while CS_N=1!", $time);
                proto_err_cnt = proto_err_cnt + 1;
            end
            if (cs_n && (rom_miso !== 1'b0)) begin
                $display("[PROTO ERROR @ %0t] rom_miso=%b while CS_N=1 (expected 0)!", $time, rom_miso);
                proto_err_cnt = proto_err_cnt + 1;
            end

            // Track pre-rise bus levels while SCLK is low
            if (!cs_n && !sclk) begin
                miso_pre_rise <= rom_miso;
                mosi_pre_rise <= mosi;
            end

            // Verify MISO and MOSI remain stable throughout SCLK high phase
            if (!cs_n && prev_sclk && sclk) begin
                if (rom_miso !== miso_pre_rise) begin
                    $display("[PROTO ERROR @ %0t] SPI Mode 0 violation: rom_miso unstable while SCLK=1 (%b vs %b)!",
                             $time, rom_miso, miso_pre_rise);
                    proto_err_cnt = proto_err_cnt + 1;
                end
                if (mosi !== mosi_pre_rise) begin
                    $display("[PROTO ERROR @ %0t] SPI Mode 0 violation: mosi unstable while SCLK=1 (%b vs %b)!",
                             $time, mosi, mosi_pre_rise);
                    proto_err_cnt = proto_err_cnt + 1;
                end
            end

            // 3. Track CS_N falling edge (Start of Frame 1 or Frame 2)
            if (prev_cs_n && !cs_n) begin
                clk_since_cs_fall    <= 1;
                seen_first_sclk_rise <= 1'b0;
                sclk_edges_in_frame  <= 0;
                sclk_high_clks       <= 0;
                sclk_low_clks        <= 0;
                cap_mosi_frame       <= 16'h0000;

                // Check WAIT_PROC duration when entering Frame 2
                if (expect_frame2) begin
                    if (clk_wait_proc !== 72) begin
                        $display("[PROTO ERROR @ %0t] WAIT_PROC=%0d clk cycles (expected 72)!",
                                 $time, clk_wait_proc);
                        proto_err_cnt = proto_err_cnt + 1;
                    end
                end
            end else if (!cs_n) begin
                clk_since_cs_fall <= clk_since_cs_fall + 1;
            end

            // 4. Track WAIT_PROC cycles when CS_N=1 between Frame 1 and Frame 2
            if (cs_n && expect_frame2) begin
                clk_wait_proc <= clk_wait_proc + 1;
            end else begin
                clk_wait_proc <= 0;
            end

            // 5. Measure SCLK pulse widths and edges inside CS_N=0
            if (!cs_n) begin
                if (!prev_sclk && sclk) begin
                    // Rising edge of SCLK
                    sclk_edges_in_frame <= sclk_edges_in_frame + 1;
                    cap_mosi_frame      <= {cap_mosi_frame[14:0], mosi};
                    sclk_high_clks      <= 1;

                    if (!seen_first_sclk_rise) begin
                        seen_first_sclk_rise <= 1'b1;
                        if (clk_since_cs_fall < 12) begin
                            $display("[PROTO ERROR @ %0t] t_CSS=%0d clk cycles (< 12 min)!",
                                     $time, clk_since_cs_fall);
                            proto_err_cnt = proto_err_cnt + 1;
                        end
                    end else begin
                        if (sclk_low_clks !== 12) begin
                            $display("[PROTO ERROR @ %0t] SCLK low width=%0d clk cycles (expected 12)!",
                                     $time, sclk_low_clks);
                            proto_err_cnt = proto_err_cnt + 1;
                        end
                    end
                    sclk_low_clks <= 0;
                end else if (prev_sclk && !sclk) begin
                    // Falling edge of SCLK
                    if (sclk_high_clks !== 12) begin
                        $display("[PROTO ERROR @ %0t] SCLK high width=%0d clk cycles (expected 12)!",
                                 $time, sclk_high_clks);
                        proto_err_cnt = proto_err_cnt + 1;
                    end
                    sclk_high_clks      <= 0;
                    sclk_low_clks       <= 1;
                    clk_since_sclk_fall <= 1;
                end else if (sclk) begin
                    sclk_high_clks <= sclk_high_clks + 1;
                end else begin
                    sclk_low_clks <= sclk_low_clks + 1;
                    if (seen_first_sclk_rise) begin
                        clk_since_sclk_fall <= clk_since_sclk_fall + 1;
                    end
                end
            end

            // 6. Track CS_N rising edge (End of Frame 1 or Frame 2)
            if (!prev_cs_n && cs_n) begin
                if (sclk_edges_in_frame !== 16) begin
                    $display("[PROTO ERROR @ %0t] SCLK edges in frame=%0d (expected 16)!",
                             $time, sclk_edges_in_frame);
                    proto_err_cnt = proto_err_cnt + 1;
                end
                if (clk_since_sclk_fall < 12) begin
                    $display("[PROTO ERROR @ %0t] t_CSH=%0d clk cycles (< 12 min)!",
                             $time, clk_since_sclk_fall);
                    proto_err_cnt = proto_err_cnt + 1;
                end

                if (!expect_frame2) begin
                    // Completed Frame 1 -> Verify transmitted Read command 16'hF807
                    if (cap_mosi_frame !== 16'hF807) begin
                        $display("[PROTO ERROR @ %0t] Frame 1 MOSI=0x%04h (expected 0xF807)!",
                                 $time, cap_mosi_frame);
                        proto_err_cnt = proto_err_cnt + 1;
                    end
                    expect_frame2 <= 1'b1;
                    clk_wait_proc <= 1;
                end else begin
                    // Completed Frame 2 -> Verify dummy MOSI=16'hFFFF (prevents 16'h0000 CRC=0 trap)
                    if (cap_mosi_frame !== 16'hFFFF) begin
                        $display("[PROTO ERROR @ %0t] Frame 2 MOSI=0x%04h (expected 0xFFFF)!",
                                 $time, cap_mosi_frame);
                        proto_err_cnt = proto_err_cnt + 1;
                    end
                    expect_frame2 <= 1'b0;
                    frame2_count  <= frame2_count + 1;
                end
            end

            prev_cs_n <= cs_n;
            prev_sclk <= sclk;
        end else begin
            prev_cs_n            <= cs_n;
            prev_sclk            <= sclk;
            expect_frame2        <= 1'b0;
            seen_first_sclk_rise <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // Task: Set PVT Corner Frequency & Reset System with Optional Phase Delay
    // -------------------------------------------------------------------------
    task apply_corner_and_reset;
        input real      freq_mhz;
        input [7:0]     trim_val;
        input real      phase_offset_ns;
        begin
            monitor_en          = 1'b0;
            fault_xor_mask      = 1'b0;
            fault_mosi_xor_mask = 1'b0;
            fault_override_en   = 1'b0;
            fault_override_bit  = 1'b0;
            rst_n               = 1'b0;

            clk_half_period_ns = 500.0 / freq_mhz;
            u_rom.u_rom.rom_mem[4'b1111] = trim_val;

            // Hold reset across multiple rom_clk and clk cycles
            #2500.0;
            if (phase_offset_ns > 0.0) begin
                #(phase_offset_ns);
            end

            // Verify asynchronous reset state immediately before release
            if ((cs_n !== 1'b1) || (sclk !== 1'b0) ||
                (trim_valid !== 1'b0) || (crc_err !== 1'b0) ||
                (trim_reg !== 8'h00)) begin
                $display("[FAIL @ %0t] Reset outputs invalid: cs_n=%b sclk=%b valid=%b err=%b reg=0x%02h",
                         $time, cs_n, sclk, trim_valid, crc_err, trim_reg);
                test_fail_cnt = test_fail_cnt + 1;
            end

            monitor_en = 1'b1;
            @(negedge clk);
            rst_n = 1'b1;
        end
    endtask

    // -------------------------------------------------------------------------
    // Task: Wait for Boot Completion (trim_valid or crc_err) with Timeout
    // -------------------------------------------------------------------------
    task wait_for_completion;
        input integer max_clk_cycles;
        output reg    timed_out;
        integer       cyc;
        begin
            timed_out = 1'b0;
            cyc = 0;
            while (!trim_valid && !crc_err && (cyc < max_clk_cycles)) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!trim_valid && !crc_err) begin
                timed_out = 1'b1;
            end
            // Wait 20 extra cycles to verify idle bus parking & latched stability
            repeat (20) @(posedge clk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Task: Run Clean Corner + Data Test
    // -------------------------------------------------------------------------
    task run_clean_boot_test;
        input real      freq_mhz;
        input [7:0]     trim_val;
        input real      phase_offset_ns;
        reg             timed_out;
        integer         err_before;
        begin
            err_before = proto_err_cnt;
            apply_corner_and_reset(freq_mhz, trim_val, phase_offset_ns);
            wait_for_completion(2000, timed_out);

            if (timed_out) begin
                $display("[FAIL] Clean Boot (%.1f MHz, trim=0x%02h): TIMEOUT!", freq_mhz, trim_val);
                test_fail_cnt = test_fail_cnt + 1;
            end else if ((trim_valid !== 1'b1) || (crc_err !== 1'b0) ||
                         (trim_reg !== trim_val) || (u_master.u_fsm.retry_cnt !== 4'd0) ||
                         (cs_n !== 1'b1) || (sclk !== 1'b0) ||
                         (proto_err_cnt !== err_before)) begin
                $display("[FAIL] Clean Boot (%.1f MHz, trim=0x%02h): valid=%b err=%b reg=0x%02h retries=%0d proto_errs=%0d",
                         freq_mhz, trim_val, trim_valid, crc_err, trim_reg,
                         u_master.u_fsm.retry_cnt, proto_err_cnt - err_before);
                test_fail_cnt = test_fail_cnt + 1;
            end else begin
                $display("[PASS] Clean Boot (%.1f MHz, trim=0x%02h, phase=%.0fns): trim_reg=0x%02h, retries=%0d",
                         freq_mhz, trim_val, phase_offset_ns, trim_reg, u_master.u_fsm.retry_cnt);
                test_pass_cnt = test_pass_cnt + 1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Task: Corrupt 1 Specific Bit During Next Frame 2 (MSB=15 down to LSB=0)
    // -------------------------------------------------------------------------
    task inject_single_bit_flip_in_frame2;
        input integer target_bit_msb; // 15 = first MISO bit, 0 = last MISO bit
        integer       bit_idx;
        begin
            // Wait until Frame 1 finishes and master enters ST_WAIT_PROC
            wait (u_master.u_fsm.state == 3'd2); // ST_WAIT_PROC
            // Wait until Frame 2 CS_N asserts low (ST_RX_RSP + SPI_CSS)
            wait ((u_master.u_fsm.state == 3'd3) && (u_master.u_spi_handler.spi_state == 2'd1));

            // Advance through bits 15 down to target_bit_msb
            for (bit_idx = 15; bit_idx >= target_bit_msb; bit_idx = bit_idx - 1) begin
                if (bit_idx == target_bit_msb) begin
                    // Assert XOR bit flip before the rising SCLK sample edge
                    @(negedge clk);
                    fault_xor_mask = 1'b1;
                    @(posedge sclk);
                    @(posedge clk);
                    fault_xor_mask = 1'b0;
                end else begin
                    @(posedge sclk);
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Task: Corrupt 1 Specific Bit During Next Frame 1 MOSI (MSB=15 down to LSB=0)
    // -------------------------------------------------------------------------
    task inject_single_bit_flip_in_frame1_mosi;
        input integer target_bit_msb;
        integer       bit_idx;
        begin
            wait ((u_master.u_fsm.state == 3'd1) && (u_master.u_spi_handler.spi_state == 2'd1)); // ST_TX_CMD + SPI_CSS
            for (bit_idx = 15; bit_idx >= target_bit_msb; bit_idx = bit_idx - 1) begin
                if (bit_idx == target_bit_msb) begin
                    @(negedge clk);
                    fault_mosi_xor_mask = 1'b1;
                    @(posedge sclk);
                    @(posedge clk);
                    fault_mosi_xor_mask = 1'b0;
                end else begin
                    @(posedge sclk);
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Task: Spoof a Complete Valid-CRC Frame on MISO During Next Frame 2
    // -------------------------------------------------------------------------
    task inject_spoofed_frame2;
        input [15:0] spoof_frame;
        integer      bit_idx;
        begin
            wait (u_master.u_fsm.state == 3'd2); // ST_WAIT_PROC
            wait ((u_master.u_fsm.state == 3'd3) && (u_master.u_spi_handler.spi_state == 2'd1)); // ST_RX_RSP + SPI_CSS

            fault_override_en = 1'b1;
            for (bit_idx = 15; bit_idx >= 0; bit_idx = bit_idx - 1) begin
                fault_override_bit = spoof_frame[bit_idx];
                @(posedge sclk);
                // Hold until falling edge before updating next bit
                if (bit_idx > 0) begin
                    @(negedge sclk);
                end
            end
            @(negedge sclk);
            fault_override_en  = 1'b0;
            fault_override_bit = 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    integer       c_idx, d_idx;
    integer       alt_cyc;
    integer       zero_cyc;
    integer       lat_cyc;
    integer       addr_idx;
    integer       bit_k;
    integer       clamp_cyc;
    integer       done_hi_cnt;
    integer       sweep_errs;
    real          corners [0:2];
    reg [7:0]     data_vals [0:3];
    reg           timed_out;
    reg [15:0]    spoof_pkt;
    reg [12:0]    spoof_payload;
    reg [15:0]    unit_cmd;
    reg [12:0]    unit_payload;
    reg [15:0]    cap_unit_tx;
    reg [15:0]    prev_rom_rsp;
    reg           prev_rom_tog;
    reg [4:0]     cap_bit_cnt_pre_cs;
    reg [7:0]     exp_rom_byte;

    initial begin
        test_pass_cnt       = 0;
        test_fail_cnt       = 0;
        proto_err_cnt       = 0;
        monitor_en          = 1'b0;
        rst_n               = 1'b0;
        alt_rst_n           = 1'b0;
        alt_fault_en        = 1'b0;
        zero_rst_n          = 1'b0;
        zero_fault_en       = 1'b0;
        zero_mosi_fault_en  = 1'b0;
        unit_rst_n          = 1'b0;
        unit_start          = 1'b0;
        unit_rx_mode        = 1'b0;
        unit_tx_data        = 16'h0000;
        bb_sel              = 1'b0;
        bb_sclk             = 1'b0;
        bb_cs_n             = 1'b1;
        bb_mosi             = 1'b0;
        clamp_rst_n         = 1'b0;
        clamp_start         = 1'b0;
        fault_xor_mask      = 1'b0;
        fault_mosi_xor_mask = 1'b0;
        fault_override_en   = 1'b0;
        fault_override_bit  = 1'b0;

        corners[0] = 7.2;   // -40% slow corner
        corners[1] = 12.0;  // Nominal
        corners[2] = 16.8;  // +40% fast corner

        data_vals[0] = 8'h00;
        data_vals[1] = 8'hFF;
        data_vals[2] = 8'hA5;
        data_vals[3] = 8'h5A;

        $display("======================================================================");
        $display(" SPI TRIM LOADER VERIFICATION SUITE");
        $display("======================================================================");

        // ---------------------------------------------------------------------
        // SUITE 1: PVT Frequency Corner (7.2 / 12.0 / 16.8 MHz) x Data Sweep
        // ---------------------------------------------------------------------
        $display("\n--- Suite 1: PVT Corner x Edge-Case Data Matrix (12 Cases) ---");
        for (c_idx = 0; c_idx < 3; c_idx = c_idx + 1) begin
            for (d_idx = 0; d_idx < 4; d_idx = d_idx + 1) begin
                // Vary phase offset (0..750 ns) to hit different rom_clk alignments
                run_clean_boot_test(corners[c_idx], data_vals[d_idx], (c_idx * 170.0) + (d_idx * 110.0));
            end
        end

        $display("\n--- Suite 1B: 16.8 MHz Fast-Corner 5-Phase CDC Sweep (0..800 ns) ---");
        for (c_idx = 0; c_idx < 5; c_idx = c_idx + 1) begin
            run_clean_boot_test(16.8, 8'hA5, c_idx * 200.0);
        end

        // ---------------------------------------------------------------------
        // SUITE 2: Transient Fault Injection & Retry Recovery
        // ---------------------------------------------------------------------
        $display("\n--- Suite 2: Transient Fault Injection & Retry Recovery ---");

        // 2A: Single bit flip in DATA[7] (Frame bit 10) at +40% fast corner (16.8 MHz)
        apply_corner_and_reset(16.8, 8'hA5, 33.0);
        inject_single_bit_flip_in_frame2(10);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'hA5) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2A Transient Bit-Flip DATA[7] @ 16.8 MHz: recovered on retry #1");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2A Transient Bit-Flip DATA[7]: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2B: Single bit flip in CRC3[0] (Frame bit 0) at -40% slow corner (7.2 MHz)
        apply_corner_and_reset(7.2, 8'h5A, 71.0);
        inject_single_bit_flip_in_frame2(0);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h5A) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2B Transient Bit-Flip CRC3[0] @ 7.2 MHz: recovered on retry #1");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2B Transient Bit-Flip CRC3[0]: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2C: 3 consecutive transient faults -> recovers on final 3rd retry (4th total attempt)
        apply_corner_and_reset(12.0, 8'hFF, 19.0);
        inject_single_bit_flip_in_frame2(8);
        inject_single_bit_flip_in_frame2(5);
        inject_single_bit_flip_in_frame2(1);
        wait_for_completion(5000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'hFF) && (u_master.u_fsm.retry_cnt === 4'd3)) begin
            $display("[PASS] 2C Max-Retry Boundary (3 faults -> 4th attempt pass): retries=%0d", u_master.u_fsm.retry_cnt);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2C Max-Retry Boundary: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2D: Valid-CRC Address Echo Spoofing (ADDR=4'b1110 != 4'b1111, DATA=8'hDE)
        spoof_payload = {4'b1110, 1'b1, 8'hDE};
        spoof_pkt     = {spoof_payload, tb_calc_crc3_13(spoof_payload)};
        apply_corner_and_reset(16.8, 8'h3C, 0.0);
        inject_spoofed_frame2(spoof_pkt);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h3C) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2D Valid-CRC Wrong-ADDR Echo Rejected -> recovered 0x%02h on retry #1", trim_reg);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2D Wrong-ADDR Echo: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2E: Valid-CRC R/W Echo Spoofing (ADDR=4'b1111, R/W=1'b0, DATA=8'hAD)
        spoof_payload = {4'b1111, 1'b0, 8'hAD};
        spoof_pkt     = {spoof_payload, tb_calc_crc3_13(spoof_payload)};
        apply_corner_and_reset(12.0, 8'h7E, 0.0);
        inject_spoofed_frame2(spoof_pkt);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h7E) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2E Valid-CRC Wrong-RW Echo Rejected -> recovered 0x%02h on retry #1", trim_reg);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2E Wrong-RW Echo: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2F: Single bit flip on Frame 2 MSB (bit 15, glitch-free preload mux bit)
        apply_corner_and_reset(16.8, 8'h81, 41.0);
        inject_single_bit_flip_in_frame2(15);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h81) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2F Transient Bit-Flip Frame 2 MSB[15] @ 16.8 MHz: recovered on retry #1");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2F Transient Bit-Flip Frame 2 MSB[15]: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 2G: Single bit flip on Frame 1 MOSI (bit 12, ADDR[0]) -> ROM rejects cmd -> master retries
        apply_corner_and_reset(12.0, 8'h6B, 25.0);
        inject_single_bit_flip_in_frame1_mosi(12);
        wait_for_completion(3000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h6B) && (u_master.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 2G Transient Bit-Flip Frame 1 MOSI[12]: ROM CRC rejects -> master recovers on retry #1");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 2G Transient Bit-Flip Frame 1 MOSI[12]: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // SUITE 3: Persistent Corruption Across All Retries -> crc_err == 1
        // ---------------------------------------------------------------------
        $display("\n--- Suite 3: Persistent Corruption & Error Recovery ---");

        apply_corner_and_reset(16.8, 8'hA5, 0.0);
        fault_xor_mask = 1'b1; // Corrupt entire MISO persistently
        wait_for_completion(6000, timed_out);

        if (!timed_out && !trim_valid && crc_err && (trim_reg === 8'h00) &&
            (u_master.u_fsm.retry_cnt === 4'd3) && (frame2_count === 4) &&
            (cs_n === 1'b1) && (sclk === 1'b0)) begin
            $display("[PASS] 3A Persistent MISO Corruption: crc_err=1, trim_valid=0, retries=3, total_attempts=%0d",
                     frame2_count);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 3A Persistent Corruption: to=%b valid=%b err=%b reg=0x%02h retries=%0d f2_cnt=%0d",
                     timed_out, trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt, frame2_count);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Verify crc_err stays latched until reset even after clearing fault
        fault_xor_mask = 1'b0;
        repeat (50) @(posedge clk);
        if (crc_err && !trim_valid) begin
            $display("[PASS] 3B crc_err stays latched cleanly while parked in ST_ERROR");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 3B crc_err did not stay latched!");
            test_fail_cnt = test_fail_cnt + 1;
        end

        // Recover via rst_n pulse
        run_clean_boot_test(12.0, 8'hC3, 45.0);

        // ---------------------------------------------------------------------
        // SUITE 4: Asynchronous Mid-Transaction Reset Stress
        // ---------------------------------------------------------------------
        $display("\n--- Suite 4: Asynchronous Mid-Transaction Reset Tests ---");

        // 4A: Assert async rst_n mid-Frame-1 (during ST_TX_CMD + SPI_SHIFT)
        apply_corner_and_reset(16.8, 8'hA5, 0.0);
        wait ((u_master.u_fsm.state == 3'd1) && (u_master.u_spi_handler.spi_state == 2'd2));
        repeat (120) @(posedge clk);
        #7.0; // Deliberately asynchronous to posedge clk
        monitor_en = 1'b0;
        rst_n = 1'b0;
        #1.0; // Check async reset effect BEFORE any clk edge
        if ((cs_n === 1'b1) && (sclk === 1'b0) && (trim_valid === 1'b0) &&
            (crc_err === 1'b0) && (trim_reg === 8'h00)) begin
            $display("[PASS] 4A Async Reset Mid-Frame-1: immediate safe reset of all outputs");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 4A Async Reset Mid-Frame-1: cs_n=%b sclk=%b valid=%b err=%b",
                     cs_n, sclk, trim_valid, crc_err);
            test_fail_cnt = test_fail_cnt + 1;
        end
        run_clean_boot_test(16.8, 8'h96, 13.0);

        // 4B: Assert async rst_n mid-WAIT_PROC (during 1 MHz CDC crossing)
        apply_corner_and_reset(16.8, 8'hA5, 0.0);
        wait (u_master.u_fsm.state == 3'd2); // ST_WAIT_PROC
        repeat (30) @(posedge clk);
        #11.0; // Asynchronous reset in the middle of WAIT_PROC
        monitor_en = 1'b0;
        rst_n = 1'b0;
        #1.0;
        if ((cs_n === 1'b1) && (sclk === 1'b0) && (trim_valid === 1'b0) &&
            (u_rom.u_spi_handler.cmd_tog === 1'b0) && (u_rom.u_rom.rsp_frame_buf === 16'h0000)) begin
            $display("[PASS] 4B Async Reset Mid-WAIT_PROC: clean CDC reset with zero stale response");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 4B Async Reset Mid-WAIT_PROC: cs_n=%b cmd_tog=%b rsp=0x%04h",
                     cs_n, u_rom.u_spi_handler.cmd_tog, u_rom.u_rom.rsp_frame_buf);
            test_fail_cnt = test_fail_cnt + 1;
        end
        // Reboot with a different ROM trim value to ensure no stale data leaks
        run_clean_boot_test(7.2, 8'h4B, 250.0);

        // 4C: Assert async rst_n mid-Frame-2 (during ST_RX_RSP + SPI_SHIFT while MISO active)
        apply_corner_and_reset(16.8, 8'hE7, 0.0);
        wait ((u_master.u_fsm.state == 3'd3) && (u_master.u_spi_handler.spi_state == 2'd2));
        repeat (100) @(posedge clk);
        #5.0; // Asynchronous reset mid-Frame-2
        monitor_en = 1'b0;
        rst_n = 1'b0;
        #1.0;
        if ((cs_n === 1'b1) && (sclk === 1'b0) && (trim_valid === 1'b0) &&
            (crc_err === 1'b0) && (trim_reg === 8'h00) && (rom_miso === 1'b0)) begin
            $display("[PASS] 4C Async Reset Mid-Frame-2: immediate safe bus & MISO park");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 4C Async Reset Mid-Frame-2: cs_n=%b sclk=%b miso=%b valid=%b",
                     cs_n, sclk, rom_miso, trim_valid);
            test_fail_cnt = test_fail_cnt + 1;
        end
        run_clean_boot_test(16.8, 8'h2D, 31.0);

        // 4D: Asynchronous reset release near posedge clk + reboot from ST_DONE
        monitor_en = 1'b0;
        rst_n = 1'b0;
        u_rom.u_rom.rom_mem[4'b1111] = 8'hB4;
        clk_half_period_ns = 500.0 / 16.8;
        #2500.0;
        @(posedge clk);
        #(clk_half_period_ns * 2.0 - 0.5); // Release rst_n 0.5 ns before posedge clk
        monitor_en = 1'b1;
        rst_n = 1'b1;
        wait_for_completion(2000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'hB4)) begin
            $display("[PASS] 4D Async Reset Release (0.5ns pre-posedge clk): clean boot trim=0x%02h", trim_reg);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 4D Async Reset Release: to=%b valid=%b err=%b reg=0x%02h",
                     timed_out, trim_valid, crc_err, trim_reg);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // SUITE 5: ROM Clock Tolerance, Parameter Override & Delayed-IO Bus
        // ---------------------------------------------------------------------
        $display("\n--- Suite 5: ROM Clock Tolerance, Parameter Override & Delayed IO ---");

        // 5A: Slow rom_clk (0.8 MHz) vs Fast clk (16.8 MHz +40%)
        rom_half_period_ns = 625.0; // 0.8 MHz
        run_clean_boot_test(16.8, 8'h19, 123.0);

        // 5B: Fast rom_clk (1.3 MHz) vs Slow clk (7.2 MHz -40%)
        rom_half_period_ns = 384.615; // 1.3 MHz
        run_clean_boot_test(7.2, 8'hD8, 77.0);
        rom_half_period_ns = 500.0; // Restore 1.0 MHz

        // 5C: Non-default parameters (TRIM_ADDR=4'h5, MAX_RETRIES=1) with 10ns/15ns IO delays
        monitor_en = 1'b0;
        rst_n = 1'b0;
        alt_rst_n = 1'b0;
        alt_fault_en = 1'b0;
        clk_half_period_ns = 500.0 / 16.8;
        #2500.0;
        @(negedge clk);
        alt_rst_n = 1'b1;
        alt_cyc = 0;
        while (!trim_valid_alt && !crc_err_alt && (alt_cyc < 3000)) begin
            @(posedge clk);
            alt_cyc = alt_cyc + 1;
        end
        if (trim_valid_alt && !crc_err_alt && (trim_reg_alt === 8'h15) &&
            (u_master_alt.u_fsm.retry_cnt === 4'd0)) begin
            $display("[PASS] 5C Parameterized (ADDR=4'h5) + 10ns/15ns IO Delay @ 16.8 MHz: trim=0x%02h",
                     trim_reg_alt);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5C Param+Delayed IO: valid=%b err=%b reg=0x%02h retries=%0d",
                     trim_valid_alt, crc_err_alt, trim_reg_alt, u_master_alt.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 5D: Verify MAX_RETRIES=1 asserts crc_err after 1 retry (2 total attempts)
        alt_rst_n = 1'b0;
        alt_fault_en = 1'b1;
        #2500.0;
        @(negedge clk);
        alt_rst_n = 1'b1;
        alt_cyc = 0;
        while (!trim_valid_alt && !crc_err_alt && (alt_cyc < 5000)) begin
            @(posedge clk);
            alt_cyc = alt_cyc + 1;
        end
        if (!trim_valid_alt && crc_err_alt && (u_master_alt.u_fsm.retry_cnt === 4'd1)) begin
            $display("[PASS] 5D Parameterized MAX_RETRIES=1 Persistent Error: crc_err=1, retries=%0d",
                     u_master_alt.u_fsm.retry_cnt);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5D MAX_RETRIES=1 Error: valid=%b err=%b retries=%0d",
                     trim_valid_alt, crc_err_alt, u_master_alt.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end
        alt_rst_n = 1'b0;
        alt_fault_en = 1'b0;

        // 5E: Boundary Parameter Override (ADDR=4'h0, MAX_RETRIES=0, CSS/CSH=1, WAIT_PROC=60)
        //     Expected exact cycle count: 3 + (1+384+1) + 60 + (1+384+1) + 1 = 836 clk cycles
        zero_rst_n = 1'b0;
        zero_fault_en = 1'b0;
        clk_half_period_ns = 500.0 / 12.0;
        #2500.0;
        @(negedge clk);
        zero_rst_n = 1'b1;
        zero_cyc = 0;
        while (!trim_valid_zero && !crc_err_zero && (zero_cyc < 2000)) begin
            @(posedge clk);
            #0.1;
            zero_cyc = zero_cyc + 1;
        end
        if (trim_valid_zero && !crc_err_zero && (trim_reg_zero === 8'h10) &&
            (u_master_zero.u_fsm.retry_cnt === 4'd0) && (zero_cyc === 836)) begin
            $display("[PASS] 5E Boundary Params (ADDR=4'h0, CSS/CSH=1, WAIT=60): trim=0x%02h in %0d clks",
                     trim_reg_zero, zero_cyc);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5E Boundary Params: valid=%b err=%b reg=0x%02h retries=%0d cyc=%0d (exp 836)",
                     trim_valid_zero, crc_err_zero, trim_reg_zero, u_master_zero.u_fsm.retry_cnt, zero_cyc);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 5F: Boundary MAX_RETRIES=0 Immediate Error on 1st Fault (zero retries)
        zero_rst_n = 1'b0;
        zero_fault_en = 1'b1;
        #2500.0;
        @(negedge clk);
        zero_rst_n = 1'b1;
        zero_cyc = 0;
        while (!trim_valid_zero && !crc_err_zero && (zero_cyc < 2000)) begin
            @(posedge clk);
            #0.1;
            zero_cyc = zero_cyc + 1;
        end
        if (!trim_valid_zero && crc_err_zero && (u_master_zero.u_fsm.retry_cnt === 4'd0)) begin
            $display("[PASS] 5F Boundary MAX_RETRIES=0 Immediate Error: crc_err=1, retries=%0d",
                     u_master_zero.u_fsm.retry_cnt);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5F MAX_RETRIES=0 Error: valid=%b err=%b retries=%0d",
                     trim_valid_zero, crc_err_zero, u_master_zero.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end
        zero_rst_n = 1'b0;
        zero_fault_en = 1'b0;

        // 5G: Mixed Frame-1 MOSI fault (attempt 1) + Frame-2 MISO fault (attempt 2) recovery
        apply_corner_and_reset(16.8, 8'h73, 17.0);
        inject_single_bit_flip_in_frame1_mosi(14);
        wait (u_master.u_fsm.retry_cnt == 4'd1);
        inject_single_bit_flip_in_frame2(7);
        wait_for_completion(4000, timed_out);
        if (!timed_out && trim_valid && !crc_err && (trim_reg === 8'h73) &&
            (u_master.u_fsm.retry_cnt === 4'd2)) begin
            $display("[PASS] 5G Mixed Frame-1 MOSI + Frame-2 MISO Faults: recovered on retry #2");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5G Mixed Faults: to=%b valid=%b err=%b reg=0x%02h retries=%0d",
                     timed_out, trim_valid, crc_err, trim_reg, u_master.u_fsm.retry_cnt);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 5H: Cycle-Exact 892-Cycle Boot Latency Verification (preserves monolithic timing)
        apply_corner_and_reset(12.0, 8'h55, 0.0);
        lat_cyc = 0;
        while (!trim_valid && !crc_err && (lat_cyc < 2000)) begin
            @(posedge clk);
            #0.1;
            lat_cyc = lat_cyc + 1;
        end
        if (trim_valid && !crc_err && (trim_reg === 8'h55) && (lat_cyc === 892)) begin
            $display("[PASS] 5H Cycle-Exact Single-Attempt Latency: %0d clk cycles (matches 892 spec)", lat_cyc);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5H Cycle-Exact Latency: valid=%b err=%b reg=0x%02h cyc=%0d (expected 892)",
                     trim_valid, crc_err, trim_reg, lat_cyc);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 5I: Worst-Case 0.8 MHz Slow rom_clk vs 16.8 MHz Fast clk Multi-Phase Sweep
        $display("\n--- Suite 5I: 0.8 MHz rom_clk vs 16.8 MHz clk 5-Phase CDC Sweep ---");
        rom_half_period_ns = 625.0; // 0.8 MHz (T = 1250 ns)
        for (c_idx = 0; c_idx < 5; c_idx = c_idx + 1) begin
            run_clean_boot_test(16.8, 8'h3A + c_idx[7:0], c_idx * 250.0);
        end
        rom_half_period_ns = 500.0; // Restore 1.0 MHz

        // 5J: ADDR=4'h0 Frame-1 MOSI Rejection (16'h0000 rejected via R/W=1 echo check)
        apply_corner_and_reset(12.0, 8'hA5, 0.0); // Reset main DUT cleanly
        zero_rst_n = 1'b0;
        zero_fault_en = 1'b0;
        zero_mosi_fault_en = 1'b0;
        #2500.0;
        @(negedge clk);
        zero_rst_n = 1'b1;
        // Flip bit 11 (R/W) on u_master_zero's Frame 1 MOSI -> ROM rejects -> MAX_RETRIES=0 -> crc_err
        wait ((u_master_zero.u_fsm.state == 3'd1) && (u_master_zero.u_spi_handler.spi_state == 2'd1));
        for (bit_k = 15; bit_k >= 11; bit_k = bit_k - 1) begin
            if (bit_k == 11) begin
                @(negedge sclk_zero);
                @(negedge clk);
                zero_mosi_fault_en = 1'b1;
                @(posedge sclk_zero);
                @(posedge clk);
                zero_mosi_fault_en = 1'b0;
            end else begin
                @(posedge sclk_zero);
            end
        end
        zero_cyc = 0;
        while (!trim_valid_zero && !crc_err_zero && (zero_cyc < 2000)) begin
            @(posedge clk);
            #0.1;
            zero_cyc = zero_cyc + 1;
        end
        if (!trim_valid_zero && crc_err_zero) begin
            $display("[PASS] 5J ADDR=4'h0 16'h0000 Echo Guard: rejected stale zero frame -> crc_err=1");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 5J ADDR=4'h0 16'h0000 Guard: valid=%b err=%b reg=0x%02h",
                     trim_valid_zero, crc_err_zero, trim_reg_zero);
            test_fail_cnt = test_fail_cnt + 1;
        end
        zero_rst_n = 1'b0;
        zero_mosi_fault_en = 1'b0;

        // ---------------------------------------------------------------------
        // SUITE 6: Standalone Submodule Unit & Full ROM Address-Space Tests
        // ---------------------------------------------------------------------
        $display("\n--- Suite 6: Standalone Submodule Unit & Full 16-Word ROM Tests ---");
        clk_half_period_ns = 500.0 / 12.0; // 12.0 MHz
        rom_half_period_ns = 500.0;        // 1.0 MHz
        unit_rst_n  = 1'b0;
        unit_start  = 1'b0;
        bb_sel      = 1'b0;
        bb_sclk     = 1'b0;
        bb_cs_n     = 1'b1;
        bb_mosi     = 1'b0;
        clamp_rst_n = 1'b0;
        clamp_start = 1'b0;
        #2500.0;
        @(negedge clk);
        unit_rst_n  = 1'b1;
        clamp_rst_n = 1'b1;
        @(posedge clk);

        // 6A: Full 16-Address ROM Sweep (4'h0..4'hF) + Default INIT_TRIM (8'h23)
        sweep_errs = 0;
        for (addr_idx = 0; addr_idx < 16; addr_idx = addr_idx + 1) begin
            unit_payload = {addr_idx[3:0], 1'b1, 8'h00};
            unit_cmd     = {unit_payload, tb_calc_crc3_13(unit_payload)};
            @(negedge clk);
            unit_tx_data = unit_cmd;
            unit_rx_mode = 1'b0;
            unit_start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            unit_start   = 1'b0;
            wait (unit_done === 1'b1);
            @(posedge clk);

            // Wait 80 clk cycles (>= 6.67 us @ 12 MHz) for 1 MHz ROM CDC
            repeat (80) @(posedge clk);

            @(negedge clk);
            unit_rx_mode = 1'b1;
            unit_start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            unit_start   = 1'b0;
            wait (unit_done === 1'b1);
            #0.1;
            exp_rom_byte = (addr_idx == 15) ? 8'h23 : (8'h10 + addr_idx[7:0]);
            if ((unit_rx_crc !== 3'b000) || (unit_rx_data[15:11] !== {addr_idx[3:0], 1'b1}) ||
                (unit_rx_data[10:3] !== exp_rom_byte)) begin
                $display("[FAIL] 6A ROM Addr 4'h%0h: rx=0x%04h crc=%b exp_byte=0x%02h",
                         addr_idx, unit_rx_data, unit_rx_crc, exp_rom_byte);
                sweep_errs = sweep_errs + 1;
            end
            @(posedge clk);
        end
        if (sweep_errs == 0) begin
            $display("[PASS] 6A Full 16-Address ROM Sweep (4'h0..4'hF) + Default INIT_TRIM=0x23");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 6B: spi_rom_handler & spi_rom_core Unit Corner Cases (Aborted / Write / Saturation)
        bb_sel       = 1'b1;
        bb_sclk      = 1'b0;
        bb_cs_n      = 1'b1;
        bb_mosi      = 1'b0;
        prev_rom_rsp = u_rom_default.u_rom.rsp_frame_buf;
        prev_rom_tog = u_rom_default.u_spi_handler.cmd_tog;
        #200.0;

        // 6B-1: Aborted 8-clock frame
        bb_cs_n = 1'b0;
        for (bit_k = 7; bit_k >= 0; bit_k = bit_k - 1) begin
            bb_mosi = bit_k[0];
            #700.0; bb_sclk = 1'b1;
            #700.0; bb_sclk = 1'b0;
        end
        #700.0; bb_cs_n = 1'b1;
        repeat (5) @(posedge rom_clk);
        if ((u_rom_default.u_spi_handler.cmd_tog === prev_rom_tog) &&
            (u_rom_default.u_rom.rsp_frame_buf === prev_rom_rsp)) begin
            $display("[PASS] 6B-1 spi_rom_handler Aborted 8-Bit Frame: ignored cleanly");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 6B-1 Aborted Frame altered ROM state!");
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 6B-2: Valid-CRC Write Command (R/W=0) -> PHY toggles cmd_tog, Core ignores cmd_rw=0
        unit_payload = {4'h5, 1'b0, 8'hDE};
        unit_cmd     = {unit_payload, tb_calc_crc3_13(unit_payload)};
        bb_cs_n = 1'b0;
        for (bit_k = 15; bit_k >= 0; bit_k = bit_k - 1) begin
            bb_mosi = unit_cmd[bit_k];
            #700.0; bb_sclk = 1'b1;
            #700.0; bb_sclk = 1'b0;
        end
        #700.0; bb_cs_n = 1'b1;
        repeat (5) @(posedge rom_clk);
        if ((u_rom_default.u_spi_handler.cmd_tog === ~prev_rom_tog) &&
            (u_rom_default.u_rom.rsp_frame_buf === prev_rom_rsp)) begin
            $display("[PASS] 6B-2 Valid-CRC Write Frame (R/W=0): cmd_rw==0 guard preserved rsp_frame_buf");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 6B-2 Write Frame Guard: tog=%b exp=%b rsp=0x%04h exp=0x%04h",
                     u_rom_default.u_spi_handler.cmd_tog, ~prev_rom_tog,
                     u_rom_default.u_rom.rsp_frame_buf, prev_rom_rsp);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 6B-3: Over-Clocked 20-Bit Frame -> spi_bit_cnt saturates at 5'd16 without wraparound
        unit_payload = {4'h3, 1'b1, 8'h00};
        unit_cmd     = {unit_payload, tb_calc_crc3_13(unit_payload)};
        bb_cs_n = 1'b0;
        for (bit_k = 19; bit_k >= 0; bit_k = bit_k - 1) begin
            bb_mosi = (bit_k >= 4) ? unit_cmd[bit_k - 4] : 1'b0;
            #700.0; bb_sclk = 1'b1;
            #700.0; bb_sclk = 1'b0;
        end
        cap_bit_cnt_pre_cs = u_rom_default.u_spi_handler.spi_bit_cnt;
        #700.0; bb_cs_n = 1'b1;
        repeat (5) @(posedge rom_clk);
        if ((cap_bit_cnt_pre_cs === 5'd16) &&
            (u_rom_default.u_rom.rsp_frame_buf[15:3] === {4'h3, 1'b1, 8'h13})) begin
            $display("[PASS] 6B-3 Over-Clocked 20-Edge Frame: spi_bit_cnt saturated at 16, valid cmd preserved");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 6B-3 Over-Clocked Frame: bit_cnt=%0d rsp=0x%04h",
                     cap_bit_cnt_pre_cs, u_rom_default.u_rom.rsp_frame_buf);
            test_fail_cnt = test_fail_cnt + 1;
        end
        bb_sel = 1'b0;

        // 6C: spi_master_handler Standalone TX 16'hA55A + Busy-start Ignore + 1-clk done Check
        @(negedge clk);
        unit_tx_data = 16'hA55A;
        unit_rx_mode = 1'b0;
        unit_start   = 1'b1;
        cap_unit_tx  = 16'h0000;
        done_hi_cnt  = 0;
        // Hold start=1 for 10 cycles across CSS/SHIFT to prove busy start is ignored
        repeat (10) begin
            @(posedge clk);
        end
        @(negedge clk);
        unit_start = 1'b0;
        // Capture the 16 bits shifted out on unit_mosi across posedge unit_sclk
        for (bit_k = 15; bit_k >= 0; bit_k = bit_k - 1) begin
            @(posedge unit_sclk);
            cap_unit_tx = {cap_unit_tx[14:0], unit_mosi};
        end
        // Count done pulses until back in SPI_IDLE
        while (u_mh_unit.spi_state !== 2'd0) begin
            @(posedge clk);
            #0.1;
            if (unit_done) begin
                done_hi_cnt = done_hi_cnt + 1;
            end
        end
        @(posedge clk);
        #0.1;
        if (unit_done) begin
            done_hi_cnt = done_hi_cnt + 1;
        end
        if ((cap_unit_tx === 16'hA55A) && (done_hi_cnt === 1) && (unit_cs_n === 1'b1)) begin
            $display("[PASS] 6C spi_master_handler Unit TX (16'hA55A), busy-start ignored, 1-clk done");
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 6C spi_master_handler Unit: tx=0x%04h done_cnt=%0d cs_n=%b",
                     cap_unit_tx, done_hi_cnt, unit_cs_n);
            test_fail_cnt = test_fail_cnt + 1;
        end

        // 6D: Zero-Parameter Guard (CSS_CYCLES=0, CSH_CYCLES=0 -> Clamped to 1 clk each = 386 clks)
        @(negedge clk);
        clamp_start = 1'b1;
        clamp_cyc   = 0;
        @(posedge clk);
        #0.1;
        clamp_cyc   = clamp_cyc + 1;
        @(negedge clk);
        clamp_start = 1'b0;
        while (!clamp_done && (clamp_cyc < 600)) begin
            @(posedge clk);
            #0.1;
            clamp_cyc = clamp_cyc + 1;
        end
        if (clamp_done && (clamp_cyc === 386)) begin
            $display("[PASS] 6D CSS/CSH=0 Clamp Guard: %0d clks (1+384+1, zero 128-clk wraparound)", clamp_cyc);
            test_pass_cnt = test_pass_cnt + 1;
        end else begin
            $display("[FAIL] 6D CSS/CSH=0 Clamp Guard: done=%b cyc=%0d (expected 386)", clamp_done, clamp_cyc);
            test_fail_cnt = test_fail_cnt + 1;
        end
        unit_rst_n  = 1'b0;
        clamp_rst_n = 1'b0;

        // ---------------------------------------------------------------------
        // Final Summary Report
        // ---------------------------------------------------------------------
        $display("\n======================================================================");
        $display(" VERIFICATION SUMMARY");
        $display("   Functional Checks Passed : %0d", test_pass_cnt);
        $display("   Functional Checks Failed : %0d", test_fail_cnt);
        $display("   Protocol Monitor Errors  : %0d", proto_err_cnt);
        if ((test_fail_cnt == 0) && (proto_err_cnt == 0)) begin
            $display("   STATUS                   : ALL TESTS PASSED");
        end else begin
            $display("   STATUS                   : VERIFICATION FAILED");
        end
        $display("======================================================================");

        $finish;
    end

endmodule
