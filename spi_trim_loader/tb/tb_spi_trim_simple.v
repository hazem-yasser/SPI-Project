// =============================================================================
// Testbench   : tb_spi_trim_simple
// Description : Lightweight single-boot testbench for spi_trim_master paired
//               with spi_rom_model (INIT_TRIM = 8'h23).
//               Picks a random system clock frequency within 12 MHz +/- 40%
//               (7.200 MHz .. 16.800 MHz) once at startup for the entire run,
//               releases async rst_n, verifies trim_reg == 8'h23, and dumps a
//               clean single-transaction waveform to sim/tb_spi_trim_simple.vcd
//               for visual inspection in Surfer.
//
// Usage       : ./scripts/run_simple.sh [optional_seed]
// =============================================================================
`timescale 1ns/1ps

module tb_spi_trim_simple;

    // -------------------------------------------------------------------------
    // Clocks, Reset & DUT Signals
    // -------------------------------------------------------------------------
    reg        clk;
    reg        rom_clk;
    reg        rst_n;

    wire       sclk;
    wire       cs_n;
    wire       mosi;
    wire       miso;
    wire [7:0] trim_reg;
    wire       trim_valid;
    wire       crc_err;

    integer    seed;
    integer    rand_khz_offset;
    integer    phase_ns;
    real       clk_freq_mhz;
    real       clk_half_period_ns;
    integer    boot_cycles;

    // -------------------------------------------------------------------------
    // DUT Instantiations (Modular Top-Levels, TRIM DATA = 8'h23)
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
        .miso       (miso),
        .sclk       (sclk),
        .cs_n       (cs_n),
        .mosi       (mosi),
        .trim_reg   (trim_reg),
        .trim_valid (trim_valid),
        .crc_err    (crc_err)
    );

    spi_rom_model #(
        .INIT_TRIM (8'h23)
    ) u_rom (
        .rom_clk (rom_clk),
        .rst_n   (rst_n),
        .sclk    (sclk),
        .cs_n    (cs_n),
        .mosi    (mosi),
        .miso    (miso)
    );

    // -------------------------------------------------------------------------
    // Randomize System Clock Frequency Once (7.200 .. 16.800 MHz = 12 +/- 40%)
    // -------------------------------------------------------------------------
    initial begin
        seed = 32'h1357_2468;
        if ($value$plusargs("SEED=%d", seed)) begin
            // Use user/script-provided seed
        end

        // Generate uniform random offset in [0, 9600] kHz -> [7.200, 16.800] MHz
        rand_khz_offset    = ($random(seed) & 32'h7FFFFFFF) % 9601;
        clk_freq_mhz       = 7.2 + (rand_khz_offset / 1000.0);
        clk_half_period_ns = 500.0 / clk_freq_mhz;
        phase_ns           = ($random(seed) & 32'h7FFFFFFF) % 1000;

        clk = 1'b0;
        forever #(clk_half_period_ns) clk = ~clk;
    end

    // Asynchronous 1.0 MHz ROM Clock (1000 ns period)
    initial begin
        rom_clk = 1'b0;
        forever #500.0 rom_clk = ~rom_clk;
    end

    // -------------------------------------------------------------------------
    // Waveform Dump (Dedicated Clean Single-Boot VCD for Surfer)
    // -------------------------------------------------------------------------
    initial begin
        $dumpfile("sim/tb_spi_trim_simple.vcd");
        $dumpvars(0, tb_spi_trim_simple);
    end

    // -------------------------------------------------------------------------
    // Single-Boot Sequence & Self-Check
    // -------------------------------------------------------------------------
    initial begin
        rst_n       = 1'b0;
        boot_cycles = 0;

        // Wait a short delta for clk_freq_mhz & phase_ns initialization
        #1.0;
        $display("======================================================================");
        $display(" SIMPLE RANDOM-CLOCK BOOT TEST (SEED=%0d)", seed);
        $display("   System clk  : %.3f MHz (T = %.2f ns, +/-40%% range: 7.2..16.8 MHz)",
                 clk_freq_mhz, 2.0 * clk_half_period_ns);
        $display("   SPI sclk    : %.3f kHz (clk / 24)", (clk_freq_mhz * 1000.0) / 24.0);
        $display("   ROM clk     : 1.000 MHz (async phase offset = %0d ns)", phase_ns);
        $display("   Target Trim : 0x23 @ ROM[4'b1111]");
        $display("======================================================================");

        // Hold async reset across multiple rom_clk cycles + random phase offset
        #(2500.0 + phase_ns);
        @(negedge clk);
        rst_n = 1'b1;

        // Wait for autonomous boot completion (expected 892 clk cycles)
        while (!trim_valid && !crc_err && (boot_cycles < 2000)) begin
            @(posedge clk);
            #0.1;
            boot_cycles = boot_cycles + 1;
        end

        // Keep running for 40 idle cycles so parked outputs are clearly visible in Surfer
        repeat (40) @(posedge clk);

        if (trim_valid && !crc_err && (trim_reg === 8'h23) && (cs_n === 1'b1) && (sclk === 1'b0)) begin
            $display("[PASS] Boot completed in %0d clk cycles: trim_reg=0x%02h, trim_valid=%b, crc_err=%b",
                     boot_cycles, trim_reg, trim_valid, crc_err);
            $display("STATUS : SIMPLE TEST PASSED");
        end else begin
            $display("[FAIL] Boot failed at cycle %0d: trim_reg=0x%02h (exp 0x23), valid=%b, err=%b",
                     boot_cycles, trim_reg, trim_valid, crc_err);
            $display("STATUS : SIMPLE TEST FAILED");
        end

        $finish;
    end

endmodule
