// =============================================================================
// Module      : de10_spi_top
// Description : DE10-Standard Top-Level Wrapper for Self-Contained SPI Master +
//               16x8 R/W RAM Slave System
//               - Cyclone V PLL (spi_pll): 50 MHz -> 12 MHz (master) + 1 MHz (slave)
//               - Clean 2-FF reset bridges per clock domain (KEY[0] & pll_locked)
//               - Debounced KEY[1]=Go, KEY[2]=Latch SW[7:0], KEY[3]=Single-shot fault
//               - Closed-loop toggle-sync + static MCP CDC across 50 MHz <-> 12 MHz
//               - Context-aware 7-seg preview/result display on HEX5..HEX0
//               - Fault injection on MISO (continuous via SW[9] or single-shot attempt 0)
//               - Signal Tap II keep-attributed probes + GPIO SPI mirror
// =============================================================================
`timescale 1ns/1ps

module de10_spi_top #(
    parameter integer DEBOUNCE_CYCLES = 500_000, // 10 ms @ 50 MHz on hardware; override in TB
    parameter [3:0]   BOOT_ADDR       = 4'hF,
    parameter [7:0]   INIT_TRIM       = 8'h23,
    parameter [3:0]   MAX_RETRIES     = 4'd3
) (
    input  wire       CLOCK_50,
    input  wire [3:0] KEY,   // active-low: KEY[0]=Reset, KEY[1]=Go, KEY[2]=Latch SW[7:0], KEY[3]=Arm single-shot transient fault (attempt 0 only)
    input  wire [9:0] SW,    // SW[3:0]=Addr, SW[7:0]=WData on KEY[2] latch, SW[8]=R/W (1=Read,0=Write), SW[9]=Continuous Fault Inject (bit-flip MISO)
    output wire [9:0] LEDR,  // [0]=valid, [1]=crc_err, [2]=busy, [3]=SW[8], [7:4]=retry_cnt, [8]=fault_active, [9]=heartbeat
    output wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5, // active-low [6:0]={g,f,e,d,c,b,a}
    output wire [3:0] GPIO   // [0]=sclk, [1]=cs_n, [2]=mosi, [3]=miso_bus
);

    // -------------------------------------------------------------------------
    // Local Constants
    // -------------------------------------------------------------------------
    localparam [2:0] MASTER_ST_RX_RSP = 3'd5; // Must match spi_master_fsm::ST_RX_RSP

    localparam [4:0] CODE_D     = 5'h10;
    localparam [4:0] CODE_R     = 5'h11;
    localparam [4:0] CODE_W     = 5'h12;
    localparam [4:0] CODE_E     = 5'h13;
    localparam [4:0] CODE_BLANK = 5'h1F;

    // -------------------------------------------------------------------------
    // 1. Cyclone V PLL: 50 MHz -> 12 MHz (Master) + 1 MHz (Slave)
    // -------------------------------------------------------------------------
    wire clk_12m;
    wire clk_1m;
    wire pll_locked;

    spi_pll u_pll (
        .refclk   (CLOCK_50),
        .rst      (1'b0),
        .outclk_0 (clk_12m),
        .outclk_1 (clk_1m),
        .locked   (pll_locked)
    );

    // -------------------------------------------------------------------------
    // 2. Per-Domain Reset Bridges (Async Assert on !(KEY[0] & pll_locked), Sync Release)
    // -------------------------------------------------------------------------
    wire async_rst_n = KEY[0] & pll_locked;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [1:0] rst_50_sync;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [1:0] rst_12m_sync;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [1:0] rst_1m_sync;

    always @(posedge CLOCK_50 or negedge async_rst_n) begin
        if (!async_rst_n) rst_50_sync <= 2'b00;
        else              rst_50_sync <= {rst_50_sync[0], 1'b1};
    end
    wire rst_50_n = rst_50_sync[1];

    always @(posedge clk_12m or negedge async_rst_n) begin
        if (!async_rst_n) rst_12m_sync <= 2'b00;
        else              rst_12m_sync <= {rst_12m_sync[0], 1'b1};
    end
    wire rst_12m_n = rst_12m_sync[1];

    always @(posedge clk_1m or negedge async_rst_n) begin
        if (!async_rst_n) rst_1m_sync <= 2'b00;
        else              rst_1m_sync <= {rst_1m_sync[0], 1'b1};
    end
    wire rst_1m_n = rst_1m_sync[1];

    // -------------------------------------------------------------------------
    // 3. CLOCK_50 Domain: Input Synchronizers, Button Debouncers & Control
    // -------------------------------------------------------------------------
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [9:0] sw_sync1;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [9:0] sw_sync2;
    reg [3:0] sw_addr_prev;
    reg       sw_rw_prev;
    reg [1:0] sw_settle_cnt;
    wire      sw_settled = (sw_settle_cnt == 2'd3);

    wire go_pulse_50;
    wire latch_pulse_50;
    wire fault_arm_pulse_50;

    debouncer #(
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .IDLE_STATE      (1'b1)
    ) u_deb_go (
        .clk           (CLOCK_50),
        .rst_n         (rst_50_n),
        .i_btn         (KEY[1]),
        .o_btn         (),
        .o_press_pulse (go_pulse_50)
    );

    debouncer #(
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .IDLE_STATE      (1'b1)
    ) u_deb_latch (
        .clk           (CLOCK_50),
        .rst_n         (rst_50_n),
        .i_btn         (KEY[2]),
        .o_btn         (),
        .o_press_pulse (latch_pulse_50)
    );

    debouncer #(
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .IDLE_STATE      (1'b1)
    ) u_deb_fault (
        .clk           (CLOCK_50),
        .rst_n         (rst_50_n),
        .i_btn         (KEY[3]),
        .o_btn         (),
        .o_press_pulse (fault_arm_pulse_50)
    );

    // -------------------------------------------------------------------------
    // 4. Inter-Domain Signals (Declared upfront for clean forward references)
    // -------------------------------------------------------------------------
    // 12 MHz Master <-> Slave wires
    wire       sclk;
    wire       cs_n;
    wire       mosi;
    wire       miso_slave;
    wire       miso_bus;
    wire       busy_12m;
    wire       done_12m;
    wire [7:0] rdata_12m;
    wire       valid_12m;
    wire       crc_err_12m;
    wire [3:0] retry_cnt_12m;
    wire [2:0] master_state;
    wire       slave_cmd_tog;

    // CLOCK_50 -> clk_12m CDC control signals
    reg        cmd_req_tog_50;
    reg        cmd_rw_hold_50;
    reg [3:0]  cmd_addr_hold_50;
    reg [7:0]  cmd_wdata_hold_50;
    reg        fault_arm_tog_50;

    // clk_12m -> CLOCK_50 CDC feedback signals
    reg        cmd_ack_tog_12m;
    reg        rsp_done_tog_12m;
    reg        rsp_valid_hold_12m;
    reg        rsp_crc_err_hold_12m;
    reg [3:0]  rsp_retry_cnt_hold_12m;
    reg [7:0]  rsp_rdata_hold_12m;
    reg        inj_once_12m;

    // Synchronizers in CLOCK_50
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_ack_sync1_50;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_ack_sync2_50;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg rsp_done_sync1_50;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg rsp_done_sync2_50;
    reg                          rsp_done_prev_50;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg inj_once_sync1_50;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg inj_once_sync2_50;


    reg        tx_busy_50;
    wire       cmd_cdc_pending_50 = (cmd_req_tog_50 != cmd_ack_sync2_50);
    wire       tx_active_50       = tx_busy_50 | cmd_cdc_pending_50;
    wire       done_pulse_50      = rsp_done_sync2_50 ^ rsp_done_prev_50;

    // User UI state in CLOCK_50
    reg [7:0] wdata_latched;
    reg       preview_mode;
    reg       last_rw_50;
    reg [3:0] last_addr_50;
    reg [7:0] last_wdata_50;
    reg       valid_50;
    reg       crc_err_50;
    reg [3:0] retry_cnt_50;
    reg [7:0] rdata_50;
    reg [24:0] hb_cnt;

    wire sw_ui_changed_50 = sw_settled &&
                            ((sw_sync2[3:0] != sw_addr_prev) ||
                             (sw_sync2[8]   != sw_rw_prev));

    always @(posedge CLOCK_50 or negedge rst_50_n) begin
        if (!rst_50_n) begin
            sw_sync1          <= 10'd0;
            sw_sync2          <= 10'd0;
            sw_addr_prev      <= 4'd0;
            sw_rw_prev        <= 1'b0;
            sw_settle_cnt     <= 2'd0;

            cmd_ack_sync1_50  <= 1'b0;
            cmd_ack_sync2_50  <= 1'b0;
            tx_busy_50        <= 1'b1; // Auto-boot runs immediately upon reset release
            rsp_done_sync1_50 <= 1'b0;
            rsp_done_sync2_50 <= 1'b0;
            rsp_done_prev_50  <= 1'b0;
            inj_once_sync1_50 <= 1'b0;
            inj_once_sync2_50 <= 1'b0;

            cmd_req_tog_50    <= 1'b0;
            cmd_rw_hold_50    <= 1'b1;
            cmd_addr_hold_50  <= BOOT_ADDR;
            cmd_wdata_hold_50 <= 8'h00;
            fault_arm_tog_50  <= 1'b0;

            wdata_latched     <= 8'h00;
            preview_mode      <= 1'b0;
            last_rw_50        <= 1'b1;
            last_addr_50      <= BOOT_ADDR;
            last_wdata_50     <= 8'h00;

            valid_50          <= 1'b0;
            crc_err_50        <= 1'b0;
            retry_cnt_50      <= 4'd0;
            rdata_50          <= 8'h00;
            hb_cnt            <= 25'd0;
        end else begin
            // Input & status synchronizers
            sw_sync1          <= SW;
            sw_sync2          <= sw_sync1;
            sw_addr_prev      <= sw_sync2[3:0];
            sw_rw_prev        <= sw_sync2[8];
            if (!sw_settled) begin
                sw_settle_cnt <= sw_settle_cnt + 2'd1;
            end

            cmd_ack_sync1_50  <= cmd_ack_tog_12m;
            cmd_ack_sync2_50  <= cmd_ack_sync1_50;
            rsp_done_sync1_50 <= rsp_done_tog_12m;
            rsp_done_sync2_50 <= rsp_done_sync1_50;
            rsp_done_prev_50  <= rsp_done_sync2_50;
            inj_once_sync1_50 <= inj_once_12m;
            inj_once_sync2_50 <= inj_once_sync1_50;

            hb_cnt            <= hb_cnt + 25'd1;

            // KEY[2]: Latch write data from SW[7:0]
            if (latch_pulse_50) begin
                wdata_latched <= sw_sync2[7:0];
            end

            // KEY[3]: Arm single-shot transient fault (attempt 0 only)
            if (fault_arm_pulse_50) begin
                fault_arm_tog_50 <= ~fault_arm_tog_50;
            end

            // KEY[1]: Launch runtime SPI transaction when idle & CDC clear
            if (go_pulse_50 && !tx_active_50) begin
                cmd_rw_hold_50    <= sw_sync2[8];
                cmd_addr_hold_50  <= sw_sync2[3:0];
                cmd_wdata_hold_50 <= wdata_latched;
                cmd_req_tog_50    <= ~cmd_req_tog_50;

                last_rw_50        <= sw_sync2[8];
                last_addr_50      <= sw_sync2[3:0];
                last_wdata_50     <= wdata_latched;

                tx_busy_50        <= 1'b1;
                valid_50          <= 1'b0;
                crc_err_50        <= 1'b0;
                retry_cnt_50      <= 4'd0;
            end

            // Transaction completion from clk_12m CDC (updates status & clears busy atomically)
            if (done_pulse_50) begin
                tx_busy_50   <= 1'b0;
                valid_50     <= rsp_valid_hold_12m;
                crc_err_50   <= rsp_crc_err_hold_12m;
                retry_cnt_50 <= rsp_retry_cnt_hold_12m;
                rdata_50     <= rsp_rdata_hold_12m;
                preview_mode <= 1'b0;
            end else if (latch_pulse_50 || (sw_ui_changed_50 && !tx_active_50)) begin
                preview_mode <= 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 5. clk_12m Domain: CDC Receivers, Master Trigger & Fault Injection
    // -------------------------------------------------------------------------
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_req_sync1_12m;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg cmd_req_sync2_12m;
    reg                          cmd_req_prev_12m;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg fault_arm_sync1_12m;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg fault_arm_sync2_12m;
    reg                          fault_arm_prev_12m;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg fault_cont_sync1_12m;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg fault_cont_sync2_12m;

    reg       start_12m;
    reg       cmd_rw_12m;
    reg [3:0] cmd_addr_12m;
    reg [7:0] cmd_wdata_12m;

    reg       sclk_d_12m;
    reg [4:0] sclk_fall_cnt_12m;
    reg       in_frame2_prev_12m;

    wire cmd_req_edge_12m   = cmd_req_sync2_12m   ^ cmd_req_prev_12m;
    wire fault_arm_edge_12m = fault_arm_sync2_12m ^ fault_arm_prev_12m;
    wire fault_cont_12m     = fault_cont_sync2_12m;
    wire in_frame2_12m      = (master_state == MASTER_ST_RX_RSP);
    wire inj_once_clear_12m = in_frame2_prev_12m && !in_frame2_12m && (retry_cnt_12m == 4'd0);

    always @(posedge clk_12m or negedge rst_12m_n) begin
        if (!rst_12m_n) begin
            cmd_req_sync1_12m      <= 1'b0;
            cmd_req_sync2_12m      <= 1'b0;
            cmd_req_prev_12m       <= 1'b0;
            fault_arm_sync1_12m    <= 1'b0;
            fault_arm_sync2_12m    <= 1'b0;
            fault_arm_prev_12m     <= 1'b0;
            fault_cont_sync1_12m   <= 1'b0;
            fault_cont_sync2_12m   <= 1'b0;

            start_12m              <= 1'b0;
            cmd_rw_12m             <= 1'b1;
            cmd_addr_12m           <= BOOT_ADDR;
            cmd_wdata_12m          <= 8'h00;

            cmd_ack_tog_12m        <= 1'b0;
            rsp_done_tog_12m       <= 1'b0;
            rsp_valid_hold_12m     <= 1'b0;
            rsp_crc_err_hold_12m   <= 1'b0;
            rsp_retry_cnt_hold_12m <= 4'd0;
            rsp_rdata_hold_12m     <= 8'h00;

            inj_once_12m           <= 1'b0;
            sclk_d_12m             <= 1'b0;
            sclk_fall_cnt_12m      <= 5'd0;
            in_frame2_prev_12m     <= 1'b0;
        end else begin
            // CDC synchronizers into clk_12m
            cmd_req_sync1_12m    <= cmd_req_tog_50;
            cmd_req_sync2_12m    <= cmd_req_sync1_12m;
            cmd_req_prev_12m     <= cmd_req_sync2_12m;

            fault_arm_sync1_12m  <= fault_arm_tog_50;
            fault_arm_sync2_12m  <= fault_arm_sync1_12m;
            fault_arm_prev_12m   <= fault_arm_sync2_12m;

            fault_cont_sync1_12m <= sw_sync2[9];
            fault_cont_sync2_12m <= fault_cont_sync1_12m;

            // Default 1-cycle start pulse
            start_12m <= 1'b0;
            if (cmd_req_edge_12m) begin
                start_12m     <= 1'b1;
                cmd_rw_12m    <= cmd_rw_hold_50;
                cmd_addr_12m  <= cmd_addr_hold_50;
                cmd_wdata_12m <= cmd_wdata_hold_50;
            end

            // Acknowledge command CDC only after spi_master enters busy state
            // so CLOCK_50 never observes a busy==0 / pending==0 gap.
            if ((cmd_ack_tog_12m != cmd_req_sync2_12m) && !cmd_req_edge_12m && busy_12m) begin
                cmd_ack_tog_12m <= cmd_req_sync2_12m;
            end

            // Capture completion bundle statically for CLOCK_50 MCP CDC
            if (done_12m) begin
                rsp_valid_hold_12m     <= valid_12m;
                rsp_crc_err_hold_12m   <= crc_err_12m;
                rsp_retry_cnt_hold_12m <= retry_cnt_12m;
                rsp_rdata_hold_12m     <= rdata_12m;
                rsp_done_tog_12m       <= ~rsp_done_tog_12m;
            end

            // Single-shot fault arm / auto-clear after attempt 0 Frame 2
            if (fault_arm_edge_12m) begin
                inj_once_12m <= 1'b1;
            end else if (inj_once_clear_12m) begin
                inj_once_12m <= 1'b0;
            end

            // Count falling SCLK edges within active cs_n frame to locate bit 0
            sclk_d_12m         <= sclk;
            in_frame2_prev_12m <= in_frame2_12m;
            if (cs_n) begin
                sclk_fall_cnt_12m <= 5'd0;
            end else if (sclk_d_12m && !sclk) begin
                if (sclk_fall_cnt_12m < 5'd16) begin
                    sclk_fall_cnt_12m <= sclk_fall_cnt_12m + 5'd1;
                end
            end
        end
    end

    // Inject bit-0 flip on MISO during Frame 2 (rx_mode)
    wire fault_bit0_win_12m = in_frame2_12m && !cs_n && (sclk_fall_cnt_12m == 5'd15);
    wire fault_once_win_12m = inj_once_12m && (retry_cnt_12m == 4'd0);
    wire fault_xor_12m      = fault_bit0_win_12m && (fault_cont_12m || fault_once_win_12m);
    assign miso_bus         = miso_slave ^ fault_xor_12m;

    // -------------------------------------------------------------------------
    // 6. SPI Master (12 MHz) & SPI Slave (1 MHz)
    // -------------------------------------------------------------------------
    spi_master #(
        .BOOT_ADDR        (BOOT_ADDR),
        .MAX_RETRIES      (MAX_RETRIES),
        .CSS_CYCLES       (7'd12),
        .CSH_CYCLES       (7'd12),
        .WAIT_PROC_CYCLES (7'd72)
    ) u_spi_master (
        .clk         (clk_12m),
        .rst_n       (rst_12m_n),
        .i_start     (start_12m),
        .i_rw        (cmd_rw_12m),
        .i_addr      (cmd_addr_12m),
        .i_wdata     (cmd_wdata_12m),
        .miso        (miso_bus),
        .sclk        (sclk),
        .cs_n        (cs_n),
        .mosi        (mosi),
        .o_busy      (busy_12m),
        .o_done      (done_12m),
        .o_rdata     (rdata_12m),
        .o_valid     (valid_12m),
        .o_crc_err   (crc_err_12m),
        .o_retry_cnt (retry_cnt_12m),
        .o_fsm_state (master_state)
    );

    spi_slave #(
        .INIT_TRIM (INIT_TRIM)
    ) u_spi_slave (
        .clk_1m    (clk_1m),
        .rst_n     (rst_1m_n),
        .sclk      (sclk),
        .cs_n      (cs_n),
        .mosi      (mosi),
        .miso      (miso_slave),
        .o_cmd_tog (slave_cmd_tog)
    );

    // -------------------------------------------------------------------------
    // 7. Context-Aware 7-Segment Display Multiplexing & LED / GPIO Outputs
    // -------------------------------------------------------------------------
    reg [4:0] hex5_code;
    reg [4:0] hex4_code;
    reg [4:0] hex3_code;
    reg [4:0] hex2_code;
    wire [4:0] hex1_code = CODE_BLANK;
    wire [4:0] hex0_code = CODE_BLANK;

    always @(*) begin
        if (preview_mode) begin
            hex5_code = sw_sync2[8] ? CODE_R : CODE_W;
            hex4_code = {1'b0, sw_sync2[3:0]};
            hex3_code = sw_sync2[8] ? CODE_BLANK : {1'b0, wdata_latched[7:4]};
            hex2_code = sw_sync2[8] ? CODE_BLANK : {1'b0, wdata_latched[3:0]};
        end else begin
            hex5_code = crc_err_50 ? CODE_E : CODE_D;
            hex4_code = {1'b0, last_addr_50};
            hex3_code = last_rw_50 ? {1'b0, rdata_50[7:4]} : {1'b0, last_wdata_50[7:4]};
            hex2_code = last_rw_50 ? {1'b0, rdata_50[3:0]} : {1'b0, last_wdata_50[3:0]};
        end
    end

    seven_seg_hex #(.COMMON_ANODE(1)) u_hex5 (.i_code(hex5_code), .o_seg(HEX5));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex4 (.i_code(hex4_code), .o_seg(HEX4));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex3 (.i_code(hex3_code), .o_seg(HEX3));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex2 (.i_code(hex2_code), .o_seg(HEX2));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex1 (.i_code(hex1_code), .o_seg(HEX1));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex0 (.i_code(hex0_code), .o_seg(HEX0));

    wire fault_active_50 = sw_sync2[9] | inj_once_sync2_50;

    assign LEDR[0]   = valid_50;
    assign LEDR[1]   = crc_err_50;
    assign LEDR[2]   = tx_busy_50;
    assign LEDR[3]   = sw_sync2[8];
    assign LEDR[7:4] = retry_cnt_50;
    assign LEDR[8]   = fault_active_50;
    assign LEDR[9]   = hb_cnt[24];

    assign GPIO[0]   = sclk;
    assign GPIO[1]   = cs_n;
    assign GPIO[2]   = mosi;
    assign GPIO[3]   = miso_bus;

    // -------------------------------------------------------------------------
    // 8. Signal Tap II Clock Activity Probes (12 MHz & 1 MHz Domain Heartbeats)
    // -------------------------------------------------------------------------
    (* keep = 1, preserve = 1, noprune = 1 *) reg probe_clk_12m_tog;
    (* keep = 1, preserve = 1, noprune = 1 *) reg probe_clk_1m_tog;

    always @(posedge clk_12m or negedge rst_12m_n) begin
        if (!rst_12m_n) probe_clk_12m_tog <= 1'b0;
        else            probe_clk_12m_tog <= ~probe_clk_12m_tog;
    end

    always @(posedge clk_1m or negedge rst_1m_n) begin
        if (!rst_1m_n) probe_clk_1m_tog <= 1'b0;
        else           probe_clk_1m_tog <= ~probe_clk_1m_tog;
    end

endmodule
