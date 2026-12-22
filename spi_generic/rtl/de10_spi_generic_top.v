// =============================================================================
// Module      : de10_spi_generic_top
// Project     : spi_generic  (DE10-Standard, Cyclone V 5CSXFC6D6F31C6)
// Description : spi_fpga rebuilt on the generic SPI IP (Refactor/rtl).
//
//   What changed against spi_fpga
//     * Full duplex: every frame carries data both ways; no 6 us WAIT_PROC.
//     * PHY / protocol split: spi_ip_master + spi_gen_master_ctrl on the
//       master, spi_ip_slave + spi_gen_slave_core on the slave.
//     * One CRC module (crc_parallel) used by both sides.
//     * valid/ready on the command path: a command is queued, never dropped.
//     * SPI mode is a parameter (0..3); master and slave always get the same.
//     * Two chip selects. The slave releases MISO (high-Z) when deselected,
//       so the MISO pin is a real shared bus with a weak pull-up. CS1 goes to
//       an empty GPIO slot: selecting it shows what "no slave" looks like.
//     * A reset bridge per clock domain; every flop uses the bridged reset.
//     * SCLK is now plain data (the slave oversamples it): no generated
//       clock, no multicycle paths.
//
//   Clocks
//     clk_12m  (PLL outclk_0) : UI + master  (SCLK = 12 MHz / (2*SCLK_DIV))
//     CLOCK_50 (board)        : slave, like a separate chip with its own clock
//
//   Board
//     KEY0 reset (+ boot read of address F)   KEY1 go (queue a command)
//     KEY2 latch SW[7:0] as write data         KEY3 one-shot MISO fault
//     SW[3:0] address   SW8 1 = read / 0 = write   SW9 target slave (0 / 1)
//     HEX5 d/E/r/W  HEX4 address  HEX3..2 data  HEX1 SPI mode  HEX0 target
//     LEDR0 ok  LEDR1 error  LEDR2 busy  LEDR3 SW8  LEDR7:4 retries
//     LEDR8 fault armed  LEDR9 heartbeat
//     GPIO_0[0..4] = SCLK, CS0_n, MOSI, MISO (shared bus), CS1_n
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module de10_spi_generic_top #(
    parameter integer DEBOUNCE_CYCLES = 120_000, // 10 ms @ 12 MHz; small in the TB
    parameter integer SPI_MODE        = 0,       // 0..3 = {CPOL, CPHA}
    parameter integer LSB_FIRST       = 0,
    parameter integer SCLK_DIV        = 12,      // SCLK half period, 12 MHz clocks -> 500 kHz
    parameter [3:0]   BOOT_ADDR       = 4'hF,
    parameter [7:0]   INIT_TRIM       = 8'h23,
    parameter integer MAX_RETRIES     = 3
) (
    input  wire       CLOCK_50,
    input  wire [3:0] KEY,
    input  wire [9:0] SW,
    output wire [9:0] LEDR,
    output wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    output wire       SPI_SCLK,   // GPIO_0[0]
    output wire       SPI_CS0_N,  // GPIO_0[1]
    output wire       SPI_MOSI,   // GPIO_0[2]
    inout  wire       SPI_MISO,   // GPIO_0[3]  shared, tri-state, weak pull-up
    output wire       SPI_CS1_N   // GPIO_0[4]  empty slot for a second slave
);

    generate
        if ((SPI_MODE < 0) || (SPI_MODE > 3)) begin : g_bad_mode
            de10_spi_generic_top__PARAM_ERROR__SPI_MODE_must_be_0_to_3 u_param_error ();
        end
    endgenerate

    localparam integer CPOL = (SPI_MODE >> 1) & 1;
    localparam integer CPHA = SPI_MODE & 1;

    localparam [4:0] CODE_D     = 5'h10;
    localparam [4:0] CODE_R     = 5'h11;
    localparam [4:0] CODE_W     = 5'h12;
    localparam [4:0] CODE_E     = 5'h13;
    localparam [4:0] CODE_BLANK = 5'h1F;

    // =========================================================================
    // 1. Clocks and reset bridges
    // =========================================================================
    wire clk_12m;
    wire pll_locked;

    spi_pll u_pll (
        .refclk   (CLOCK_50),
        .rst      (1'b0),
        .outclk_0 (clk_12m),
        .outclk_1 (),            // 1 MHz output not used in this design
        .locked   (pll_locked)
    );

    wire rst_m_n;   // master + UI domain (12 MHz)
    wire rst_s_n;   // slave domain (50 MHz)

    reset_bridge u_rst_m (.clk(clk_12m),  .arst_n(KEY[0] & pll_locked), .rst_n_out(rst_m_n));
    reset_bridge u_rst_s (.clk(CLOCK_50), .arst_n(KEY[0]),              .rst_n_out(rst_s_n));

    // =========================================================================
    // 2. UI (12 MHz): switches, keys, command register
    // =========================================================================
    wire [9:0] sw_s;

    spi_ip_sync #(.WIDTH(10), .STAGES(2), .RST_VAL(10'd0)) u_sw_sync (
        .clk (clk_12m), .rst_n (rst_m_n), .d (SW), .q (sw_s)
    );

    wire go_p, latch_p, fault_p;

    debouncer #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES), .IDLE_STATE(1'b1)) u_deb_go (
        .clk(clk_12m), .rst_n(rst_m_n), .i_btn(KEY[1]), .o_btn(), .o_press_pulse(go_p));
    debouncer #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES), .IDLE_STATE(1'b1)) u_deb_latch (
        .clk(clk_12m), .rst_n(rst_m_n), .i_btn(KEY[2]), .o_btn(), .o_press_pulse(latch_p));
    debouncer #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES), .IDLE_STATE(1'b1)) u_deb_fault (
        .clk(clk_12m), .rst_n(rst_m_n), .i_btn(KEY[3]), .o_btn(), .o_press_pulse(fault_p));

    // Command register (the producer side of valid/ready). Reset loads the
    // boot read, so boot is just the first command, not a special state.
    reg        cmd_valid;
    reg        cmd_rw;
    reg  [3:0] cmd_addr;
    reg  [7:0] cmd_wdata;
    reg        cmd_cs;
    wire       cmd_ready;
    wire       cmd_fire = cmd_valid & cmd_ready;

    // What is on the wire now / was last done (for the display)
    reg        act_cs;      // drives cfg_cs_sel: only changes between commands
    reg        last_rw;
    reg  [3:0] last_addr;
    reg  [7:0] last_wdata;
    reg        last_cs;

    reg  [7:0] wdata_latched;
    reg        preview;
    reg        res_ok_q, res_err_q;
    reg  [7:0] res_data_q;
    reg  [3:0] res_retries_q;
    reg  [23:0] hb;
    reg  [3:0] sw_addr_d;
    reg        sw_rw_d, sw_cs_d;

    wire       res_valid, res_ok;
    wire [7:0] res_rdata;
    wire [3:0] res_retries;
    wire       ctrl_busy;

    wire sw_moved = (sw_s[3:0] != sw_addr_d) || (sw_s[8] != sw_rw_d) || (sw_s[9] != sw_cs_d);

    always @(posedge clk_12m or negedge rst_m_n) begin
        if (!rst_m_n) begin
            cmd_valid     <= 1'b1;          // boot read
            cmd_rw        <= 1'b1;
            cmd_addr      <= BOOT_ADDR;
            cmd_wdata     <= 8'h00;
            cmd_cs        <= 1'b0;
            act_cs        <= 1'b0;
            last_rw       <= 1'b1;
            last_addr     <= BOOT_ADDR;
            last_wdata    <= 8'h00;
            last_cs       <= 1'b0;
            wdata_latched <= 8'h00;
            preview       <= 1'b0;
            res_ok_q      <= 1'b0;
            res_err_q     <= 1'b0;
            res_data_q    <= 8'h00;
            res_retries_q <= 4'd0;
            hb            <= 24'd0;
            sw_addr_d     <= 4'h0;
            sw_rw_d       <= 1'b0;
            sw_cs_d       <= 1'b0;
        end else begin
            hb        <= hb + 24'd1;
            sw_addr_d <= sw_s[3:0];
            sw_rw_d   <= sw_s[8];
            sw_cs_d   <= sw_s[9];

            if (latch_p)
                wdata_latched <= sw_s[7:0];

            // KEY1: queue a command. It waits in cmd_* until the controller
            // takes it, even if the controller is busy (nothing is dropped).
            // Only one command can wait; a press while one is already
            // waiting has nothing new to add and is not stored twice.
            if (go_p && !cmd_valid) begin
                cmd_valid <= 1'b1;
                cmd_rw    <= sw_s[8];
                cmd_addr  <= sw_s[3:0];
                cmd_wdata <= wdata_latched;
                cmd_cs    <= sw_s[9];
            end else if (cmd_fire) begin
                cmd_valid <= 1'b0;
            end

            if (cmd_fire) begin
                act_cs     <= cmd_cs;
                last_rw    <= cmd_rw;
                last_addr  <= cmd_addr;
                last_wdata <= cmd_wdata;
                last_cs    <= cmd_cs;
                res_ok_q   <= 1'b0;
                res_err_q  <= 1'b0;
            end

            if (res_valid) begin
                res_ok_q      <= res_ok;
                res_err_q     <= ~res_ok;
                res_data_q    <= res_rdata;
                res_retries_q <= res_retries;
                preview       <= 1'b0;
            end else if (latch_p || (sw_moved && !ctrl_busy && !cmd_valid)) begin
                preview <= 1'b1;
            end
        end
    end

    // =========================================================================
    // 3. Master: protocol layer + generic PHY (12 MHz)
    // =========================================================================
    wire        phy_tx_valid, phy_tx_ready, phy_tx_last;
    wire [15:0] phy_tx_data;
    wire        phy_rx_valid;
    wire [15:0] phy_rx_data;
    wire        answer_frame;

    spi_gen_master_ctrl #(.MAX_RETRIES(MAX_RETRIES)) u_ctrl (
        .clk          (clk_12m),
        .rst_n        (rst_m_n),
        .cmd_valid    (cmd_valid),
        .cmd_ready    (cmd_ready),
        .cmd_rw       (cmd_rw),
        .cmd_addr     (cmd_addr),
        .cmd_wdata    (cmd_wdata),
        .res_valid    (res_valid),
        .res_ok       (res_ok),
        .res_rdata    (res_rdata),
        .res_retries  (res_retries),
        .busy         (ctrl_busy),
        .answer_frame (answer_frame),
        .phy_tx_valid (phy_tx_valid),
        .phy_tx_ready (phy_tx_ready),
        .phy_tx_data  (phy_tx_data),
        .phy_tx_last  (phy_tx_last),
        .phy_rx_valid (phy_rx_valid),
        .phy_rx_data  (phy_rx_data)
    );

    wire       sclk, mosi;
    wire [1:0] cs_n;
    wire       miso_m;      // what the master samples (pin + optional fault)

    spi_ip_master #(
        .DATA_WIDTH (16),
        .NUM_CS     (2),
        .DIV_W      (8),
        .CS_SETUP   (12),
        .CS_HOLD    (12),
        .CS_IDLE    (12),
        .MISO_DLY   (0)
    ) u_phy_m (
        .clk           (clk_12m),
        .rst_n         (rst_m_n),
        .cfg_cpol      (CPOL[0]),
        .cfg_cpha      (CPHA[0]),
        .cfg_lsb_first (LSB_FIRST[0]),
        .cfg_sclk_div  (SCLK_DIV[7:0]),
        .cfg_cs_sel    (act_cs),
        .tx_valid      (phy_tx_valid),
        .tx_ready      (phy_tx_ready),
        .tx_data       (phy_tx_data),
        .tx_last       (phy_tx_last),
        .rx_valid      (phy_rx_valid),
        .rx_data       (phy_rx_data),
        .busy          (),
        .done          (),
        .spi_sclk      (sclk),
        .spi_mosi      (mosi),
        .spi_miso      (miso_m),
        .spi_cs_n      (cs_n)
    );

    // =========================================================================
    // 4. Slave: generic PHY + protocol layer (50 MHz, its own clock)
    // =========================================================================
    wire        s_rx_valid;
    wire [15:0] s_rx_data;
    wire        s_tx_valid, s_tx_ready;
    wire [15:0] s_tx_data;
    wire        s_miso, s_miso_oe;

    spi_ip_slave #(
        .DATA_WIDTH  (16),
        .CPOL        (CPOL),
        .CPHA        (CPHA),
        .LSB_FIRST   (LSB_FIRST),
        .SYNC_STAGES (2),
        .TX_DEFAULT  (16'hFFFF)
    ) u_phy_s (
        .clk         (CLOCK_50),
        .rst_n       (rst_s_n),
        .spi_sclk    (sclk),
        .spi_cs_n    (cs_n[0]),
        .spi_mosi    (mosi),
        .spi_miso    (s_miso),
        .spi_miso_oe (s_miso_oe),
        .tx_valid    (s_tx_valid),
        .tx_ready    (s_tx_ready),
        .tx_data     (s_tx_data),
        .rx_valid    (s_rx_valid),
        .rx_data     (s_rx_data),
        .cs_active   (),
        .frame_start (),
        .frame_end   (),
        .tx_underrun (),
        .rx_partial  ()
    );

    spi_gen_slave_core #(.INIT_TRIM(INIT_TRIM)) u_core_s (
        .clk      (CLOCK_50),
        .rst_n    (rst_s_n),
        .rx_valid (s_rx_valid),
        .rx_data  (s_rx_data),
        .tx_valid (s_tx_valid),
        .tx_ready (s_tx_ready),
        .tx_data  (s_tx_data),
        .cmd_done (),
        .cmd_bad  ()
    );

    // =========================================================================
    // 5. Pins: the MISO pin is the shared bus
    // =========================================================================
    assign SPI_SCLK  = sclk;
    assign SPI_CS0_N = cs_n[0];
    assign SPI_CS1_N = cs_n[1];
    assign SPI_MOSI  = mosi;
    assign SPI_MISO  = s_miso_oe ? s_miso : 1'bz;   // released when CS0_n is high

    // =========================================================================
    // 6. One-shot fault (KEY3): flip the LAST bit the master samples in the
    //    next answer frame. Edges are counted on the master's own SCLK
    //    register, so it works in every SPI mode.
    // =========================================================================
    localparam SMP_RISE = (CPOL == CPHA);   // modes 0 and 3 sample on rising SCLK

    reg       sclk_d;
    reg [4:0] smp_cnt;
    reg       fault_armed;
    reg       fault_used;

    wire cs_low   = ~(&cs_n);
    wire smp_seen = cs_low & (SMP_RISE ? (sclk & ~sclk_d) : (~sclk & sclk_d));
    wire flip     = fault_armed & answer_frame & cs_low & (smp_cnt == 5'd15);

    always @(posedge clk_12m or negedge rst_m_n) begin
        if (!rst_m_n) begin
            sclk_d      <= CPOL[0];
            smp_cnt     <= 5'd0;
            fault_armed <= 1'b0;
            fault_used  <= 1'b0;
        end else begin
            sclk_d <= sclk;
            if (!cs_low)
                smp_cnt <= 5'd0;
            else if (smp_seen && (smp_cnt != 5'd16))
                smp_cnt <= smp_cnt + 5'd1;

            if (fault_p)
                fault_armed <= 1'b1;
            if (flip)
                fault_used <= 1'b1;
            if (!cs_low && fault_used) begin   // frame over: disarm
                fault_armed <= 1'b0;
                fault_used  <= 1'b0;
            end
        end
    end

    assign miso_m = SPI_MISO ^ flip;

    // =========================================================================
    // 7. Display and LEDs
    // =========================================================================
    reg [4:0] h5, h4, h3, h2, h1, h0;

    always @(*) begin
        h1 = {3'b000, SPI_MODE[1:0]};
        if (preview) begin
            h5 = sw_s[8] ? CODE_R : CODE_W;
            h4 = {1'b0, sw_s[3:0]};
            h3 = sw_s[8] ? CODE_BLANK : {1'b0, wdata_latched[7:4]};
            h2 = sw_s[8] ? CODE_BLANK : {1'b0, wdata_latched[3:0]};
            h0 = {4'b0000, sw_s[9]};
        end else begin
            h5 = res_err_q ? CODE_E : CODE_D;
            h4 = {1'b0, last_addr};
            h3 = {1'b0, (last_rw ? res_data_q[7:4] : last_wdata[7:4])};
            h2 = {1'b0, (last_rw ? res_data_q[3:0] : last_wdata[3:0])};
            h0 = {4'b0000, last_cs};
        end
    end

    seven_seg_hex #(.COMMON_ANODE(1)) u_hex5 (.i_code(h5), .o_seg(HEX5));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex4 (.i_code(h4), .o_seg(HEX4));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex3 (.i_code(h3), .o_seg(HEX3));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex2 (.i_code(h2), .o_seg(HEX2));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex1 (.i_code(h1), .o_seg(HEX1));
    seven_seg_hex #(.COMMON_ANODE(1)) u_hex0 (.i_code(h0), .o_seg(HEX0));

    assign LEDR[0]   = res_ok_q;
    assign LEDR[1]   = res_err_q;
    assign LEDR[2]   = ctrl_busy | cmd_valid;
    assign LEDR[3]   = sw_s[8];
    assign LEDR[7:4] = res_retries_q;
    assign LEDR[8]   = fault_armed;
    assign LEDR[9]   = hb[23];

endmodule

`default_nettype wire
