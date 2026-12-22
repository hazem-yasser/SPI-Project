// =============================================================================
// Testbench   : tb_spi_regs
// Description : spi_ip_master writes and reads back the example register-file
//               slave (examples/spi_regs_slave.v). The slave clock runs at only
//               ~8.8x SCLK and is unrelated to the master clock, so the
//               "reply in the next byte" path is exercised near its limit.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_spi_regs;

    reg mclk = 1'b0;  always #5.0   mclk = ~mclk;   // 100 MHz master
    reg sclk_ = 1'b0; always #9.09  sclk_ = ~sclk_; // 55 MHz slave (SCLK = 6.25 MHz)
    reg rst_n = 1'b0;

    reg         tx_valid = 1'b0, tx_last = 1'b0;
    reg  [7:0]  tx_data  = 8'h00;
    wire        tx_ready, rx_valid, busy, done;
    wire [7:0]  rx_data;
    wire        sclk, mosi, miso, miso_oe;
    wire [0:0]  cs_n;
    wire [127:0] regs_flat;
    wire        reg_wr;
    wire [3:0]  reg_wr_addr;

    spi_ip_master #(.DATA_WIDTH(8), .NUM_CS(1), .CS_SETUP(2), .CS_HOLD(2), .CS_IDLE(4)) u_m (
        .clk(mclk), .rst_n(rst_n),
        .cfg_cpol(1'b0), .cfg_cpha(1'b0), .cfg_lsb_first(1'b0), .cfg_sclk_div(8'd8), .cfg_cs_sel(1'b0),
        .tx_valid(tx_valid), .tx_ready(tx_ready), .tx_data(tx_data), .tx_last(tx_last),
        .rx_valid(rx_valid), .rx_data(rx_data), .busy(busy), .done(done),
        .spi_sclk(sclk), .spi_mosi(mosi), .spi_miso(miso), .spi_cs_n(cs_n)
    );

    spi_regs_slave u_s (
        .clk(sclk_), .rst_n(rst_n),
        .spi_sclk(sclk), .spi_cs_n(cs_n[0]), .spi_mosi(mosi), .spi_miso(miso), .spi_miso_oe(miso_oe),
        .regs_flat(regs_flat), .reg_wr(reg_wr), .reg_wr_addr(reg_wr_addr)
    );

    // Received words of the last burst
    reg [7:0] rx_buf [0:31];
    integer   rx_n = 0;
    always @(posedge mclk) if (rx_valid) begin rx_buf[rx_n] = rx_data; rx_n = rx_n + 1; end

    integer errors = 0;
    integer k, a, n, t;
    reg [7:0] shadow [0:15];
    reg [7:0] bytes  [0:31];

    task burst;                       // send bytes[0..n-1] in one CS frame
        input integer n_b;
        begin
            rx_n = 0;
            for (k = 0; k < n_b; k = k + 1) begin
                tx_valid <= 1'b1; tx_data <= bytes[k]; tx_last <= (k == n_b - 1);
                @(posedge mclk);
                while (!tx_ready) @(posedge mclk);
                tx_valid <= 1'b0;
            end
            @(posedge mclk);
            while (busy) @(posedge mclk);
        end
    endtask

    initial begin
        for (a = 0; a < 16; a = a + 1) shadow[a] = 8'h00;
        #1003 rst_n = 1'b1;
        #1000;

        for (t = 0; t < 60; t = t + 1) begin
            a = {$random} % 16;
            n = 1 + ({$random} % 6);
            if (t % 2 == 0) begin
                // ---- write n registers starting at a (address wraps at 16)
                bytes[0] = {1'b1, 3'b000, a[3:0]};
                for (k = 1; k <= n; k = k + 1) begin
                    bytes[k] = $random;
                    shadow[(a + k - 1) % 16] = bytes[k];
                end
                burst(n + 1);
            end else begin
                // ---- read n registers starting at a, compare with the shadow copy
                bytes[0] = {1'b0, 3'b000, a[3:0]};
                for (k = 1; k <= n; k = k + 1) bytes[k] = 8'hFF;
                burst(n + 1);
                for (k = 1; k <= n; k = k + 1) begin
                    if (rx_buf[k] !== shadow[(a + k - 1) % 16]) begin
                        $display("%t ERROR read reg %0d: got %h expected %h",
                                 $time, (a + k - 1) % 16, rx_buf[k], shadow[(a + k - 1) % 16]);
                        errors = errors + 1;
                    end
                end
            end
            repeat (50) @(posedge mclk);
        end

        // Register file contents seen by the rest of the design
        for (a = 0; a < 16; a = a + 1)
            if (regs_flat[8*a +: 8] !== shadow[a]) begin
                $display("ERROR regs_flat[%0d] = %h expected %h", a, regs_flat[8*a +: 8], shadow[a]);
                errors = errors + 1;
            end

        if (errors == 0) $display("TB_SPI_REGS PASS");
        else             $display("TB_SPI_REGS FAIL errors=%0d", errors);
        $finish;
    end

endmodule

`default_nettype wire
