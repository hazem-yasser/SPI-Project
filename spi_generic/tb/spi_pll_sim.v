// =============================================================================
// Module      : spi_pll (Simulation Behavioral Model)
// Description : Behavioral simulation model of Intel Cyclone V PLL IP matching
//               exact qsys-generate / MegaWizard interface:
//                 - refclk   : 50.0 MHz board clock (CLOCK_50)
//                 - rst      : Active-high asynchronous PLL reset
//                 - outclk_0 : 12.0 MHz master system clock (half-period 41.667 ns)
//                 - outclk_1 : 1.0 MHz SPI slave clock (half-period 500.000 ns)
//                 - locked   : Asserted after 10 refclk cycles (~200 ns) once !rst
// =============================================================================
`timescale 1ns/1ps

module spi_pll (
    input  wire refclk,
    input  wire rst,
    output reg  outclk_0,
    output reg  outclk_1,
    output reg  locked
);

    reg [3:0] lock_cnt;

    initial begin
        outclk_0 = 1'b0;
        outclk_1 = 1'b0;
        locked   = 1'b0;
        lock_cnt = 4'd0;
    end

    // Lock acquisition counter on 50 MHz refclk (~200 ns = 10 refclk edges)
    always @(posedge refclk or posedge rst) begin
        if (rst) begin
            lock_cnt <= 4'd0;
            locked   <= 1'b0;
        end else begin
            if (lock_cnt < 4'd10) begin
                lock_cnt <= lock_cnt + 4'd1;
                if (lock_cnt == 4'd9) begin
                    locked <= 1'b1;
                end
            end
        end
    end

    // 12.0 MHz output clock (T = 83.334 ns, half-period = 41.667 ns)
    always begin : gen_outclk_0
        if (rst !== 1'b0) begin
            outclk_0 = 1'b0;
            @(negedge rst);
        end else begin
            fork : wait_clk0
                forever #41.667 outclk_0 = ~outclk_0;
                begin
                    @(posedge rst);
                    outclk_0 = 1'b0;
                    disable wait_clk0;
                end
            join
        end
    end

    // 1.0 MHz output clock (T = 1000.000 ns, half-period = 500.000 ns)
    always begin : gen_outclk_1
        if (rst !== 1'b0) begin
            outclk_1 = 1'b0;
            @(negedge rst);
        end else begin
            fork : wait_clk1
                forever #500.000 outclk_1 = ~outclk_1;
                begin
                    @(posedge rst);
                    outclk_1 = 1'b0;
                    disable wait_clk1;
                end
            join
        end
    end

endmodule
