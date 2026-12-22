// =============================================================================
// Module      : spi_regs_slave
// Project     : spi_ip  (integration example)
// Description : 16 x 8-bit register file behind an SPI slave, the kind of
//               block you put at the interface of another design.
//               Shows how a protocol layer sits on top of spi_ip_slave.
//
// Protocol (SPI mode 0, MSB first, one CS frame per access)
//   byte 0 : command  {W, 3'b000, A[3:0]}   W = 1 write, 0 read
//   byte 1.. : data   write: register A, A+1, ... take the bytes
//                     read : the slave returns register A, A+1, ...
//   The byte the slave returns during the command byte is don't-care.
//
// How the read reply meets the SPI timing
//   The reply for byte k+1 is pushed into the slave's TX buffer in the same
//   cycle byte k arrives (rx_valid). The buffer is free by then (the previous
//   word was taken on its first SCLK edge), and the push lands about half an
//   SCLK period before the next word starts, provided f_clk >= 8 * f_sclk
//   (the spi_ip_slave requirement).
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module spi_regs_slave (
    input  wire         clk,
    input  wire         rst_n,

    // SPI pins
    input  wire         spi_sclk,
    input  wire         spi_cs_n,
    input  wire         spi_mosi,
    output wire         spi_miso,
    output wire         spi_miso_oe,

    // To the rest of the design
    output wire [127:0] regs_flat,   // register i = regs_flat[8*i +: 8]
    output reg          reg_wr,      // 1-cycle pulse on every register write
    output reg  [3:0]   reg_wr_addr
);

    wire       rx_valid;
    wire [7:0] rx_data;
    wire       tx_ready;
    wire       frame_start;

    reg  [7:0] regs [0:15];
    reg        in_data;       // 0: next byte is the command, 1: data bytes
    reg        is_write;
    reg  [3:0] addr;

    // Read reply for the NEXT byte, offered while the current byte is accepted.
    wire       cmd_byte = rx_valid && !in_data;
    wire [3:0] rd_addr  = cmd_byte ? rx_data[3:0] : (addr + 4'd1);
    wire       rd_push  = rx_valid && (cmd_byte ? !rx_data[7] : !is_write);

    spi_ip_slave #(
        .DATA_WIDTH (8),
        .CPOL       (0),
        .CPHA       (0),
        .LSB_FIRST  (0),
        .TX_DEFAULT (8'h00)
    ) u_spi (
        .clk         (clk),
        .rst_n       (rst_n),
        .spi_sclk    (spi_sclk),
        .spi_cs_n    (spi_cs_n),
        .spi_mosi    (spi_mosi),
        .spi_miso    (spi_miso),
        .spi_miso_oe (spi_miso_oe),
        .tx_valid    (rd_push),
        .tx_ready    (tx_ready),        // always 1 here by construction
        .tx_data     (regs[rd_addr]),
        .rx_valid    (rx_valid),
        .rx_data     (rx_data),
        .cs_active   (),
        .frame_start (frame_start),
        .frame_end   (),
        .tx_underrun (),                // expected during command bytes
        .rx_partial  ()
    );

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_data     <= 1'b0;
            is_write    <= 1'b0;
            addr        <= 4'd0;
            reg_wr      <= 1'b0;
            reg_wr_addr <= 4'd0;
            for (i = 0; i < 16; i = i + 1)
                regs[i] <= 8'h00;
        end else begin
            reg_wr <= 1'b0;
            if (frame_start) begin
                in_data <= 1'b0;
            end else if (rx_valid) begin
                if (!in_data) begin                 // command byte
                    in_data  <= 1'b1;
                    is_write <= rx_data[7];
                    addr     <= rx_data[3:0];
                end else if (is_write) begin        // write data byte
                    regs[addr]  <= rx_data;
                    reg_wr      <= 1'b1;
                    reg_wr_addr <= addr;
                    addr        <= addr + 4'd1;
                end else begin                      // read: dummy byte in, advance
                    addr <= addr + 4'd1;
                end
            end
        end
    end

    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : g_flat
            assign regs_flat[8*g +: 8] = regs[g];
        end
    endgenerate

endmodule

`default_nettype wire
