/*
 * uart - 8N1 serial port for the USB-UART of the BL702: transmitter with a 16-byte FIFO, receiver
 * with a one-byte buffer. DIV = clocks per bit (45 MHz / 115200 = 390.6 -> 391, 0.1 % fast).
 * SPDX-License-Identifier: MIT
 */
`default_nettype none
module uart #(parameter integer DIV = 391) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tx_we,          // write a byte to the FIFO (ignored if full: check tx_level)
    input  wire [7:0] tx_d,
    output wire [4:0] tx_level,
    output reg        txd,
    input  wire       rxd,
    output reg  [7:0] rx_d,
    output reg        rx_v,           // a byte was received; cleared by rx_ack
    input  wire       rx_ack
);
  reg [7:0] fifo [0:15];
  reg [3:0] wp, rp;
  reg [4:0] lvl;
  assign tx_level = lvl;
  reg [9:0] sh;
  reg [3:0] nbits;
  reg [8:0] cnt;
  wire      take = (nbits == 4'd0) && (lvl != 5'd0);
  always @(posedge clk) begin
    if (!rst_n) begin
      wp <= 4'd0; rp <= 4'd0; lvl <= 5'd0; nbits <= 4'd0; txd <= 1'b1; cnt <= 9'd0;
    end else begin
      if (tx_we && lvl != 5'd16) begin fifo[wp] <= tx_d; wp <= wp + 4'd1; end
      lvl <= lvl + {4'd0, tx_we && lvl != 5'd16} - {4'd0, take};
      if (take) begin
        sh <= {1'b1, fifo[rp], 1'b0}; rp <= rp + 4'd1; nbits <= 4'd10; cnt <= 9'd0;
      end else if (nbits != 4'd0) begin
        txd <= sh[0];
        if (cnt == DIV - 1) begin cnt <= 9'd0; sh <= {1'b1, sh[9:1]}; nbits <= nbits - 4'd1; end
        else cnt <= cnt + 9'd1;
      end else txd <= 1'b1;
    end
  end
  // receiver: start bit, sample in the middle of each bit
  reg [1:0] rs;
  reg [3:0] rb;
  reg [8:0] rc;
  reg [7:0] rsh;
  reg       ract;
  always @(posedge clk) begin
    rs <= {rs[0], rxd};
    if (rx_ack) rx_v <= 1'b0;
    if (!rst_n) begin ract <= 1'b0; rx_v <= 1'b0; rs <= 2'b11; end
    else if (!ract) begin
      if (!rs[1]) begin ract <= 1'b1; rc <= DIV / 2; rb <= 4'd0; end
    end else if (rc == DIV - 1) begin
      rc <= 9'd0;
      rb <= rb + 4'd1;
      if (rb == 4'd0 && rs[1]) ract <= 1'b0;                 // false start
      else if (rb >= 4'd1 && rb <= 4'd8) rsh <= {rs[1], rsh[7:1]};
      else if (rb == 4'd9) begin ract <= 1'b0; rx_d <= rsh; rx_v <= 1'b1; end
    end else rc <= rc + 9'd1;
  end
endmodule
