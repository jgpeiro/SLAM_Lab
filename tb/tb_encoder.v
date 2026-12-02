`timescale 1ns/1ns
module tb;
  reg clk = 0, rst_n = 0, a = 1, b = 1, sw = 1;
  wire [15:0] count; wire pressed; wire [1:0] ab;
  encoder #(.FILT(20), .DEB(2000)) dut(.clk(clk), .rst_n(rst_n), .pin_clk(a), .pin_dt(b), .pin_sw(sw), .count(count), .pressed(pressed), .ab(ab));
  always #9 clk = ~clk;
  integer i, k, seed = 7;
  task bouncy_a(input v); begin
    for (k = 0; k < 5; k = k + 1) begin a = ~v; #(200 + ($random(seed) & 511)); a = v; #(200 + ($random(seed) & 511)); end
    #3000; end endtask
  task bouncy_b(input v); begin
    for (k = 0; k < 5; k = k + 1) begin b = ~v; #(200 + ($random(seed) & 511)); b = v; #(200 + ($random(seed) & 511)); end
    #3000; end endtask
  task cw; begin bouncy_a(0); bouncy_b(0); bouncy_a(1); bouncy_b(1); end endtask
  task ccw; begin bouncy_b(0); bouncy_a(0); bouncy_b(1); bouncy_a(1); end endtask
  initial begin
    #100 rst_n = 1; #1000;
    for (i = 0; i < 5; i = i + 1) cw;
    $display("after 5 cw: count %0d ab %b", $signed(count), ab);
    for (i = 0; i < 7; i = i + 1) ccw;
    $display("after 7 ccw: count %0d", $signed(count));
    // a half step and back (wiggle at a detent)
    bouncy_a(0); bouncy_a(1);
    $display("after wiggle: count %0d", $signed(count));
    // glitch shorter than the filter
    a = 0; #100; a = 1; #5000;
    $display("after glitch: count %0d", $signed(count));
    sw = 0; for (k = 0; k < 6; k = k + 1) begin #300 sw = ~sw; end sw = 0; #60000;
    $display("pressed %b", pressed);
    sw = 1; #60000; $display("released: pressed %b", pressed);
    $finish;
  end
endmodule
