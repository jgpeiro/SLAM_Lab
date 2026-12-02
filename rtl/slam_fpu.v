/*
 * slam_fpu.v - single-precision multiply (2 stages) and add (3 stages) for the vector unit:
 * round to nearest even, subnormal inputs read as zero, subnormal results flushed to zero.
 * Bit-exact with fw/fp.c (fp_mul, fp_add). Both pipelines advance only when ce is high.
 * SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam_fmul (
    input  wire        clk,
    input  wire        ce,
    input  wire [31:0] a,
    input  wire [31:0] b,
    output reg  [31:0] y            // a * b, two clocks later
);
  wire        s = a[31] ^ b[31];
  wire [7:0]  ea = a[30:23], eb = b[30:23];
  // stage 1: special cases, mantissa product
  reg         s1, z1, i1;
  reg  [9:0]  e1;
  reg  [47:0] p1;
  always @(posedge clk) if (ce) begin
    s1 <= s;
    z1 <= (ea == 8'd0) || (eb == 8'd0);
    i1 <= (ea == 8'd255) || (eb == 8'd255);
    e1 <= {2'b00, ea} + {2'b00, eb} - 10'd127;
    p1 <= {1'b1, a[22:0]} * {1'b1, b[22:0]};
  end
  // stage 2: normalise, round
  wire        hi = p1[47];
  wire [23:0] m0 = hi ? p1[47:24] : p1[46:23];
  wire        g  = hi ? p1[23] : p1[22];
  wire        st = hi ? |p1[22:0] : |p1[21:0];
  wire        up = g && (st || m0[0]);
  wire [24:0] m1 = {1'b0, m0} + {24'd0, up};
  wire [9:0]  e2 = e1 + {9'd0, hi} + {9'd0, m1[24]};
  wire [22:0] f2 = m1[24] ? m1[23:1] : m1[22:0];
  always @(posedge clk) if (ce) begin
    if (z1) y <= {s1, 31'd0};
    else if (i1 || (!e2[9] && e2 >= 10'd255)) y <= {s1, 8'hFF, 23'd0};
    else if (e2[9] || e2 == 10'd0) y <= {s1, 31'd0};
    else y <= {s1, e2[7:0], f2};
  end
endmodule


module slam_fadd (
    input  wire        clk,
    input  wire        ce,
    input  wire [31:0] a_in,
    input  wire [31:0] b_in,
    output reg  [31:0] y            // a + b, three clocks later
);
  // stage 1: zero / special handling, order by magnitude, align with sticky
  wire        za = a_in[30:23] == 8'd0, zb = b_in[30:23] == 8'd0;
  wire        ia = a_in[30:23] == 8'd255, ib = b_in[30:23] == 8'd255;
  wire        swp = a_in[30:0] < b_in[30:0];
  wire [31:0] a = swp ? b_in : a_in, b = swp ? a_in : b_in;
  wire [7:0]  d = a[30:23] - b[30:23];
  wire [26:0] ma = {1'b1, a[22:0], 3'b000}, mb0 = {1'b1, b[22:0], 3'b000};
  wire [26:0] mbs = mb0 >> d[4:0];
  wire [26:0] lost = mb0 & ~({27{1'b1}} << d[4:0]);
  wire [26:0] mb = (d > 8'd26) ? 27'd1 : (mbs | {26'd0, |lost});
  reg         sp1;                   // special result
  reg  [31:0] spv1;
  reg         sa1, sub1;
  reg  [7:0]  e1;
  reg  [26:0] ma1, mb1;
  always @(posedge clk) if (ce) begin
    sp1 <= za || zb || ia || ib;
    spv1 <= (za && zb) ? {a_in[31] & b_in[31], 31'd0} : za ? (zb ? 32'd0 : b_in) : zb ? a_in :
            ia ? a_in : b_in;
    sa1 <= a[31];
    sub1 <= a[31] ^ b[31];
    e1 <= a[30:23];
    ma1 <= ma;
    mb1 <= mb;
  end
  // stage 2: add or subtract, leading zeros
  wire [27:0] sum = {1'b0, ma1} + {1'b0, mb1};
  wire [27:0] dif = {1'b0, ma1} - {1'b0, mb1};
  reg  [4:0]  lz;
  integer k;
  always @* begin
    lz = 5'd27;
    for (k = 0; k <= 26; k = k + 1)
      if (dif[k]) lz = 5'd26 - k[4:0];
  end
  reg         sp2, sa2, zero2;
  reg  [31:0] spv2;
  reg  [26:0] m2;
  reg  [9:0]  e2;
  always @(posedge clk) if (ce) begin
    sp2 <= sp1; spv2 <= spv1; sa2 <= sa1;
    zero2 <= sub1 && (dif == 28'd0);
    if (!sub1) begin
      m2 <= sum[27] ? {sum[27:2], sum[1] | sum[0]} : sum[26:0];
      e2 <= {2'b00, e1} + {9'd0, sum[27]};
    end else begin
      m2 <= dif[26:0] << lz;
      e2 <= {2'b00, e1} - {5'd0, lz};
    end
  end
  // stage 3: round
  wire [2:0]  low = m2[2:0];
  wire [23:0] mt = m2[26:3];
  wire        up = (low > 3'd4) || (low == 3'd4 && mt[0]);
  wire [24:0] mr = {1'b0, mt} + {24'd0, up};
  wire [9:0]  e3 = e2 + {9'd0, mr[24]};
  wire [22:0] f3 = mr[24] ? mr[23:1] : mr[22:0];
  always @(posedge clk) if (ce) begin
    if (sp2) y <= spv2;
    else if (zero2) y <= 32'd0;
    else if (!e3[9] && e3 >= 10'd255) y <= {sa2, 8'hFF, 23'd0};
    else if (e3[9] || e3 == 10'd0) y <= {sa2, 31'd0};
    else y <= {sa2, e3[7:0], f3};
  end
endmodule
