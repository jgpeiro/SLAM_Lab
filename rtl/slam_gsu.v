/*
 * slam_gsu.v - grid statistics unit of the SLAM engine: STATS (fw/slam.h). Streams the rows 0..95
 * (and a virtual row 96 of occupied cells) one cell per clock; counts classes, entropy and the
 * confusion against the truth bit, and marks the frontier cells of row y - 1 while it reads row y,
 * with the classes of rows y - 2 and y - 1 in two row buffers. Frontier cells go to the VRAM, two
 * per word. Advances only when ce is high. Bit-exact with host/slam_model.c.  SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam_gsu (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ce,
    input  wire        start,
    output reg         done,
    input  wire [31:0] r_vptr,
    output wire [13:0] ga_addr,
    input  wire [8:0]  ga_q,
    output reg         vw_we,
    output reg  [9:0]  vw_addr,
    output reg  [31:0] vw_d,
    output reg  [31:0] n_free, n_unk, n_occ, h_sum, n_front, n_tp, n_fp, n_fn
);
  localparam [1:0] UNK = 2'd0, FREE = 2'd1, OCC = 2'd2;
  reg  [1:0]  cur [0:127];             // classes of row y - 1
  reg  [1:0]  prv [0:127];             // classes of row y - 2
  localparam [1:0] S_IDLE = 2'd0, S_RUN = 2'd1, S_FIN = 2'd2, S_DONE = 2'd3;
  reg  [1:0]  st;
  reg  [6:0]  x, y;                    // cell presented now (y = 96: virtual row)
  reg         pv, last_p;
  reg  [6:0]  ex, ey;
  reg  [1:0]  wm1;                     // old cur[x - 1]
  reg  [15:0] lo;

  assign ga_addr = {y, x};
  wire signed [4:0] L = ga_q[4:0];
  wire        virt = (ey == 7'd96);
  wire [1:0]  cn = virt ? OCC : (L[4] ? (L <= -5'sd2 ? FREE : UNK) : (L >= 5'sd2 ? OCC : UNK));
  reg  [7:0]  hl;
  always @* begin
    case (ga_q[4:0])
      5'h10: hl = 8'd17;  5'h11: hl = 8'd20;  5'h12: hl = 8'd24;  5'h13: hl = 8'd29;
      5'h14: hl = 8'd35;  5'h15: hl = 8'd42;  5'h16: hl = 8'd50;  5'h17: hl = 8'd58;
      5'h18: hl = 8'd67;  5'h19: hl = 8'd77;  5'h1A: hl = 8'd88;  5'h1B: hl = 8'd98;
      5'h1C: hl = 8'd108; 5'h1D: hl = 8'd116; 5'h1E: hl = 8'd122; 5'h1F: hl = 8'd127;
      5'h00: hl = 8'd128; 5'h01: hl = 8'd127; 5'h02: hl = 8'd122; 5'h03: hl = 8'd116;
      5'h04: hl = 8'd108; 5'h05: hl = 8'd98;  5'h06: hl = 8'd88;  5'h07: hl = 8'd77;
      5'h08: hl = 8'd67;  5'h09: hl = 8'd58;  5'h0A: hl = 8'd50;  5'h0B: hl = 8'd42;
      5'h0C: hl = 8'd35;  5'h0D: hl = 8'd29;  5'h0E: hl = 8'd24;  default: hl = 8'd20;
    endcase
  end
  // the cell evaluated for the frontier: (ex, ey - 1)
  wire [1:0]  C = cur[ex];
  wire [1:0]  N = (ey <= 7'd1) ? OCC : prv[ex];
  wire [1:0]  W = (ex == 7'd0) ? OCC : wm1;
  wire [1:0]  E = (ex == 7'd127) ? OCC : cur[ex + 7'd1];
  wire        front = (ey != 7'd0) && (C == FREE) && (N == UNK || cn == UNK || W == UNK || E == UNK);
  wire [15:0] fe = {1'b0, ey - 7'd1, 1'b0, ex};

  always @(posedge clk) begin
    done <= 1'b0;
    if (ce) vw_we <= 1'b0;
    if (!rst_n) begin
      st <= S_IDLE; pv <= 1'b0; vw_we <= 1'b0;
    end else if (ce) begin
      pv <= 1'b0;
      if (pv) begin
        if (!virt) begin
          n_free <= n_free + {31'd0, cn == FREE};
          n_unk <= n_unk + {31'd0, cn == UNK};
          n_occ <= n_occ + {31'd0, cn == OCC};
          h_sum <= h_sum + {24'd0, hl};
          n_tp <= n_tp + {31'd0, cn == OCC && ga_q[8]};
          n_fp <= n_fp + {31'd0, cn == OCC && !ga_q[8]};
          n_fn <= n_fn + {31'd0, cn == FREE && ga_q[8]};
        end
        if (front) begin
          n_front <= n_front + 32'd1;
          if (n_front < 32'd512) begin
            if (n_front[0]) begin vw_we <= 1'b1; vw_addr <= r_vptr[9:0] + n_front[9:1]; vw_d <= {fe, lo}; end
            else lo <= fe;
          end
        end
        wm1 <= C;
        prv[ex] <= C;
        cur[ex] <= cn;
        if (last_p) st <= S_FIN;
      end
      case (st)
        S_IDLE: if (start) begin
          x <= 7'd0; y <= 7'd0; st <= S_RUN;
          n_free <= 32'd0; n_unk <= 32'd0; n_occ <= 32'd0; h_sum <= 32'd0; n_front <= 32'd0;
          n_tp <= 32'd0; n_fp <= 32'd0; n_fn <= 32'd0;
        end
        S_RUN: if (!(pv && last_p)) begin
          pv <= 1'b1; ex <= x; ey <= y;
          last_p <= (x == 7'd127) && (y == 7'd96);
          x <= x + 7'd1;
          if (x == 7'd127) y <= y + 7'd1;
        end
        S_FIN: begin                   // odd number of listed cells: the last word with an empty upper half
          if (n_front[0] && n_front <= 32'd512) begin
            vw_we <= 1'b1; vw_addr <= r_vptr[9:0] + n_front[9:1]; vw_d <= {16'd0, lo};
          end
          st <= S_DONE;
        end
        S_DONE: begin done <= 1'b1; st <= S_IDLE; end
      endcase
    end
  end
endmodule
