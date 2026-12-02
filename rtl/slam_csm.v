/*
 * slam_csm.v - correlative scan matcher of the SLAM engine: MATCH (fw/slam.h).
 *   PREP      list of the beams that give points: hits of the scan buffer (every 2nd beam if WIN.dec2),
 *             one beam per clock
 *   SCORE     per slice k and candidate (i, j): one point per clock through a 6-stage pipeline
 *               E0 beam index of point m           E1 range from the scan buffer, beam angle
 *               E2 endpoint p = r u(b), Q.8 cells   E3 world point w = pose + R_k p
 *               E4 + candidate offset, grid address T1 weight w[D] of the cell; accumulate
 *             the endpoints are recomputed for every candidate (6 multipliers) instead of being kept in
 *             tables: it saves the four 128-entry memories of the first design
 * Best candidate (first maximum), optional score store into the VRAM (16 bit, two per word).
 * Advances only when ce is high. Bit-exact with host/slam_model.c.  SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam_csm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ce,
    input  wire        start,
    output reg         done,
    input  wire [31:0] r_pose_x, r_pose_y, r_beams, r_win, r_step, r_vptr, r_wtab0, r_wtab1,
    output reg  [6:0]  sb_addr,
    input  wire [16:0] sb_q,
    output reg  [4:0]  sl_addr,
    input  wire [31:0] sl_q,
    output wire [13:0] ga_addr,
    input  wire [8:0]  ga_q,
    output reg         vw_we,
    output reg  [9:0]  vw_addr,
    output reg  [31:0] vw_d,
    output reg  [31:0] best_o,
    output reg  [31:0] best_s
);
  (* rom_style = "logic", syn_romstyle = "logic" *) reg [14:0] sin_t [0:256];
  initial begin
`include "init_sin.vh"
  end
  function signed [15:0] sinq;
    input [9:0] a;
    reg [8:0] idx;
    reg [14:0] v;
    begin
      idx = a[8] ? (9'd256 - {1'b0, a[7:0]}) : {1'b0, a[7:0]};
      v = sin_t[idx];
      sinq = a[9] ? -$signed({1'b0, v}) : $signed({1'b0, v});
    end
  endfunction

  (* ram_style = "distributed" *) reg [6:0] bidx [0:127];   // beams that give points

  wire [7:0]  nb = r_beams[7:0];
  wire [9:0]  first = r_beams[17:8];
  wire [7:0]  bstep = r_beams[27:20];
  wire [4:0]  nth = r_win[4:0], nx = r_win[12:8], ny = r_win[20:16];
  wire        store = r_win[24], dec2 = r_win[25];
  wire [11:0] stp = r_step[11:0];
  wire signed [23:0] x0 = r_pose_x[31:8], y0 = r_pose_y[31:8];
  wire [7:0]  wt [0:7];
  assign wt[0] = r_wtab0[7:0];   assign wt[1] = r_wtab0[15:8]; assign wt[2] = r_wtab0[23:16]; assign wt[3] = r_wtab0[31:24];
  assign wt[4] = r_wtab1[7:0];   assign wt[5] = r_wtab1[15:8]; assign wt[6] = r_wtab1[23:16]; assign wt[7] = r_wtab1[31:24];

  localparam [2:0] S_IDLE = 3'd0, S_PREP = 3'd1, S_SLICE = 3'd2, S_TR = 3'd3, S_DRAIN = 3'd4, S_FIN = 3'd5, S_DONE = 3'd6;
  reg  [2:0]  st;
  reg  [7:0]  b, P;                    // beam (PREP), number of points
  reg  [4:0]  k, i, j;
  reg  [6:0]  m;                       // point (TR)
  wire [7:0]  npair = (P == 8'd0) ? 8'd1 : P;
  reg  signed [23:0] ox, oy;           // offsets of the candidate (Q.8)

  // ---------------- pipeline registers ----------------
  reg         e0_v, e1_v, e2_v, e3_v, t1_v;
  reg         e0_l, e1_l, e2_l, e3_l, t1_l;      // last point of the candidate
  reg         e0_p, e1_p, e2_p, e3_p;            // the point exists (P > 0)
  reg  [14:0] e0_c, e1_c, e2_c, e3_c, t1_c;      // candidate {j, i, k}
  reg  signed [23:0] e0_ox, e1_ox, e2_ox, e3_ox, e0_oy, e1_oy, e2_oy, e3_oy;
  reg  [6:0]  e0_b;
  reg  [14:0] e1_r;
  reg  [9:0]  e1_a;
  reg  signed [15:0] e2_px, e2_py;
  reg  signed [23:0] e3_wx, e3_wy;
  reg         t1_a;

  // E1: angle of the beam
  wire [14:0] bprod = e0_b * bstep;
  // E2: endpoint in the robot frame
  wire signed [15:0] cu = sinq(e1_a + 10'd256), su = sinq(e1_a);
  wire signed [31:0] ppx = $signed({1'b0, e1_r}) * cu + 32'sd8192;
  wire signed [31:0] ppy = $signed({1'b0, e1_r}) * su + 32'sd8192;
  // E3: rotation by the slice
  wire signed [15:0] rc = sl_q[15:0], rs = sl_q[31:16];
  wire signed [31:0] rwx = rc * e2_px - rs * e2_py + 32'sd8192;
  wire signed [31:0] rwy = rs * e2_px + rc * e2_py + 32'sd8192;
  // E4: grid address
  wire signed [23:0] ax = e3_wx + e3_ox, ay = e3_wy + e3_oy;
  wire signed [15:0] agx = ax[23:8], agy = ay[23:8];
  wire        a_in = e3_p && agx >= 0 && agx < 16'sd128 && agy >= 0 && agy < 16'sd96;
  assign ga_addr = {agy[6:0], agx[6:0]};
  // T1: weight, accumulate
  wire [8:0]  s2 = t1_a ? {1'b0, wt[ga_q[7:5]]} : 9'd0;
  reg  [15:0] acc;
  reg         first_pair;              // the next accumulated pair starts a candidate
  reg  [16:0] best;
  reg  [15:0] lo;
  reg  [15:0] nstored;
  wire [15:0] score = (first_pair ? 16'd0 : acc) + {7'd0, s2};
  wire        pipe_empty = !e0_v && !e1_v && !e2_v && !e3_v && !t1_v;

  always @(posedge clk) begin
    done <= 1'b0;
    if (ce) vw_we <= 1'b0;
    if (!rst_n) begin
      st <= S_IDLE; e0_v <= 1'b0; e1_v <= 1'b0; e2_v <= 1'b0; e3_v <= 1'b0; t1_v <= 1'b0; vw_we <= 1'b0;
    end else if (ce) begin
      // ---- E1 .. T1 ----
      e1_v <= e0_v; e1_l <= e0_l; e1_p <= e0_p; e1_c <= e0_c; e1_ox <= e0_ox; e1_oy <= e0_oy;
      e1_r <= sb_q[14:0];
      e1_a <= first + bprod[9:0];
      e2_v <= e1_v; e2_l <= e1_l; e2_p <= e1_p; e2_c <= e1_c; e2_ox <= e1_ox; e2_oy <= e1_oy;
      e2_px <= ppx[29:14]; e2_py <= ppy[29:14];
      e3_v <= e2_v; e3_l <= e2_l; e3_p <= e2_p; e3_c <= e2_c; e3_ox <= e2_ox; e3_oy <= e2_oy;
      e3_wx <= x0 + $signed(rwx[31:14]); e3_wy <= y0 + $signed(rwy[31:14]);
      t1_v <= e3_v; t1_l <= e3_l; t1_c <= e3_c; t1_a <= a_in;
      if (t1_v) begin
        acc <= score;
        first_pair <= t1_l;
        if (t1_l) begin
          if (best[16] || score > best[15:0]) begin
            best <= {1'b0, score};
            best_o <= {11'd0, t1_c[14:10], 3'd0, t1_c[9:5], 3'd0, t1_c[4:0]};
          end
          if (store) begin
            if (nstored[0]) begin vw_we <= 1'b1; vw_addr <= r_vptr[9:0] + nstored[10:1]; vw_d <= {score, lo}; end
            else lo <= score;
          end
          nstored <= nstored + 16'd1;
        end
      end
      // ---- E0: the point issued this clock ----
      e0_v <= 1'b0;
      case (st)
        S_IDLE: if (start) begin
          b <= 8'd0; P <= 8'd0; sb_addr <= 7'd0;
          best <= 17'h1FFFF; best_o <= 32'd0; nstored <= 16'd0; first_pair <= 1'b1;
          st <= (nb == 8'd0) ? S_SLICE : S_PREP;
          k <= 5'd0; sl_addr <= 5'd0;
        end
        S_PREP: begin                  // beam b: sb_q is its entry (asynchronous read)
          if (sb_q[16] && !(dec2 && b[0])) begin
            bidx[P[6:0]] <= b[6:0];
            P <= P + 8'd1;
          end
          b <= b + 8'd1;
          sb_addr <= b[6:0] + 7'd1;
          if (b + 8'd1 == nb) st <= S_SLICE;
        end
        S_SLICE: begin
          if (k == nth) st <= S_FIN;
          else if (nx == 5'd0 || ny == 5'd0) st <= S_DRAIN;
          else begin
            st <= S_TR; m <= 7'd0; i <= 5'd0; j <= 5'd0;
            ox <= -$signed({19'd0, nx[4:1]}) * $signed({12'd0, stp});
            oy <= -$signed({19'd0, ny[4:1]}) * $signed({12'd0, stp});
          end
        end
        S_TR: begin                    // point m of candidate (i, j)
          e0_v <= 1'b1;
          e0_p <= P != 8'd0;
          e0_b <= bidx[m];
          sb_addr <= bidx[m];
          e0_l <= ({1'b0, m} + 8'd1 == npair);
          e0_c <= {j, i, k};
          e0_ox <= ox; e0_oy <= oy;
          if ({1'b0, m} + 8'd1 == npair) begin
            m <= 7'd0;
            if (i + 5'd1 == nx) begin
              i <= 5'd0;
              ox <= -$signed({19'd0, nx[4:1]}) * $signed({12'd0, stp});
              if (j + 5'd1 == ny) st <= S_DRAIN;
              else begin j <= j + 5'd1; oy <= oy + $signed({12'd0, stp}); end
            end else begin
              i <= i + 5'd1;
              ox <= ox + $signed({12'd0, stp});
            end
          end else m <= m + 7'd1;
        end
        S_DRAIN: if (pipe_empty) begin // the slice of the points in flight must not change
          k <= k + 5'd1; sl_addr <= k + 5'd1;
          st <= S_SLICE;
        end
        S_FIN: begin
          if (store && nstored[0]) begin vw_we <= 1'b1; vw_addr <= r_vptr[9:0] + nstored[10:1]; vw_d <= {16'd0, lo}; end
          st <= S_DONE;
        end
        S_DONE: begin
          if (best[16]) best_s <= {8'd0, P, 16'd0};
          else best_s <= {8'd0, P, best[15:0]};
          done <= 1'b1;
          st <= S_IDLE;
        end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule
