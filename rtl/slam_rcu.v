/*
 * slam_rcu.v - ray-casting unit of the SLAM engine: SIMSCAN, INTEGRATE and GAIN (fw/slam.h).
 * Per beam: direction from the quarter-wave sine table rotated by the pose (cos, sin), reciprocals
 * of |dx| and |dy| by two 27-step restoring dividers, the first boundary crossings, then the
 * Amanatides-Woo walk, one cell per clock: the walk stage presents a cell to grid port A, the
 * evaluation stage gets its word one clock later and decides (stop, write back on port B for
 * INTEGRATE, add H(L) for GAIN). All of it advances only when ce is high. Bit-exact with
 * host/slam_model.c.  SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam_rcu (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ce,
    input  wire        start,
    input  wire [1:0]  mode,           // 0 SIMSCAN, 1 INTEGRATE, 2 GAIN
    output reg         done,
    input  wire [31:0] r_pose_x, r_pose_y, r_pose_cs, r_beams, r_range, r_lodds, r_nlist, r_vptr,
    input  wire [31:0] r_seed,
    output reg  [31:0] seed_out,
    output reg         seed_we,
    // scan buffer
    output reg  [6:0]  sb_addr,
    input  wire [16:0] sb_q,           // asynchronous read
    output reg         sb_we,
    output reg  [16:0] sb_d,
    // grid
    output wire [13:0] ga_addr,
    input  wire [8:0]  ga_q,
    output reg         gb_we,
    output reg  [13:0] gb_addr,
    output reg  [8:0]  gb_d,
    // VRAM
    output reg  [9:0]  vr_addr,
    input  wire [31:0] vq,
    output reg         vw_we,
    output reg  [9:0]  vw_addr,
    output reg  [31:0] vw_d
);
  // ---------------- sine table (quarter wave, 257 entries, Q1.14) ----------------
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

  localparam [26:0] INF = 27'h3FFFFFF;
  localparam [3:0] S_IDLE = 4'd0, S_CAND = 4'd1, S_CANDW = 4'd2, S_BEAM = 4'd3, S_ROT = 4'd4, S_DIV = 4'd5,
                   S_TMAX = 4'd6, S_WALK = 4'd7, S_END = 4'd8, S_GOUT = 4'd9, S_DONE = 4'd10;
  reg  [3:0]  st;
  reg  [1:0]  md;
  reg  [7:0]  b;                       // beam
  reg  [9:0]  ang;
  reg  [9:0]  cand;                    // GAIN candidate
  reg  [31:0] gacc;                    // GAIN sum of the candidate
  reg  [31:0] rng;
  reg  signed [31:0] x12, y12;         // origin, Q.12 cells
  reg  signed [15:0] pc, ps;           // rotation

  wire [7:0]  nb = r_beams[7:0];
  wire [9:0]  first = r_beams[17:8];
  wire [7:0]  bstep = r_beams[27:20];
  wire [26:0] rmax12 = {8'd0, r_range[10:0], 8'd0};
  wire [15:0] rmax8 = {1'b0, r_range[10:0], 4'd0};
  wire [11:0] sigma = r_range[27:16];
  wire signed [4:0] l_free = r_lodds[4:0], l_occ = r_lodds[12:8], l_min = r_lodds[20:16], l_max = r_lodds[28:24];

  // ---------------- beam setup ----------------
  reg  signed [15:0] ux, uy, dx, dy;
  reg  [14:0] adx, ady;
  reg  [26:0] tdx, tdy, tmx, tmy, t;
  reg  [27:0] remx, remy;
  reg  [26:0] qx, qy;
  reg  [4:0]  dcnt;
  reg  signed [8:0] ix, iy;
  wire signed [31:0] rx = $signed(pc) * ux - $signed(ps) * uy + 32'sd8192;
  wire signed [31:0] ry = $signed(ps) * ux + $signed(pc) * uy + 32'sd8192;
  wire [11:0] fx = x12[11:0], fy = y12[11:0];
  wire [12:0] gxm = dx[15] ? {1'b0, fx} : 13'd4096 - {1'b0, fx};
  wire [12:0] gym = dy[15] ? {1'b0, fy} : 13'd4096 - {1'b0, fy};
  wire [39:0] tmx_p = gxm * tdx, tmy_p = gym * tdy;
  // divider steps: 2^26 / adx, quotient bit 26 first (dividend has a single 1 at bit 26)
  wire [27:0] remx_n = {remx[26:0], (dcnt == 5'd0)};
  wire [27:0] remy_n = {remy[26:0], (dcnt == 5'd0)};
  wire        qbx = remx_n >= {13'd0, adx}, qby = remy_n >= {13'd0, ady};

  // ---------------- walk stage ----------------
  wire        w_in = (ix >= 0) && (ix < 9'sd128) && (iy >= 0) && (iy < 9'sd96);
  wire [13:0] w_cell = {iy[6:0], ix[6:0]};
  wire [26:0] w_tx = (tmx < tmy) ? tmx : tmy;
  assign ga_addr = w_cell;
  wire [27:0] tmx_s = {1'b0, tmx} + {1'b0, tdx}, tmy_s = {1'b0, tmy} + {1'b0, tdy};

  // ---------------- evaluation stage ----------------
  reg         ev;
  reg         e_in;
  reg  [13:0] e_cell;
  reg  [26:0] e_t, e_tx;
  reg         b_hit;                   // INTEGRATE: the beam's scan entry
  reg  [26:0] b_r12, b_lim;
  wire signed [4:0] eL = ga_q[4:0];
  wire        eT = ga_q[8];
  wire signed [6:0] lf_sum = eL + l_free, lo_sum = eL + l_occ;
  function [4:0] clampL;
    input signed [6:0] v;
    begin
      clampL = (v < l_min) ? l_min : (v > l_max) ? l_max : v[4:0];
    end
  endfunction
  // H(L), Q1.7 bits (fw/slam.h H_LUT)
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
  // decision of the evaluation stage
  reg         e_stop, e_we, e_hitout;
  reg  [4:0]  e_L;
  always @* begin
    e_stop = 1'b0; e_we = 1'b0; e_hitout = 1'b0; e_L = eL;
    if (!e_in) e_stop = 1'b1;
    else case (md)
      2'd0: begin                      // SIMSCAN
        if (eT) begin e_stop = 1'b1; e_hitout = 1'b1; end
        else if (e_tx >= rmax12) e_stop = 1'b1;
      end
      2'd1: begin                      // INTEGRATE
        e_we = 1'b1;
        if (b_hit && b_r12 < e_tx) begin e_L = clampL(lo_sum); e_stop = 1'b1; end
        else begin e_L = clampL(lf_sum); e_stop = e_tx >= b_lim; end
      end
      default: begin                   // GAIN
        if (!eL[4] && eL >= 5'sd2) e_stop = 1'b1;
        else e_stop = e_tx >= rmax12;
      end
    endcase
  end

  // range with noise (SIMSCAN): z from the xorshift state of this beam
  wire signed [9:0] zsum = $signed(rng[7:0]) + $signed(rng[15:8]) + $signed(rng[23:16]) + $signed(rng[31:24]);
  wire signed [23:0] zq = (zsum * 24'sd7094) >>> 10;
  wire signed [36:0] nz = ($signed({1'b0, sigma}) * zq) >>> 10;
  wire signed [37:0] rv = $signed({11'd0, e_t[26:4]}) + nz;
  wire [14:0] r_out = rv[37] ? 15'd0 : (rv > 38'sd32767) ? 15'h7FFF : rv[14:0];
  wire [31:0] rng1 = rng ^ (rng << 13);
  wire [31:0] rng2 = rng1 ^ (rng1 >> 17);
  wire [31:0] rng3 = rng2 ^ (rng2 << 5);

  always @(posedge clk) begin
    done <= 1'b0;
    if (ce) begin
      sb_we <= 1'b0;
      gb_we <= 1'b0;
      vw_we <= 1'b0;
      seed_we <= 1'b0;
    end
    if (!rst_n) begin
      st <= S_IDLE; ev <= 1'b0; sb_we <= 1'b0; gb_we <= 1'b0; vw_we <= 1'b0; seed_we <= 1'b0;
    end else if (ce) begin
      ev <= 1'b0;
      // ---- evaluation stage ----
      if (ev) begin
        if (e_we) begin gb_we <= 1'b1; gb_addr <= e_cell; gb_d <= {ga_q[8:5], e_L}; end
        if (md == 2'd2 && e_in && !(!eL[4] && eL >= 5'sd2)) gacc <= gacc + {24'd0, hl};
        if (e_stop) begin
          st <= S_END;
          if (md == 2'd0) begin
            sb_we <= 1'b1;
            sb_d <= {e_hitout, 1'b0, e_hitout ? r_out : rmax8[14:0]};
          end
        end
      end
      case (st)
        S_IDLE: if (start) begin
          md <= mode; b <= 8'd0; ang <= r_beams[17:8]; rng <= r_seed; cand <= 10'd0; gacc <= 32'd0;
          if (mode == 2'd2) begin
            pc <= 16'sd16384; ps <= 16'sd0;
            st <= (r_nlist[9:0] == 10'd0) ? S_DONE : S_CAND;
            vr_addr <= r_vptr[9:0];
          end else begin
            pc <= r_pose_cs[15:0]; ps <= r_pose_cs[31:16];
            x12 <= $signed(r_pose_x) >>> 4; y12 <= $signed(r_pose_y) >>> 4;
            st <= (nb == 8'd0) ? S_DONE : S_BEAM;
          end
        end
        S_CAND: st <= S_CANDW;          // candidate word requested
        S_CANDW: begin
          x12 <= {12'd0, vq[7:0], 12'd2048};
          y12 <= {12'd0, vq[23:16], 12'd2048};
          b <= 8'd0; ang <= first; gacc <= 32'd0;
          st <= (nb == 8'd0) ? S_GOUT : S_BEAM;
        end
        S_BEAM: begin                  // direction of the beam, scan entry of INTEGRATE
          ux <= sinq(ang + 10'd256);
          uy <= sinq(ang);
          sb_addr <= b[6:0];
          if (md == 2'd0) rng <= rng3;
          st <= S_ROT;
        end
        S_ROT: begin
          dx <= rx[29:14];
          dy <= ry[29:14];
          adx <= rx[31] ? -rx[28:14] : rx[28:14];
          ady <= ry[31] ? -ry[28:14] : ry[28:14];
          b_hit <= sb_q[16];
          b_r12 <= {8'd0, sb_q[14:0], 4'd0};
          b_lim <= sb_q[16] ? {8'd0, sb_q[14:0], 4'd0} : rmax12;
          remx <= 28'd0; remy <= 28'd0; dcnt <= 5'd0;
          st <= S_DIV;
        end
        S_DIV: begin                   // 27 steps
          remx <= qbx ? remx_n - {13'd0, adx} : remx_n;
          remy <= qby ? remy_n - {13'd0, ady} : remy_n;
          qx <= {qx[25:0], qbx};
          qy <= {qy[25:0], qby};
          dcnt <= dcnt + 5'd1;
          if (dcnt == 5'd26) st <= S_TMAX;
        end
        S_TMAX: begin
          // quotient 2^26 / |d| is 2^26 only for |d| = 1: saturate to INF; |d| = 0: INF
          tdx <= (adx == 15'd0 || qx[26]) ? INF : qx;
          tdy <= (ady == 15'd0 || qy[26]) ? INF : qy;
          ix <= x12[20:12]; iy <= y12[20:12];
          st <= S_WALK + 4'd0;
          t <= 27'd0;
          dcnt <= 5'd31;               // marks: tmx / tmy computed in the first walk clock
        end
        S_WALK: begin
          if (dcnt == 5'd31) begin     // first clock: boundary crossings (tdx, tdy are ready now)
            tmx <= (adx == 15'd0) ? INF : (tmx_p[39:12] > {1'b0, INF}) ? INF : tmx_p[38:12];
            tmy <= (ady == 15'd0) ? INF : (tmy_p[39:12] > {1'b0, INF}) ? INF : tmy_p[38:12];
            dcnt <= 5'd0;
          end else if (!(ev && e_stop)) begin
            ev <= 1'b1;
            e_in <= w_in; e_cell <= w_cell; e_t <= t; e_tx <= w_tx;
            if (tmx < tmy) begin
              t <= tmx; tmx <= tmx_s[27] || tmx_s[26:0] > INF ? INF : tmx_s[26:0];
              ix <= dx[15] || dx == 16'sd0 ? ix - 9'sd1 : ix + 9'sd1;
            end else begin
              t <= tmy; tmy <= tmy_s[27] || tmy_s[26:0] > INF ? INF : tmy_s[26:0];
              iy <= dy[15] || dy == 16'sd0 ? iy - 9'sd1 : iy + 9'sd1;
            end
          end
        end
        S_END: begin                   // next beam
          b <= b + 8'd1;
          ang <= ang + {2'd0, bstep};
          if (b + 8'd1 == nb) st <= (md == 2'd2) ? S_GOUT : S_DONE;
          else st <= S_BEAM;
        end
        S_GOUT: begin
          vw_we <= 1'b1; vw_addr <= r_vptr[9:0] + r_nlist[9:0] + cand; vw_d <= gacc;
          cand <= cand + 10'd1;
          if (cand + 10'd1 == r_nlist[9:0]) st <= S_DONE;
          else begin st <= S_CAND; vr_addr <= r_vptr[9:0] + cand + 10'd1; end
        end
        S_DONE: begin
          if (md == 2'd0) begin seed_we <= 1'b1; seed_out <= rng; end
          done <= 1'b1;
          st <= S_IDLE;
        end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule
