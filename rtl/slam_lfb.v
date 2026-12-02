/*
 * slam_lfb.v - grid passes of the SLAM engine: CLEAR (L = 0, D = 7, T kept) and LFIELD (chamfer
 * distance of the occupied cells, forward then backward raster pass). One cell per clock: the cell is
 * presented to grid port A, its word arrives one clock later and is written back through port B.
 * The row before (after) comes from a 128 x 3 bit row buffer, the neighbour on the left (right) from a
 * register. Advances only when ce is high. Bit-exact with host/slam_model.c.  SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam_lfb (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ce,
    input  wire        start,
    input  wire        mode,           // 0 CLEAR, 1 LFIELD
    output reg         done,
    output wire [13:0] ga_addr,
    input  wire [8:0]  ga_q,
    output reg         gb_we,
    output reg  [13:0] gb_addr,
    output reg  [8:0]  gb_d
);
  reg  [2:0]  rb [0:127];
  localparam [1:0] S_IDLE = 2'd0, S_RUN = 2'd1, S_DONE = 2'd2;
  reg  [1:0]  st;
  reg         md, back;                // backward pass
  reg  [6:0]  x, y;                    // cell presented now
  reg         pv;                      // a cell was presented in the last clock
  reg  [6:0]  ex, ey;                  // cell being evaluated
  reg         eback;                   // ... in the backward pass
  reg  [2:0]  left, pm1;               // D of the previous cell, old row-buffer value of it
  reg         last_p;
  reg  [1:0]  gap;                     // clocks without a new cell between the passes (read after write)

  assign ga_addr = {y, x};

  // evaluation of (ex, ey): neighbours on the row before (forward) / after (backward)
  wire        ed_first_col = eback ? (ex == 7'd127) : (ex == 7'd0);
  wire        ed_last_col = eback ? (ex == 7'd0) : (ex == 7'd127);
  wire        ed_first_row = eback ? (ey == 7'd95) : (ey == 7'd0);
  wire [6:0]  xn = eback ? ex - 7'd1 : ex + 7'd1;
  wire [2:0]  p_mid = rb[ex];
  wire [2:0]  p_far = rb[xn];
  wire [2:0]  P_l = ed_first_row || ed_first_col ? 3'd7 : pm1;
  wire [2:0]  P_m = ed_first_row ? 3'd7 : p_mid;
  wire [2:0]  P_r = ed_first_row || ed_last_col ? 3'd7 : p_far;
  wire [2:0]  L_l = ed_first_col ? 3'd7 : left;
  wire signed [4:0] Lc = ga_q[4:0];
  wire [2:0]  d0 = eback ? ga_q[7:5] : (!Lc[4] && Lc >= 5'sd2) ? 3'd0 : 3'd7;
  function [3:0] mn;
    input [3:0] a, b;
    begin mn = (a < b) ? a : b; end
  endfunction
  wire [3:0]  dv4 = mn(mn(mn({1'b0, d0}, {1'b0, L_l} + 4'd2), {1'b0, P_l} + 4'd3),
                      mn({1'b0, P_m} + 4'd2, {1'b0, P_r} + 4'd3));
  wire [2:0]  dv = dv4[2:0];             // <= d0 <= 7

  always @(posedge clk) begin
    done <= 1'b0;
    if (ce) gb_we <= 1'b0;
    if (!rst_n) begin
      st <= S_IDLE; pv <= 1'b0; gb_we <= 1'b0;
    end else if (ce) begin
      // ---- evaluation (word of the cell presented in the last clock) ----
      pv <= 1'b0;
      if (pv) begin
        gb_we <= 1'b1;
        gb_addr <= {ey, ex};
        if (!md) gb_d <= {ga_q[8], 3'd7, 5'd0};
        else begin
          gb_d <= {ga_q[8], dv, ga_q[4:0]};
          rb[ex] <= dv;
          pm1 <= p_mid;
          left <= dv;
        end
        if (last_p) st <= S_DONE;
      end
      case (st)
        S_IDLE: if (start) begin
          md <= mode; back <= 1'b0; x <= 7'd0; y <= 7'd0; st <= S_RUN; gap <= 2'd0;
        end
        S_RUN: begin
          if (gap != 2'd0) gap <= gap - 2'd1;
          else if (!(pv && last_p)) begin
            pv <= 1'b1;
            ex <= x; ey <= y; eback <= back;
            last_p <= 1'b0;
            if (!back) begin
              if (x == 7'd127) begin
                x <= 7'd0;
                if (y == 7'd95) begin
                  if (md) begin back <= 1'b1; x <= 7'd127; y <= 7'd95; gap <= 2'd3; end
                  else last_p <= 1'b1;
                end else y <= y + 7'd1;
              end else x <= x + 7'd1;
            end else begin
              if (x == 7'd0) begin
                x <= 7'd127;
                if (y == 7'd0) last_p <= 1'b1;
                else y <= y - 7'd1;
              end else x <= x - 7'd1;
            end
          end
        end
        S_DONE: begin done <= 1'b1; st <= S_IDLE; end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule
