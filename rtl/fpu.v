/*
 * fpu.v - single-precision floating point for the PicoRV32 on its co-processor interface (PCPI): the
 * Zfinx instructions (floats in the integer registers) that clang emits for -march=rv32imc_zfinx with
 * -ffp-contract=off:  fadd.s fsub.s fmul.s fdiv.s fsqrt.s fsgnj[n|x].s fmin.s fmax.s feq.s flt.s fle.s
 * fcvt.w[u].s (round towards zero) fcvt.s.w[u] fclass.s.
 * Round to nearest even, subnormal inputs read as zero, subnormal results flushed to zero: bit-exact with
 * fw/fp.c and with SSE (FTZ, DAZ), so the board, the PC build and the browser compute the same numbers.
 * Add and multiply are the pipelines of slam_fpu.v; divide and square root are digit recurrences
 * (26 and 25 steps), the conversions shift one bit per clock.   SPDX-License-Identifier: MIT
 */
`default_nettype none

module fpu (
    input  wire        clk,
    input  wire        resetn,
    input  wire        pcpi_valid,
    input  wire [31:0] pcpi_insn,
    input  wire [31:0] pcpi_rs1,
    input  wire [31:0] pcpi_rs2,
    output reg         pcpi_wr,
    output reg  [31:0] pcpi_rd,
    output wire        pcpi_wait,
    output reg         pcpi_ready
);
  wire [6:0] f7  = pcpi_insn[31:25];
  wire [2:0] f3  = pcpi_insn[14:12];
  wire       is_fp = pcpi_insn[6:0] == 7'b1010011;
  assign pcpi_wait = pcpi_valid && is_fp;

  wire [31:0] a = pcpi_rs1, b = pcpi_rs2;
  wire        sa = a[31], sb = b[31];
  wire [7:0]  ea = a[30:23], eb = b[30:23];

  // ---------------- add / subtract, multiply (pipelines run all the time) ----------------
  wire [31:0] add_y, mul_y;
  slam_fadd u_add (.clk(clk), .ce(1'b1), .a_in(a), .b_in({b[31] ^ (f7 == 7'b0000100), b[30:0]}), .y(add_y));
  slam_fmul u_mul (.clk(clk), .ce(1'b1), .a(a), .b(b), .y(mul_y));

  // ---------------- compare (DAZ: subnormals are zero, -0 = +0) ----------------
  wire [31:0] ca = (ea == 8'd0) ? 32'd0 : a, cb = (eb == 8'd0) ? 32'd0 : b;
  wire        nan_a = (ea == 8'hFF) && |a[22:0], nan_b = (eb == 8'hFF) && |b[22:0];
  wire        c_eq = !nan_a && !nan_b && ca == cb;
  wire        mag_lt = ca[30:0] < cb[30:0];
  wire        c_lt = !nan_a && !nan_b && !c_eq &&
                     ((ca[31] && !cb[31]) || (!ca[31] && !cb[31] && mag_lt) || (ca[31] && cb[31] && !mag_lt));

  // ---------------- state machine ----------------
  localparam S_IDLE = 3'd0, S_PIPE = 3'd1, S_DIV = 3'd2, S_SQRT = 3'd3, S_I2F = 3'd4, S_F2I = 3'd5, S_DONE = 3'd6;
  reg  [2:0]  st;
  reg         busy, done;
  reg  [4:0]  cnt;
  reg         use_mul, rs;               // pipeline result select; result sign
  reg  [9:0]  re;                        // result exponent (signed)
  reg  [31:0] res;
  // divide / square root
  reg  [25:0] q;
  reg  [26:0] r;                         // division remainder / square-root remainder
  reg  [23:0] dm;                        // divisor mantissa
  reg  [49:0] x;                         // square-root radicand, two bits per step
  reg  [24:0] sr;                        // square-root result
  // conversions
  reg  [31:0] u;
  reg         uns, neg_res;

  wire [26:0] dsub = r - {3'd0, dm};
  wire [26:0] srem = {r[24:0], x[49:48]};
  wire [26:0] st_t = {sr, 2'b01};
  wire        sq_ge = srem >= st_t;

  // rounding of the divide: q = 1 + 23 + 2 bits, sticky = remainder != 0
  wire [23:0] dv_m  = q[25:2];
  wire        dv_up = q[1] && (q[0] || (r != 27'd0) || dv_m[0]);
  wire [24:0] dv_r  = {1'b0, dv_m} + {24'd0, dv_up};
  wire [9:0]  dv_e  = re + {9'd0, dv_r[24]};
  wire [22:0] dv_f  = dv_r[24] ? dv_r[23:1] : dv_r[22:0];
  // rounding of the square root: sr = 24 + 1 bits, sticky = remainder != 0
  wire [23:0] sq_m  = sr[24:1];
  wire        sq_up = sr[0] && ((r != 27'd0) || sq_m[0]);
  wire [24:0] sq_r  = {1'b0, sq_m} + {24'd0, sq_up};
  wire [9:0]  sq_x  = re + (sq_r[24] ? 10'd2 : 10'd0);
  wire [22:0] sq_f  = sq_r[24] ? sq_r[23:1] : sq_r[22:0];
  wire [9:0]  sq_e  = {sq_x[9], sq_x[9:1]} + 10'd127;
  // rounding of int -> float: u normalised (bit 31 set)
  wire [23:0] if_m  = u[31:8];
  wire        if_up = u[7] && (|u[6:0] || if_m[0]);
  wire [24:0] if_r  = {1'b0, if_m} + {24'd0, if_up};
  wire [9:0]  if_e  = re + {9'd0, if_r[24]};
  wire [22:0] if_f  = if_r[24] ? if_r[23:1] : if_r[22:0];

  always @(posedge clk) begin
    pcpi_ready <= 1'b0;
    pcpi_wr <= 1'b0;
    if (!resetn) begin
      st <= S_IDLE; busy <= 1'b0; done <= 1'b0;
    end else if (!pcpi_valid) begin
      st <= S_IDLE; busy <= 1'b0; done <= 1'b0;
    end else if (is_fp && !busy && !done) begin
      busy <= 1'b1;
      cnt <= 5'd0;
      rs <= sa ^ sb;
      st <= S_DONE;
      case (f7)
        7'b0000000, 7'b0000100: begin st <= S_PIPE; use_mul <= 1'b0; end
        7'b0001000: begin st <= S_PIPE; use_mul <= 1'b1; end
        7'b0001100: begin                                        // divide
          if (eb == 8'd0) res <= (ea == 8'd0) ? 32'h7FC00000 : {sa ^ sb, 8'hFF, 23'd0};
          else if (ea == 8'd0) res <= {sa ^ sb, 31'd0};
          else if (ea == 8'hFF) res <= {sa ^ sb, 8'hFF, 23'd0};
          else if (eb == 8'hFF) res <= {sa ^ sb, 31'd0};
          else begin
            st <= S_DIV;
            dm <= {1'b1, b[22:0]};
            q <= 26'd0;
            if ({1'b1, a[22:0]} < {1'b1, b[22:0]}) begin
              r <= {2'd0, 1'b1, a[22:0], 1'b0};
              re <= {2'd0, ea} - {2'd0, eb} + 10'd126;
            end else begin
              r <= {3'd0, 1'b1, a[22:0]};
              re <= {2'd0, ea} - {2'd0, eb} + 10'd127;
            end
          end
        end
        7'b0101100: begin                                        // square root
          if (ea == 8'd0) res <= {sa, 31'd0};
          else if (sa) res <= 32'h7FC00000;
          else if (ea == 8'hFF) res <= a;
          else begin
            st <= S_SQRT;
            r <= 27'd0; sr <= 25'd0; q <= 26'd0;
            // x = m << 25 (<< 26 for an odd exponent); value = x 2^(ex - 48), ex = e - 127 made even
            if (ea[0]) begin x <= {1'b0, 1'b1, a[22:0], 25'd0}; re <= {2'd0, ea} - 10'd127; end
            else begin x <= {1'b1, a[22:0], 26'd0}; re <= {2'd0, ea} - 10'd128; end
          end
        end
        7'b0010000: res <= {(f3 == 3'b000) ? sb : (f3 == 3'b001) ? ~sb : sa ^ sb, a[30:0]};   // sign injection
        7'b0010100: res <= ((f3 == 3'b000) ^ c_lt) ? b : a;                                     // min, max
        7'b1010000: res <= {31'd0, (f3 == 3'b010) ? c_eq : (f3 == 3'b001) ? c_lt : (c_lt || c_eq)};
        7'b1110000: res <= {22'd0, ea == 8'hFF && a[22], ea == 8'hFF && !a[22] && |a[21:0],               // fclass
                            !sa && ea == 8'hFF && a[22:0] == 23'd0, !sa && ea != 8'd0 && ea != 8'hFF,
                            !sa && ea == 8'd0 && |a[22:0], !sa && ea == 8'd0 && a[22:0] == 23'd0,
                            sa && ea == 8'd0 && a[22:0] == 23'd0, sa && ea == 8'd0 && |a[22:0],
                            sa && ea != 8'd0 && ea != 8'hFF, sa && ea == 8'hFF && a[22:0] == 23'd0};
        7'b1101000: begin                                        // int -> float
          uns <= pcpi_insn[20];
          if (a == 32'd0) res <= 32'd0;
          else begin
            st <= S_I2F;
            rs <= !pcpi_insn[20] && a[31];
            u <= (!pcpi_insn[20] && a[31]) ? -a : a;
            re <= 10'd158;                                       // 31 + 127
          end
        end
        7'b1100000: begin                                        // float -> int, towards zero
          uns <= pcpi_insn[20];
          neg_res <= sa;
          if (ea < 8'd127) res <= 32'd0;
          else if (pcpi_insn[20] && sa) res <= 32'd0;
          else if (pcpi_insn[20] ? ea > 8'd158 : ea > 8'd157) res <= pcpi_insn[20] ? 32'hFFFFFFFF : (sa ? 32'h80000000 : 32'h7FFFFFFF);
          else begin
            st <= S_F2I;
            u <= {8'd0, 1'b1, a[22:0]};
            re <= {2'd0, ea} - 10'd150;                          // shift: e - 23
          end
        end
        default: res <= 32'd0;
      endcase
    end else if (busy) begin
      case (st)
        S_PIPE: begin
          cnt <= cnt + 5'd1;
          if (cnt == (use_mul ? 5'd1 : 5'd2)) begin res <= use_mul ? mul_y : add_y; st <= S_DONE; end
        end
        S_DIV: begin
          cnt <= cnt + 5'd1;
          q <= {q[24:0], ~dsub[26]};
          r <= {(dsub[26] ? r[25:0] : dsub[25:0]), 1'b0};
          if (cnt == 5'd25) st <= S_DONE + 3'd1;                 // S_RDIV
        end
        S_SQRT: begin
          cnt <= cnt + 5'd1;
          x <= {x[47:0], 2'b00};
          r <= sq_ge ? srem - st_t : srem;
          sr <= {sr[23:0], sq_ge};
          if (cnt == 5'd24) st <= S_DONE + 3'd1;                 // S_RSQRT
        end
        S_I2F: begin
          if (u[31]) begin
            res <= {rs, if_e[7:0], if_f};
            st <= S_DONE;
          end else begin
            u <= {u[30:0], 1'b0};
            re <= re - 10'd1;
          end
        end
        S_F2I: begin
          if (re == 10'd0) begin
            res <= (neg_res && !uns) ? -u : u;
            st <= S_DONE;
          end else if (re[9]) begin
            u <= {1'b0, u[31:1]}; re <= re + 10'd1;
          end else begin
            u <= {u[30:0], 1'b0}; re <= re - 10'd1;
          end
        end
        3'd7: begin                                              // round the divide or the square root
          st <= S_DONE;
          if (q != 26'd0) begin
            if (!dv_e[9] && dv_e >= 10'd255) res <= {rs, 8'hFF, 23'd0};
            else if (dv_e[9] || dv_e == 10'd0) res <= {rs, 31'd0};
            else res <= {rs, dv_e[7:0], dv_f};
          end else
            res <= {1'b0, sq_e[7:0], sq_f};
        end
        S_DONE: begin
          pcpi_ready <= 1'b1;
          pcpi_wr <= 1'b1;
          pcpi_rd <= res;
          busy <= 1'b0;
          done <= 1'b1;
        end
        default: st <= S_DONE;
      endcase
    end
  end
endmodule
