/*
 * slam.v - SLAM engine: registers, scan buffer, slice table, grid RAM (128 x 96 x 9 bit, two ports),
 * VRAM (1024 x 32), job sequencer, the units (slam_rcu, slam_lfb, slam_csm, slam_gsu) and the map fetch
 * port of the renderer. (The vector unit of the design document became the CPU's floating-point unit, fpu.v.) Register map: fw/slam.h.
 *
 * Grid: one read port (units, the map fetch with priority, the CPU window) and one write port (units,
 * CPU window): a simple dual-port block RAM, 2048 x 9 per block. While the map fetch holds port A, the units
 * stop (ce = 0); the read data that arrived in the first stalled clock is held and handed to the
 * units in the first clock after the stall, so they see the same data as without the stall.
 * The CPU windows (scan buffer, slice table, VRAM, grid) wait while a job runs.
 * SPDX-License-Identifier: MIT
 */
`default_nettype none

module slam (
    input  wire        clk,
    input  wire        rst_n,
    // CPU
    input  wire        sel_r,           // region 5: registers, scan buffer, slice table
    input  wire        sel_v,           // region 6: VRAM
    input  wire        sel_g,           // region 7: grid window
    input  wire        wr,
    input  wire [15:0] addr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,
    output reg         ready,
    output wire        busy_o,
    // map fetch (renderer)
    input  wire        mf_req,
    input  wire [13:0] mf_cell,
    input  wire [7:0]  mf_n,
    output reg         mf_v,
    output wire [8:0]  mf_d,
    output wire        mf_busy
);
  // ================================================================ memories
  reg  [8:0]  grid [0:12287];
  reg  [31:0] vram [0:1023];
  reg  [16:0] scan [0:127];
  reg  [31:0] slice [0:31];

  reg  [13:0] pa_addr, pb_addr;          // read port, write port
  reg         pb_we;
  reg  [8:0]  pb_d;
  reg  [8:0]  qa_raw;
  always @(posedge clk) begin
    qa_raw <= grid[pa_addr];
    if (pb_we) grid[pb_addr] <= pb_d;
  end
  reg  [9:0]  v_ra, v_wa;
  reg         v_we;
  reg  [31:0] v_wd;
  reg  [31:0] vq_raw;
  always @(posedge clk) begin
    vq_raw <= vram[v_ra];
    if (v_we) vram[v_wa] <= v_wd;
  end

  // ================================================================ registers
  reg  [31:0] r_pose_x, r_pose_y, r_pose_cs, r_beams, r_range, r_lodds, r_seed, r_wtab0, r_wtab1, r_win, r_step,
              r_vptr, r_nlist;
  reg         busy, done_f, err_f;
  reg  [4:0]  op, last_op;
  reg  [15:0] jobs;
  reg  [31:0] cycles, busy_acc;
  assign busy_o = busy;

  // ================================================================ map fetch and stall
  reg         f_act;
  reg  [13:0] f_cell;
  reg  [7:0]  f_cnt;
  wire        ce = !f_act;
  reg         ce_d;
  reg  [8:0]  ha;
  reg  [31:0] hv;
  always @(posedge clk) begin
    ce_d <= ce;
    if (!ce && ce_d) begin ha <= qa_raw; hv <= vq_raw; end
    if (!rst_n) ce_d <= 1'b1;
  end
  wire        resume = ce && !ce_d;
  wire [8:0]  ga_q = resume ? ha : qa_raw;
  wire [31:0] vq = resume ? hv : vq_raw;
  assign mf_d = qa_raw;
  assign mf_busy = f_act;
  always @(posedge clk) begin
    mf_v <= f_act;
    if (!rst_n) begin
      f_act <= 1'b0; mf_v <= 1'b0;
    end else if (f_act) begin
      f_cell <= f_cell + 14'd1;
      f_cnt <= f_cnt - 8'd1;
      if (f_cnt == 8'd1) f_act <= 1'b0;
    end else if (mf_req && mf_n != 8'd0) begin
      f_act <= 1'b1; f_cell <= mf_cell; f_cnt <= mf_n;
    end
  end

  // ================================================================ units
  wire        is_rcu = (op == 5'd2) || (op == 5'd3) || (op == 5'd8);
  wire        is_lfb = (op == 5'd1) || (op == 5'd4);
  wire        is_csm = (op == 5'd5);
  wire        is_gsu = (op == 5'd7);
  reg         go;                       // start pulse (one active clock)

  wire        rcu_done, rcu_sb_we, rcu_gb_we, rcu_vw_we, rcu_seed_we;
  wire [6:0]  rcu_sb_addr;
  wire [16:0] rcu_sb_d;
  wire [13:0] rcu_ga, rcu_gb_addr;
  wire [8:0]  rcu_gb_d;
  wire [9:0]  rcu_vr, rcu_vw_addr;
  wire [31:0] rcu_vw_d, rcu_seed;
  slam_rcu u_rcu (
      .clk(clk), .rst_n(rst_n), .ce(ce), .start(go && is_rcu),
      .mode(op == 5'd2 ? 2'd0 : op == 5'd3 ? 2'd1 : 2'd2), .done(rcu_done),
      .r_pose_x(r_pose_x), .r_pose_y(r_pose_y), .r_pose_cs(r_pose_cs), .r_beams(r_beams), .r_range(r_range),
      .r_lodds(r_lodds), .r_nlist(r_nlist), .r_vptr(r_vptr), .r_seed(r_seed), .seed_out(rcu_seed), .seed_we(rcu_seed_we),
      .sb_addr(rcu_sb_addr), .sb_q(scan[sb_ra]), .sb_we(rcu_sb_we), .sb_d(rcu_sb_d),
      .ga_addr(rcu_ga), .ga_q(ga_q), .gb_we(rcu_gb_we), .gb_addr(rcu_gb_addr), .gb_d(rcu_gb_d),
      .vr_addr(rcu_vr), .vq(vq), .vw_we(rcu_vw_we), .vw_addr(rcu_vw_addr), .vw_d(rcu_vw_d));

  wire        lfb_done, lfb_gb_we;
  wire [13:0] lfb_ga, lfb_gb_addr;
  wire [8:0]  lfb_gb_d;
  slam_lfb u_lfb (
      .clk(clk), .rst_n(rst_n), .ce(ce), .start(go && is_lfb), .mode(op == 5'd4), .done(lfb_done),
      .ga_addr(lfb_ga), .ga_q(ga_q), .gb_we(lfb_gb_we), .gb_addr(lfb_gb_addr), .gb_d(lfb_gb_d));

  wire        csm_done, csm_vw_we;
  wire [6:0]  csm_sb_addr;
  wire [4:0]  csm_sl_addr;
  wire [13:0] csm_ga;
  wire [9:0]  csm_vw_addr;
  wire [31:0] csm_vw_d, csm_best, csm_best_s;
  slam_csm u_csm (
      .clk(clk), .rst_n(rst_n), .ce(ce), .start(go && is_csm), .done(csm_done),
      .r_pose_x(r_pose_x), .r_pose_y(r_pose_y), .r_beams(r_beams), .r_win(r_win), .r_step(r_step), .r_vptr(r_vptr),
      .r_wtab0(r_wtab0), .r_wtab1(r_wtab1),
      .sb_addr(csm_sb_addr), .sb_q(scan[sb_ra]), .sl_addr(csm_sl_addr), .sl_q(slice[sl_ra]),
      .ga_addr(csm_ga), .ga_q(ga_q),
      .vw_we(csm_vw_we), .vw_addr(csm_vw_addr), .vw_d(csm_vw_d), .best_o(csm_best), .best_s(csm_best_s));

  wire        gsu_done, gsu_vw_we;
  wire [13:0] gsu_ga;
  wire [9:0]  gsu_vw_addr;
  wire [31:0] gsu_vw_d, n_free, n_unk, n_occ, h_sum, n_front, n_tp, n_fp, n_fn;
  slam_gsu u_gsu (
      .clk(clk), .rst_n(rst_n), .ce(ce), .start(go && is_gsu), .done(gsu_done), .r_vptr(r_vptr),
      .ga_addr(gsu_ga), .ga_q(ga_q), .vw_we(gsu_vw_we), .vw_addr(gsu_vw_addr), .vw_d(gsu_vw_d),
      .n_free(n_free), .n_unk(n_unk), .n_occ(n_occ), .h_sum(h_sum), .n_front(n_front), .n_tp(n_tp), .n_fp(n_fp),
      .n_fn(n_fn));

  wire        unit_done = rcu_done | lfb_done | csm_done | gsu_done;

  // ================================================================ CPU access
  wire        acc_r = sel_r && !ready;
  wire        win_scan = addr[11:9] == 3'b001;             // 0x200..0x3FF
  wire        win_slice = addr[11:7] == 5'b01000;          // 0x400..0x47F
  wire        cpu_mem = (sel_r && (win_scan || win_slice)) || sel_v || sel_g;
  wire        grant = cpu_mem && !ready && !busy && !f_act && !mf_req;
  reg         g_pend, v_pend;                              // read in flight

  // asynchronous read addresses of the small memories
  wire [6:0]  sb_ra = busy ? (is_csm ? csm_sb_addr : rcu_sb_addr) : addr[8:2];
  wire [4:0]  sl_ra = busy ? csm_sl_addr : addr[6:2];

  // memory port multiplexers
  always @* begin
    pa_addr = f_act ? f_cell : busy ? (is_rcu ? rcu_ga : is_lfb ? lfb_ga : is_csm ? csm_ga : gsu_ga) : addr[15:2];
    pb_addr = busy ? (is_rcu ? rcu_gb_addr : lfb_gb_addr) : addr[15:2];
    pb_we = busy ? ce && ((is_rcu && rcu_gb_we) || (is_lfb && lfb_gb_we)) : (grant && sel_g && wr);
    pb_d = busy ? (is_rcu ? rcu_gb_d : lfb_gb_d) : wdata[8:0];
    v_ra = busy ? rcu_vr : addr[11:2];
    v_we = busy ? ce && ((is_rcu && rcu_vw_we) || (is_csm && csm_vw_we) || (is_gsu && gsu_vw_we))
                : (grant && sel_v && wr);
    v_wa = busy ? (is_rcu ? rcu_vw_addr : is_csm ? csm_vw_addr : gsu_vw_addr) : addr[11:2];
    v_wd = busy ? (is_rcu ? rcu_vw_d : is_csm ? csm_vw_d : gsu_vw_d) : wdata;
  end

  // register read-back
  reg  [31:0] reg_q;
  always @* begin
    case (addr[7:2])
      6'h01: reg_q = {jobs, 3'd0, last_op, 5'd0, err_f, done_f, busy};
      6'h02: reg_q = cycles;
      6'h03: reg_q = busy_acc;
      6'h04: reg_q = r_pose_x;  6'h05: reg_q = r_pose_y;  6'h06: reg_q = r_pose_cs; 6'h07: reg_q = r_beams;
      6'h08: reg_q = r_range;   6'h09: reg_q = r_lodds;   6'h0A: reg_q = r_seed;    6'h0B: reg_q = r_wtab0;
      6'h0C: reg_q = r_wtab1;   6'h0D: reg_q = r_win;     6'h0E: reg_q = r_step;    6'h0F: reg_q = r_vptr;
      6'h10: reg_q = r_nlist;   6'h11: reg_q = csm_best;  6'h12: reg_q = csm_best_s;
      6'h14: reg_q = n_free;    6'h15: reg_q = n_unk;     6'h16: reg_q = n_occ;     6'h17: reg_q = h_sum;
      6'h18: reg_q = n_front;   6'h19: reg_q = n_tp;      6'h1A: reg_q = n_fp;      6'h1B: reg_q = n_fn;
      default: reg_q = 32'd0;
    endcase
  end

  always @(posedge clk) begin
    ready <= 1'b0;
    if (ce) go <= 1'b0;                                        // the units take the start in an active clock
    if (busy) begin cycles <= cycles + 32'd1; busy_acc <= busy_acc + 32'd1; end
    if (rcu_seed_we && ce) r_seed <= rcu_seed;
    if (rcu_sb_we && ce && busy) scan[rcu_sb_addr] <= rcu_sb_d;
    if (unit_done) begin busy <= 1'b0; done_f <= 1'b1; jobs <= jobs + 16'd1; end
    // ---- CPU ----
    if (g_pend) begin g_pend <= 1'b0; ready <= 1'b1; rdata <= {23'd0, qa_raw}; end
    if (v_pend) begin v_pend <= 1'b0; ready <= 1'b1; rdata <= vq_raw; end
    if (acc_r && !(win_scan || win_slice)) begin               // registers: answer at once
      ready <= 1'b1;
      rdata <= reg_q;
      if (wr) case (addr[7:2])
        6'h00: if (busy) err_f <= 1'b1;
               else begin
                 op <= wdata[4:0]; last_op <= wdata[4:0]; busy <= 1'b1; done_f <= 1'b0; err_f <= 1'b0; cycles <= 32'd0;
                 go <= 1'b1;
               end
        6'h03: busy_acc <= wdata;
        6'h04: r_pose_x <= wdata;  6'h05: r_pose_y <= wdata;  6'h06: r_pose_cs <= wdata; 6'h07: r_beams <= wdata;
        6'h08: r_range <= wdata;   6'h09: r_lodds <= wdata;   6'h0A: r_seed <= wdata;    6'h0B: r_wtab0 <= wdata;
        6'h0C: r_wtab1 <= wdata;   6'h0D: r_win <= wdata;     6'h0E: r_step <= wdata;    6'h0F: r_vptr <= wdata;
        6'h10: r_nlist <= wdata;
        default: ;
      endcase
    end
    if (grant && !g_pend && !v_pend) begin
      if (sel_r) begin                                         // scan buffer, slice table (asynchronous)
        ready <= 1'b1;
        rdata <= win_scan ? {15'd0, scan[addr[8:2]]} : slice[addr[6:2]];
        if (wr && win_scan) scan[addr[8:2]] <= {wdata[16], 1'b0, wdata[14:0]};
        if (wr && win_slice) slice[addr[6:2]] <= wdata;
      end else if (wr) ready <= 1'b1;                          // VRAM / grid write (port muxes above)
      else if (sel_g) g_pend <= 1'b1;
      else v_pend <= 1'b1;
    end
    // a job without a unit ends at once
    if (go && ce && !(is_rcu || is_lfb || is_csm || is_gsu)) begin busy <= 1'b0; done_f <= 1'b1; jobs <= jobs + 16'd1; end
    if (!rst_n) begin
      busy <= 1'b0; done_f <= 1'b0; err_f <= 1'b0; op <= 5'd0; last_op <= 5'd0; jobs <= 16'd0; busy_acc <= 32'd0;
      cycles <= 32'd0; g_pend <= 1'b0; v_pend <= 1'b0; ready <= 1'b0; go <= 1'b0;
    end
  end
endmodule
