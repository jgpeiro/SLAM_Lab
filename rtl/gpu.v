/*
 * gpu - display-list scanline renderer and LCD timing (480 x 272, 9 MHz pixel clock from 45 MHz),
 * with the MAP layer that draws the occupancy grid of the SLAM engine (SLAM Lab)
 * SPDX-License-Identifier: MIT
 *
 * While the LCD shows line v from one line buffer, the renderer draws line v+1 into the other:
 * it walks the command list of the current bank (fw/gpu.h) in order and blends every command
 * that covers the line, one pixel per clock. A displayed pixel is replaced by the background
 * colour as it is read, so every line starts empty. A line has 2600 clocks (5 per pixel).
 *
 * Pixel paths (all end in the same blend stage, read-modify-write of the line buffer):
 *   SHAPE / ARC  x -> |dx| -> dx^2 -> (r+1)^2 - d^2 -> * 1/r -> alpha -> * opacity
 *   TEXT / ICON  glyph ROM (4 bits) -> alpha -> * opacity
 *   SPAN         gdata word {bottom, top} -> coverage of the pixel row -> * opacity
 *   MAP          display row of the map (4-bit indices, made by the map fetch unit) -> palette colour
 *
 * Map fetch unit: the map window (MAP0, MAP1) shows grid rows top, top - 1, ... with s screen
 * pixels per cell. One line before a screen line needs a new grid row g, the unit streams grid row
 * g - 1 from the engine (w cells, one per clock) and computes display row g from rows g + 1 (classes),
 * g (cell words) and g - 1 (the stream): base index of the layer, truth and frontier overlays. Rows
 * top + 1 and top are streamed in the vertical blanking. Display rows go to a 2 x 128 x 4 bit buffer
 * selected by the parity of g. fw/gpu.h has the index rules; host/raster.c is the C model.
 * Bit-exact with host/raster.c.
 */

`default_nettype none

module gpu (
    input  wire         clk,
    input  wire         rst_n,

    output wire [8:0]   dl_addr,        // {bank, command}
    input  wire [127:0] dl_data,        // registered read, one clock
    output wire [10:0]  gd_addr,        // {bank, word}
    input  wire [31:0]  gd_data,        // registered read, one clock
    input  wire [31:0]  map0,           // [8:0] x0 [17:9] y0 [20:18] s [21] enable
    input  wire [31:0]  map1,           // [6:0] cell x0 [13:7] top row [21:14] w [28:22] h
    input  wire [4:0]   mapctl,         // [2:0] layer [3] frontier overlay [4] truth overlay
    output reg          mf_req,         // map fetch from the SLAM engine
    output reg  [13:0]  mf_cell,
    output reg  [7:0]   mf_n,
    input  wire         mf_v,
    input  wire [8:0]   mf_d,
    input  wire         mf_busy,
    input  wire         pal_we,         // palette write (CPU)
    input  wire [4:0]   pal_wa,
    input  wire [15:0]  pal_wd,

    input  wire         bank_sel,       // bank to use from the next frame on
    input  wire [15:0]  bg,
    output reg  [31:0]  frame_cnt,
    output reg  [15:0]  stat_max,       // most clocks a line needed
    output reg  [15:0]  stat_over,      // lines that did not finish in time

    output reg          lcd_clk,
    output reg          lcd_de,
    output reg          lcd_hs,
    output reg          lcd_vs,
    output reg  [15:0]  lcd_rgb
);

  // ================================================================
  // LCD timing: 520 x 300 pixel clocks, a pixel = 5 clocks
  // ================================================================
  reg [2:0] pe;
  reg [9:0] h, v;
  wire line_go = (pe == 3'd4) && (h == 10'd519);
  wire [9:0] vn = (v == 10'd299) ? 10'd0 : v + 10'd1;
  always @(posedge clk) begin
    if (!rst_n) begin
      pe <= 3'd0; h <= 10'd0; v <= 10'd0; lcd_clk <= 1'b0;
    end else begin
      pe <= (pe == 3'd4) ? 3'd0 : pe + 3'd1;
      if (pe == 3'd4) begin
        h <= (h == 10'd519) ? 10'd0 : h + 10'd1;
        if (h == 10'd519) v <= vn;
      end
      if (pe == 3'd4) lcd_clk <= 1'b1;
      if (pe == 3'd2) lcd_clk <= 1'b0;
    end
  end

  // ================================================================
  // line buffers
  // ================================================================
  wire        db = v[0];                       // displayed buffer
  reg  [15:0] lb0 [0:511];
  reg  [15:0] lb1 [0:511];
  reg  [15:0] lb0_q, lb1_q;
  wire [8:0]  disp_ra = h[8:0];
  wire        disp_we = (pe == 3'd3) && (h < 10'd480) && (v < 10'd272);
  // renderer side (signals below)
  wire [8:0]  rd_ra;
  reg         wr_we;
  reg  [8:0]  wr_wa;
  reg  [15:0] wr_wd;
  wire [8:0]  ra0 = db ? rd_ra : disp_ra;
  wire [8:0]  ra1 = db ? disp_ra : rd_ra;
  wire        we0 = db ? wr_we : disp_we;
  wire        we1 = db ? disp_we : wr_we;
  wire [8:0]  wa0 = db ? wr_wa : disp_ra;
  wire [8:0]  wa1 = db ? disp_ra : wr_wa;
  wire [15:0] wd0 = db ? wr_wd : bg;
  wire [15:0] wd1 = db ? bg : wr_wd;
  always @(posedge clk) begin
    lb0_q <= lb0[ra0];
    lb1_q <= lb1[ra1];
    if (we0) lb0[wa0] <= wd0;
    if (we1) lb1[wa1] <= wd1;
  end
  wire [15:0] disp_q = db ? lb1_q : lb0_q;
  wire [15:0] rend_q = db ? lb0_q : lb1_q;

  // pixel output: one pixel late, all signals delayed alike
  reg [15:0] pix_q;
  wire       de_now = (h < 10'd480) && (v < 10'd272);
  always @(posedge clk) begin
    if (pe == 3'd3) pix_q <= disp_q;           // address h has been stable since pe 0
    if (pe == 3'd4) begin                      // shown during the next pixel period
      lcd_rgb <= de_now ? pix_q : 16'd0;
      lcd_de  <= de_now;
      lcd_hs  <= !((h >= 10'd493) && (h <= 10'd496));
      lcd_vs  <= !((v >= 10'd281) && (v <= 10'd284));
    end
    if (!rst_n) begin
      lcd_de <= 1'b0; lcd_hs <= 1'b1; lcd_vs <= 1'b1;
    end
  end

  // ================================================================
  // ROMs
  // ================================================================
  reg [3:0]  font_s4 [0:8191];                  // glyphs 0..90 (ASCII 32..122), 2 bits per pixel, 2 pixels per word
  reg [4:0]  widths [0:127];
  (* rom_style = "logic", syn_romstyle = "logic" *) reg [15:0] rec [0:255];   // LUTs: the block RAMs are all used
  initial begin
`include "init_font_s.vh"
`include "init_widths.vh"
`include "init_rec.vh"
  end

  // ================================================================
  // renderer state
  // ================================================================
  // There is no drain between commands: every pixel carries the parameters it still needs, so
  // the next command is set up while the last pixels of the previous one are in flight. The
  // shape path is the longest, so a later command never overtakes an earlier one, and the
  // blend stage forwards the two writes in flight (read-modify-write of the same pixel).
  localparam [3:0] R_IDLE = 4'd0, R_REFETCH = 4'd1, R_DEC = 4'd2, R_SET0 = 4'd3, R_SET1 = 4'd4, R_RUN = 4'd5,
                   R_TFETCH = 4'd6, R_TGET = 4'd7, R_TPIX = 4'd8, R_FLUSH = 4'd9;
  localparam integer FLUSH = 12;

  reg  [3:0]  st;
  reg         bank_l;
  reg  [8:0]  ry;                              // line being rendered
  reg  [7:0]  ci;                              // command index
  reg  [15:0] lclk;                            // clocks spent on this line
  reg  [3:0]  dcnt;

  assign dl_addr = {bank_l, (st == R_DEC) ? ci + 8'd1 : ci};

  // decoded command
  wire [3:0]  q_op = dl_data[31:28];
  wire [8:0]  q_y0 = dl_data[27:19], q_y1 = dl_data[18:10], q_x0 = dl_data[9:1];
  wire [8:0]  q_x1 = dl_data[63:55];
  wire [63:0] q_p  = dl_data[127:64];
  wire        q_active = (ry >= q_y0) && (ry <= q_y1);

  reg  [3:0]  op;
  reg  [8:0]  x0, x1, y0, y1;
  reg  [4:0]  opa;
  reg  [15:0] col;
  reg  [63:0] p;

  // shape / arc parameters
  wire        is_arc = (op == 4'd2);
  wire [10:0] cx = p[10:0];
  wire [9:0]  cy = p[20:11];
  wire [9:0]  ex = is_arc ? 10'd0 : p[30:21];
  wire [9:0]  ey = is_arc ? 10'd0 : p[40:31];
  wire [7:0]  r  = is_arc ? {1'b0, p[27:21]} : p[48:41];
  wire [7:0]  t  = is_arc ? {1'b0, p[34:28]} : p[56:49];
  wire        big = p[35];
  wire signed [7:0] sxv = $signed(p[42:36]), syv = $signed(p[49:43]), exv = $signed(p[56:50]), eyv = $signed(p[63:57]);
  wire [7:0]  ri = r - t;

  // text / icon / span parameters
  wire [11:0] t_addr = p[11:0];
  wire [6:0]  t_len = p[18:12];
  wire        t_font = p[19];
  wire [3:0]  ic_idx = p[3:0];
  wire [9:0]  s_addr = p[9:0];
  wire        s_fill = p[10];
  // map window
  reg  [31:0] map0_l, map1_l;           // map window of the frame, latched with the bank
  reg  [4:0]  mapctl_l;
  wire [8:0]  mw_x0 = map0_l[8:0], mw_y0 = map0_l[17:9];
  wire [2:0]  mw_s = map0_l[20:18];
  wire        mw_en = map0_l[21];
  wire [6:0]  mw_cx0 = map1_l[6:0], mw_top = map1_l[13:7];
  wire [7:0]  mw_w = map1_l[21:14];
  wire [6:0]  mw_h = map1_l[28:22];

  // per-line constants of the current command
  reg  [7:0]  dy;
  reg  [16:0] dy2;
  reg  [16:0] ro2, ri2;
  reg  [15:0] rec_o, rec_i;
  reg  [7:0]  rec_a0, rec_a1;
  reg  [15:0] rec_q0, rec_q1;
  always @(posedge clk) begin
    rec_q0 <= rec[rec_a0];
    rec_q1 <= rec[rec_a1];
  end
  reg signed [21:0] c1, c2;
  reg  [4:0]  row;

  wire [9:0]  py  = {ry, 1'b1};
  wire signed [11:0] dys = $signed({2'b00, py}) - $signed({2'b00, cy});
  wire [11:0] ady = dys[11] ? -dys : dys;
  wire signed [12:0] dye = $signed({1'b0, ady}) - $signed({3'b000, ey});
  wire signed [11:0] dxs0 = $signed({2'b00, x0, 1'b1}) - $signed({1'b0, cx});

  // run counters
  reg  [8:0]  xr;                              // pixel x
  reg  [6:0]  tk;                              // text: character index
  reg  [8:0]  txc;                             // text: x of the current character
  reg  [4:0]  tcol, tw;                        // column in glyph, glyph width
  reg  [6:0]  tg;                              // glyph index
  wire [11:0] tbyte = t_addr + {5'd0, tk};
  wire [9:0]  sj = s_addr + {1'b0, xr - x0};

  assign gd_addr = {bank_l, (op == 4'd5) ? sj : tbyte[11:2]};

  wire [8:0]  dyr = ry - y0;
  // map: column of the current pixel
  reg  [7:0]  mc;
  reg  [2:0]  msub;

  // ---------------- issue registers (stage 0) ----------------
  reg         s0_v;                            // shape pixel
  reg  [8:0]  s0_x;
  reg signed [21:0] s0_c1, s0_c2;
  reg  [10:0] s0_cx;
  reg  [9:0]  s0_ex;
  reg         s0_arc, s0_big, s0_t;
  reg  [16:0] s0_dy2, s0_ro2, s0_ri2;
  reg  [15:0] s0_rco, s0_rci;
  reg  [4:0]  s0_opa;
  reg  [15:0] s0_col;
  reg         g0_v;                            // glyph / icon pixel
  reg  [8:0]  g0_x;
  reg  [1:0]  g0_sel;                          // 0 small font, 1 large font, 2 icon
  reg  [4:0]  g0_opa;
  reg  [15:0] g0_col;
  reg         n0_v;                            // span pixel
  reg  [8:0]  n0_x;
  reg  [4:0]  n0_opa;
  reg  [15:0] n0_col;
  reg         n0_fill;
  reg  [8:0]  n0_bot;
  reg         i0_v;                            // map pixel
  reg  [8:0]  i0_x;
  reg  [6:0]  i0_c;
  reg         i0_ok;
  reg  [4:0]  i0_opa;

  // glyph ROM address (registered read -> data in the next clock)
  wire [10:0] gs_row = {tg[6:0], 4'd0} - {4'd0, tg[6:0]} + {6'd0, row};          // g * 15 + row
  wire [14:0] gs_x12 = {1'b0, gs_row, 3'd0} + {2'b0, gs_row, 2'd0};               // (g * 15 + row) * 12
  wire [9:0]  gl_row = {1'b0, tg[3:0], 4'd0} + {4'd0, tg[3:0], 1'b0} + {5'd0, row};   // g * 18 + row
  wire [8:0]  ic_row = {ic_idx, 4'd0} + {1'b0, ic_idx, 3'd0} + {4'd0, row};          // i * 24 + row
  wire [14:0] fs_a = gs_x12 + {11'd0, 4'd11 - tcol[3:0]};   // rows are stored mirrored (tools/gen_assets.py)
  wire [13:0] fl_a = {gl_row, ~tcol[3:0]};
  wire [13:0] ic_a = {ic_row, 4'd0} + {1'b0, ic_row, 3'd0} + {9'd0, tcol};
  reg  [3:0]  fs_w, fl_q, ic_q;
  reg         fs_h;
  wire [1:0]  fs_b = fs_h ? fs_w[3:2] : fs_w[1:0];
  wire [3:0]  fs_q = {2{fs_b}};                  // 2 -> 4 bits: 0, 5, 10, 15
  always @(posedge clk) begin
    fs_w <= font_s4[fs_a[13:1]];
    fs_h <= fs_a[0];
    fl_q <= 4'd0;                                // the large font and the icons were dropped:
    ic_q <= 4'd0;                                // their two block RAMs went to the CPU
  end

  // ---------------- shape pipeline S1..S6 ----------------
  reg         s1_v, s2_v, s3_v, s4_v, s5_v, s6_v;
  reg  [8:0]  s1_x, s2_x, s3_x, s4_x, s5_x, s6_x;
  reg         s1_in, s2_in, s3_in, s4_in;
  reg  [7:0]  s1_dx;
  reg  [16:0] s2_dx2;
  reg signed [18:0] s3_do, s3_di;
  reg  [31:0] s4_mo, s4_mi;
  reg  [4:0]  s5_a, s6_a;
  reg  [16:0] s1_dy2, s1_ro2, s1_ri2, s2_dy2, s2_ro2, s2_ri2;
  reg  [15:0] s1_rco, s1_rci, s2_rco, s2_rci, s3_rco, s3_rci;
  reg         s1_t, s2_t, s3_t;
  reg  [4:0]  s1_opa, s2_opa, s3_opa, s4_opa, s5_opa;
  reg  [15:0] s1_col, s2_col, s3_col, s4_col, s5_col, s6_col;
  wire [11:0] s0_px = {2'b00, s0_x, 1'b1};
  wire signed [12:0] s0_dxs = $signed({1'b0, s0_px}) - $signed({2'b00, s0_cx});
  wire [11:0] s0_adx = s0_dxs[12] ? -s0_dxs[11:0] : s0_dxs[11:0];
  wire signed [12:0] s0_dxe = $signed({1'b0, s0_adx}) - $signed({3'b000, s0_ex});
  wire [4:0]  s4_ao = (s4_mo[31:12] > 20'd16) ? 5'd16 : s4_mo[16:12];
  wire [4:0]  s4_ai = (s4_mi[31:12] > 20'd16) ? 5'd16 : s4_mi[16:12];
  wire [9:0]  s5_m = s5_a * s5_opa;
  always @(posedge clk) begin
    s1_v <= s0_v; s1_x <= s0_x;
    s1_dx <= s0_dxe[12] ? 8'd0 : (s0_dxe > 13'sd255) ? 8'd255 : s0_dxe[7:0];
    s1_in <= !s0_arc || (s0_big ? (s0_c1 >= 0 || s0_c2 >= 0) : (s0_c1 >= 0 && s0_c2 >= 0));
    s1_dy2 <= s0_dy2; s1_ro2 <= s0_ro2; s1_ri2 <= s0_ri2; s1_rco <= s0_rco; s1_rci <= s0_rci; s1_t <= s0_t;
    s1_opa <= s0_opa; s1_col <= s0_col;
    s2_v <= s1_v; s2_x <= s1_x; s2_in <= s1_in;
    s2_dx2 <= s1_dx * s1_dx;
    s2_dy2 <= s1_dy2; s2_ro2 <= s1_ro2; s2_ri2 <= s1_ri2; s2_rco <= s1_rco; s2_rci <= s1_rci; s2_t <= s1_t;
    s2_opa <= s1_opa; s2_col <= s1_col;
    s3_v <= s2_v; s3_x <= s2_x; s3_in <= s2_in;
    s3_do <= $signed({2'b00, s2_ro2}) - $signed({2'b00, s2_dx2 + s2_dy2});
    s3_di <= $signed({2'b00, s2_ri2}) - $signed({2'b00, s2_dx2 + s2_dy2});
    s3_rco <= s2_rco; s3_rci <= s2_rci; s3_t <= s2_t; s3_opa <= s2_opa; s3_col <= s2_col;
    s4_v <= s3_v; s4_x <= s3_x; s4_in <= s3_in;
    s4_mo <= (s3_do > 0) ? s3_do[16:0] * s3_rco : 32'd0;
    s4_mi <= (s3_di > 0 && s3_t) ? s3_di[16:0] * s3_rci : 32'd0;
    s4_opa <= s3_opa; s4_col <= s3_col;
    s5_v <= s4_v; s5_x <= s4_x;
    s5_a <= !s4_in ? 5'd0 : (s4_ao > s4_ai) ? s4_ao - s4_ai : 5'd0;
    s5_opa <= s4_opa; s5_col <= s4_col;
    s6_v <= s5_v; s6_x <= s5_x;
    s6_a <= s5_m[8:4];
    s6_col <= s5_col;
    if (!rst_n) begin s1_v <= 0; s2_v <= 0; s3_v <= 0; s4_v <= 0; s5_v <= 0; s6_v <= 0; end
  end

  // ---------------- glyph / icon pipeline G1..G2 ----------------
  reg         g1_v, g2_v;
  reg  [8:0]  g1_x, g2_x;
  reg  [4:0]  g1_a, g2_a;
  reg  [15:0] g1_col, g2_col;
  wire [3:0]  g0_a4 = (g0_sel == 2'd2) ? ic_q : (g0_sel == 2'd1) ? fl_q : fs_q;
  wire [4:0]  g0_a16 = {1'b0, g0_a4} + {4'd0, g0_a4[3]};
  wire [9:0]  g0_m = g0_a16 * g0_opa;
  always @(posedge clk) begin
    g1_v <= g0_v; g1_x <= g0_x; g1_a <= g0_m[8:4]; g1_col <= g0_col;   // ROM data of g0 is valid now
    g2_v <= g1_v; g2_x <= g1_x; g2_a <= g1_a; g2_col <= g1_col;
    if (!rst_n) begin g1_v <= 0; g2_v <= 0; end
  end

  // ---------------- span pipeline N1..N2 ----------------
  reg         n1_v, n2_v;
  reg  [8:0]  n1_x, n2_x;
  reg  [4:0]  n1_a, n2_a;
  reg  [15:0] n1_col, n2_col;
  wire [15:0] n_top = {3'd0, ry, 4'd0}, n_bot = n_top + 16'd16;
  wire [15:0] n_lo = gd_data[15:0], n_hi = n0_fill ? {3'd0, n0_bot, 4'd0} : gd_data[31:16];
  wire [15:0] n_b = (n_hi < n_bot) ? n_hi : n_bot;
  wire [15:0] n_t = (n_lo > n_top) ? n_lo : n_top;
  wire signed [16:0] n_c = $signed({1'b0, n_b}) - $signed({1'b0, n_t});
  wire [4:0]  n_a = n_c[16] ? 5'd0 : (n_c > 17'sd16) ? 5'd16 : n_c[4:0];
  wire [9:0]  n_m = n_a * n0_opa;
  always @(posedge clk) begin
    n1_v <= n0_v; n1_x <= n0_x; n1_a <= n_m[8:4]; n1_col <= n0_col;   // gdata of n0 is valid now
    n2_v <= n1_v; n2_x <= n1_x; n2_a <= n1_a; n2_col <= n1_col;
    if (!rst_n) begin n1_v <= 0; n2_v <= 0; end
  end

  // ---------------- map pipeline I1..I2 ----------------
  reg  [15:0] pal [0:31];
  always @(posedge clk) if (pal_we) pal[pal_wa] <= pal_wd;
  reg  [3:0]  dbuf [0:255];                    // display rows {parity, column}
  reg         cur_par;                         // parity of the grid row of the line being rendered
  reg         i1_v, i2_v;
  reg  [8:0]  i1_x, i2_x;
  reg  [4:0]  i1_a, i2_a;
  reg  [15:0] i1_col, i2_col;
  wire [3:0]  i_nib = dbuf[{cur_par, i0_c}];
  always @(posedge clk) begin
    i1_v <= i0_v; i1_x <= i0_x;
    i1_a <= i0_ok ? i0_opa : 5'd0;
    i1_col <= pal[{1'b0, i_nib}];
    i2_v <= i1_v; i2_x <= i1_x; i2_a <= i1_a; i2_col <= i1_col;
    if (!rst_n) begin i1_v <= 0; i2_v <= 0; end
  end

  // ---------------- blend (read-modify-write with forwarding) ----------------
  wire        o_v = s6_v | g2_v | n2_v | i2_v;
  wire [8:0]  o_x = s6_v ? s6_x : g2_v ? g2_x : n2_v ? n2_x : i2_x;
  wire [4:0]  o_a = s6_v ? s6_a : g2_v ? g2_a : n2_v ? n2_a : i2_a;
  wire [15:0] o_col = s6_v ? s6_col : g2_v ? g2_col : n2_v ? n2_col : i2_col;
  assign rd_ra = o_x;
  reg         b1_v;
  reg  [8:0]  b1_x;
  reg  [4:0]  b1_a;
  reg  [15:0] b1_col;
  reg         w2_we;                           // the write that reached the RAM at the last edge
  reg  [8:0]  w2_wa;
  reg  [15:0] w2_wd;
  wire [15:0] dst = (wr_we && wr_wa == b1_x) ? wr_wd : (w2_we && w2_wa == b1_x) ? w2_wd : rend_q;
  wire [4:0]  b1_na = 5'd16 - b1_a;
  wire [9:0]  bl_r = dst[15:11] * b1_na + b1_col[15:11] * b1_a + 10'd8;
  wire [10:0] bl_g = dst[10:5] * b1_na + b1_col[10:5] * b1_a + 11'd8;
  wire [9:0]  bl_b = dst[4:0] * b1_na + b1_col[4:0] * b1_a + 10'd8;
  always @(posedge clk) begin
    b1_v <= o_v && (o_a != 5'd0);
    b1_x <= o_x;
    b1_a <= o_a;
    b1_col <= o_col;
    wr_we <= b1_v;
    wr_wa <= b1_x;
    wr_wd <= {bl_r[8:4], bl_g[9:4], bl_b[8:4]};
    w2_we <= wr_we;
    w2_wa <= wr_wa;
    w2_wd <= wr_wd;
    if (!rst_n) begin b1_v <= 1'b0; wr_we <= 1'b0; w2_we <= 1'b0; end
  end

  // ================================================================
  // sequencer
  // ================================================================
  wire render_line = (vn < 10'd271) || (vn == 10'd299);
  wire [8:0] rn = (vn == 10'd299) ? 9'd0 : vn[8:0] + 9'd1;
  wire [7:0] gsel = (tbyte[1:0] == 2'd0) ? gd_data[7:0] : (tbyte[1:0] == 2'd1) ? gd_data[15:8] :
                    (tbyte[1:0] == 2'd2) ? gd_data[23:16] : gd_data[31:24];
  wire [6:0] gidx = t_font ? ((gsel > 8'd12) ? 7'd0 : {3'b000, gsel[3:0]}) : ((gsel > 8'd95) ? 7'd0 : gsel[6:0]);
  wire [6:0] widx = t_font ? 7'd96 + {2'b00, gidx[4:0]} : gidx;
  wire [4:0] gw = widths[widx];
  wire [4:0] t_h = t_font ? 5'd18 : 5'd15;

  always @(posedge clk) begin
    s0_v <= 1'b0;
    g0_v <= 1'b0;
    n0_v <= 1'b0;
    i0_v <= 1'b0;
    if (st != R_IDLE) lclk <= lclk + 16'd1;
    if (!rst_n) begin
      st <= R_IDLE;
      frame_cnt <= 32'd0;
      stat_max <= 16'd0;
      stat_over <= 16'd0;
      bank_l <= 1'b0;
      map0_l <= 32'd0; map1_l <= 32'd0; mapctl_l <= 5'd0;
    end else if (line_go) begin
      if (st != R_IDLE) stat_over <= stat_over + 16'd1;
      if (vn == 10'd279) begin                 // idle lines: the frame to come takes its bank and map window
        frame_cnt <= frame_cnt + 32'd1;
        bank_l <= bank_sel;
        map0_l <= map0; map1_l <= map1; mapctl_l <= mapctl;
      end
      if (render_line) begin
        ry <= rn;
        ci <= 8'd0;
        lclk <= 16'd0;
        st <= R_REFETCH;
      end else begin
        st <= R_IDLE;
      end
    end else begin
      case (st)
        R_REFETCH: st <= R_DEC;
        R_DEC: begin
          if (q_op == 4'd0) begin
            st <= R_FLUSH;                             // let the last pixels reach the line buffer
            dcnt <= 4'd0;
          end else begin
            ci <= ci + 8'd1;
            if (q_active) begin
              op <= q_op; x0 <= q_x0; x1 <= q_x1; y0 <= q_y0; y1 <= q_y1;
              opa <= dl_data[54:50]; col <= dl_data[47:32]; p <= q_p;
              st <= R_SET0;
            end
          end
        end
        R_SET0: begin
          dy <= dye[12] ? 8'd0 : (dye > 13'sd255) ? 8'd255 : dye[7:0];
          rec_a0 <= r;
          rec_a1 <= ri;
          row <= ry - y0;
          mc <= 8'd0;
          msub <= 3'd0;
          xr <= x0;
          tk <= 7'd0;
          txc <= x0;
          c1 <= sxv * dys - syv * dxs0;
          c2 <= dxs0 * eyv - dys * exv;
          st <= R_SET1;
        end
        R_SET1: begin
          dy2 <= dy * dy;
          ro2 <= ({1'b0, r} + 9'd1) * ({1'b0, r} + 9'd1);
          ri2 <= ({1'b0, ri} + 9'd1) * ({1'b0, ri} + 9'd1);
          st <= (op == 4'd3) ? R_TFETCH : (op == 4'd4) ? R_TPIX : R_RUN;
          tcol <= 5'd0;
          tw <= 5'd24;
          if (op == 4'd3 && dyr >= {4'd0, t_h}) st <= R_REFETCH;
          if (op == 4'd4 && dyr >= 9'd24) st <= R_REFETCH;
        end
        R_RUN: begin                                   // shape, arc, span: one pixel per clock
          if (op == 4'd5) begin
            n0_v <= 1'b1; n0_x <= xr; n0_opa <= opa; n0_col <= col; n0_fill <= s_fill; n0_bot <= y1 + 9'd1;
          end else if (op == 4'd6) begin
            i0_v <= 1'b1; i0_x <= xr; i0_c <= mc[6:0]; i0_ok <= mc < mw_w; i0_opa <= opa;
            if (msub + 3'd1 >= mw_s) begin msub <= 3'd0; mc <= mc + 8'd1; end
            else msub <= msub + 3'd1;
          end else begin
            if (xr == x0) begin rec_o <= rec_q0; rec_i <= rec_q1; end
            s0_v <= 1'b1; s0_x <= xr; s0_c1 <= c1; s0_c2 <= c2;
            s0_cx <= cx; s0_ex <= ex; s0_arc <= is_arc; s0_big <= big; s0_t <= (t != 8'd0);
            s0_dy2 <= dy2; s0_ro2 <= ro2; s0_ri2 <= ri2;
            s0_rco <= (xr == x0) ? rec_q0 : rec_o;
            s0_rci <= (xr == x0) ? rec_q1 : rec_i;
            s0_opa <= opa; s0_col <= col;
            c1 <= c1 - {{13{syv[7]}}, syv, 1'b0};
            c2 <= c2 + {{13{eyv[7]}}, eyv, 1'b0};
          end
          xr <= xr + 9'd1;
          if (xr == x1) st <= R_REFETCH;
        end
        R_TFETCH: begin                                // the gdata word of character tk is read now
          if (tk == t_len || txc > x1) st <= R_REFETCH;
          else st <= R_TGET;
        end
        R_TGET: begin
          tg <= gidx;
          tw <= gw;
          tcol <= 5'd0;
          st <= (gw == 5'd0) ? R_TFETCH : R_TPIX;
          if (gw == 5'd0) tk <= tk + 7'd1;
        end
        R_TPIX: begin                                  // glyph ROM address presented now
          g0_v <= 1'b1;
          g0_x <= txc + {4'd0, tcol};
          g0_sel <= (op == 4'd4) ? 2'd2 : {1'b0, t_font};
          g0_opa <= opa;
          g0_col <= col;
          if (tcol + 5'd1 == tw || txc + {4'd0, tcol} == x1) begin
            txc <= txc + {4'd0, tw};
            tk <= tk + 7'd1;
            st <= (op == 4'd4 || txc + {4'd0, tcol} == x1) ? R_REFETCH : R_TFETCH;
          end
          tcol <= tcol + 5'd1;
        end
        R_FLUSH: begin
          dcnt <= dcnt + 4'd1;
          if (dcnt == FLUSH - 1) begin
            st <= R_IDLE;
            if (lclk > stat_max) stat_max <= lclk;
          end
        end
        default: st <= R_IDLE;
      endcase
    end
  end


  // ================================================================
  // map fetch unit
  // ================================================================
  reg  [1:0]  mA [0:127];                      // classes of grid row g + 1
  reg  [8:0]  mB [0:127];                      // words of grid row g
  localparam [1:0] UNK = 2'd0, FREE = 2'd1, OCC = 2'd2;
  function [1:0] cls;
    input [8:0] w;
    begin cls = w[4] ? (($signed(w[4:0]) <= -5'sd2) ? FREE : UNK) : (($signed(w[4:0]) >= 5'sd2) ? OCC : UNK); end
  endfunction
  reg  [1:0]  f_todo;                          // streams still to do
  reg         f_run, f_virt, f_wait;
  reg  signed [8:0] f_row, f_next;             // row of the (next) stream
  reg  [7:0]  f_c;
  reg  [8:0]  f_bc, f_bl;                      // word of row g at column c, c - 1
  reg  signed [8:0] g_next, g_line;            // grid row of the next line, of the line being rendered
  reg  [2:0]  g_sub;
  reg  [8:0]  ln;                              // the next line
  wire        f_arr = f_run && (f_virt ? 1'b1 : mf_v);
  wire [8:0]  f_word = f_virt ? 9'h002 : mf_d;
  wire [1:0]  cn = cls(f_word);
  wire [1:0]  cc = cls(f_bc);
  wire [1:0]  cl = (f_c == 8'd0) ? OCC : cls(f_bl);
  wire [6:0]  f_cr = f_c[6:0] + 7'd1;
  wire [8:0]  f_br = mB[f_cr];
  wire [1:0]  cr = (f_c + 8'd1 >= mw_w) ? OCC : cls(f_br);
  wire [1:0]  ca = mA[f_c[6:0]];
  wire signed [4:0] fL = f_bc[4:0];
  wire [4:0]  aL = fL[4] ? -fL : fL;
  reg  [3:0]  fidx;
  always @* begin
    case (mapctl_l[2:0])
      3'd1: fidx = (cc == OCC) ? (f_bc[8] ? 4'd2 : 4'd3) : (cc == FREE) ? (f_bc[8] ? 4'd4 : 4'd1) : 4'd0;
      3'd2: fidx = 4'd8 + {2'd0, f_bc[7:6]};
      3'd3: fidx = {1'b0, aL[4:2]};
      default: fidx = {1'b0, f_bc[4:2] ^ 3'b100};
    endcase
    if (mapctl_l[4] && f_bc[8] && cc != OCC) fidx = 4'd15;
    if (mapctl_l[3] && cc == FREE && (ca == UNK || cn == UNK || cl == UNK || cr == UNK)) fidx = 4'd14;
  end
  wire        f_par = f_row[0] ^ 1'b1;         // display row f_row + 1
  wire        f_vrow = (f_row < 0) || (f_row > 9'sd95);
  wire [8:0]  lnn = rn + 9'd1;                 // line prepared at this line_go
  always @(posedge clk) begin
    mf_req <= 1'b0;
    if (!rst_n) begin
      f_run <= 1'b0; f_todo <= 2'd0; f_wait <= 1'b0; cur_par <= 1'b0;
    end else begin
      // ---- line events ----
      if (line_go) begin
        if (vn == 10'd280 && mw_en) begin       // vertical blanking: prime with rows top + 1 and top
          f_todo <= 2'd2; f_next <= {2'b00, mw_top} + 9'sd1;
        end
        if (render_line) begin
          cur_par <= g_next[0];
          g_line <= g_next;
          if (mw_en && lnn >= mw_y0 && {1'b0, lnn} < {1'b0, mw_y0} + {3'd0, mw_h} * {7'd0, mw_s}) begin
            if (lnn == mw_y0) begin g_next <= {2'b00, mw_top}; g_sub <= 3'd0; f_todo <= 2'd1; f_next <= {2'b00, mw_top} - 9'sd1; end
            else if (g_sub + 3'd1 >= mw_s) begin
              g_sub <= 3'd0; g_next <= g_next - 9'sd1; f_todo <= 2'd1; f_next <= g_next - 9'sd2;
            end else g_sub <= g_sub + 3'd1;
          end
        end
      end
      // ---- streams ----
      if (!f_run && !f_wait && f_todo != 2'd0 && !(line_go)) begin
        f_row <= f_next; f_next <= f_next - 9'sd1; f_todo <= f_todo - 2'd1;
        f_c <= 8'd0; f_bc <= mB[0]; f_bl <= 9'h002;
        if ((f_next < 0) || (f_next > 9'sd95)) begin f_virt <= 1'b1; f_run <= 1'b1; end
        else begin
          f_virt <= 1'b0; f_wait <= 1'b1;
          mf_cell <= {f_next[6:0], mw_cx0}; mf_n <= mw_w;
        end
      end
      if (f_wait && !mf_busy && !mf_req) begin mf_req <= 1'b1; f_wait <= 1'b0; f_run <= 1'b1; end
      if (f_arr) begin
        dbuf[{f_par, f_c[6:0]}] <= fidx;
        mA[f_c[6:0]] <= cc;
        mB[f_c[6:0]] <= f_word;
        f_bl <= f_bc;
        f_bc <= f_br;
        f_c <= f_c + 8'd1;
        if (f_c + 8'd1 == mw_w) f_run <= 1'b0;
      end
    end
  end

endmodule
