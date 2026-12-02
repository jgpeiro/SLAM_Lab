// gpu with display-list and gdata memories and a grid with the map fetch port of the SLAM engine
// (same timing as rtl/slam.v), for tb_gpu.cpp (memories are loaded by the testbench)
`default_nettype none
module gpu_wrap (input wire clk, input wire rst_n, input wire bank_sel, input wire [15:0] bg,
                 input wire pal_we, input wire [4:0] pal_wa, input wire [15:0] pal_wd,
                 input wire [31:0] map0, input wire [31:0] map1, input wire [4:0] mapctl,
                 output wire lcd_clk, output wire lcd_de, output wire lcd_hs, output wire lcd_vs,
                 output wire [15:0] lcd_rgb, output wire [31:0] frame_cnt, output wire [15:0] stat_max,
                 output wire [15:0] stat_over);
  reg [127:0] dl [0:511];
  reg [31:0]  gd [0:2047];
  reg [8:0]   grid [0:16383];
  wire [8:0]  dl_addr;
  wire [10:0] gd_addr;
  reg [127:0] dl_q;
  reg [31:0]  gd_q;
  always @(posedge clk) begin dl_q <= dl[dl_addr]; gd_q <= gd[gd_addr]; end
  wire        mf_req;
  wire [13:0] mf_cell;
  wire [7:0]  mf_n;
  reg         f_act, mf_v;
  reg  [13:0] f_cell;
  reg  [7:0]  f_cnt;
  reg  [8:0]  qa;
  always @(posedge clk) begin
    qa <= grid[f_cell];
    mf_v <= f_act;
    if (!rst_n) begin f_act <= 1'b0; mf_v <= 1'b0; end
    else if (f_act) begin f_cell <= f_cell + 14'd1; f_cnt <= f_cnt - 8'd1; if (f_cnt == 8'd1) f_act <= 1'b0; end
    else if (mf_req && mf_n != 8'd0) begin f_act <= 1'b1; f_cell <= mf_cell; f_cnt <= mf_n; end
  end
  gpu u_gpu (.clk(clk), .rst_n(rst_n), .dl_addr(dl_addr), .dl_data(dl_q), .gd_addr(gd_addr), .gd_data(gd_q),
             .map0(map0), .map1(map1), .mapctl(mapctl), .mf_req(mf_req), .mf_cell(mf_cell), .mf_n(mf_n), .mf_v(mf_v),
             .mf_d(qa), .mf_busy(f_act), .pal_we(pal_we), .pal_wa(pal_wa), .pal_wd(pal_wd),
             .bank_sel(bank_sel), .bg(bg), .frame_cnt(frame_cnt), .stat_max(stat_max), .stat_over(stat_over),
             .lcd_clk(lcd_clk), .lcd_de(lcd_de), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_rgb(lcd_rgb));
endmodule
