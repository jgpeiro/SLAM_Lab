/*
 * soc - SLAM Lab: PicoRV32 (RV32IMC) + 48 KB RAM + display-list renderer with the MAP layer + SLAM
 * engine + I/O (keys, DIP switches, LEDs, rotary encoder, UART). Memory map: fw/hw.h, fw/slam.h.
 * SPDX-License-Identifier: MIT
 *
 * Everything runs on one 45 MHz clock; the LCD pixel clock (9 MHz) is made by gpu.
 */

`default_nettype none

module soc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [2:0]  keys,           // synchronised, 1 = pressed: Key1, Key2, Key3
    input  wire [4:0]  dip,            // synchronised, 1 = on
    input  wire        enc_clk,        // rotary encoder pins (raw, active low, pull-ups)
    input  wire        enc_dt,
    input  wire        enc_sw,
    input  wire        uart_rx,
    output wire        uart_tx,
    output reg  [3:0]  leds,           // 1 = on
    output wire        lcd_clk,
    output wire        lcd_de,
    output wire        lcd_hs,
    output wire        lcd_vs,
    output wire [15:0] lcd_rgb,
    output wire        trap
);

  // ---------------- CPU ----------------
  wire        mem_valid, mem_instr;
  reg         mem_ready_r;
  wire        sl_ready;
  wire        mem_ready = mem_ready_r | sl_ready;
  wire [31:0] mem_addr, mem_wdata;
  wire [3:0]  mem_wstrb;
  wire [31:0] mem_rdata;

  wire        pcpi_valid, pcpi_wr, pcpi_wait, pcpi_ready;
  wire [31:0] pcpi_insn, pcpi_rs1, pcpi_rs2, pcpi_rd;
  picorv32 #(
      .ENABLE_COUNTERS(0), .ENABLE_COUNTERS64(0), .BARREL_SHIFTER(1), .COMPRESSED_ISA(1),
      .ENABLE_FAST_MUL(1), .ENABLE_DIV(1), .CATCH_MISALIGN(0), .CATCH_ILLINSN(0), .ENABLE_PCPI(1),
      .PROGADDR_RESET(32'h0), .STACKADDR(32'hE000)
  ) u_cpu (
      .clk(clk), .resetn(rst_n), .trap(trap),
      .mem_valid(mem_valid), .mem_instr(mem_instr), .mem_ready(mem_ready), .mem_addr(mem_addr),
      .mem_wdata(mem_wdata), .mem_wstrb(mem_wstrb), .mem_rdata(mem_rdata),
      .mem_la_read(), .mem_la_write(), .mem_la_addr(), .mem_la_wdata(), .mem_la_wstrb(),
      .pcpi_valid(pcpi_valid), .pcpi_insn(pcpi_insn), .pcpi_rs1(pcpi_rs1), .pcpi_rs2(pcpi_rs2), .pcpi_wr(pcpi_wr),
      .pcpi_rd(pcpi_rd), .pcpi_wait(pcpi_wait), .pcpi_ready(pcpi_ready), .irq(32'd0), .eoi(), .trace_valid(), .trace_data());

  // ---------------- floating point for the CPU (Zfinx on the co-processor interface) ----------------
  fpu u_fpu (.clk(clk), .resetn(rst_n), .pcpi_valid(pcpi_valid), .pcpi_insn(pcpi_insn), .pcpi_rs1(pcpi_rs1),
             .pcpi_rs2(pcpi_rs2), .pcpi_wr(pcpi_wr), .pcpi_rd(pcpi_rd), .pcpi_wait(pcpi_wait), .pcpi_ready(pcpi_ready));

  wire        acc = mem_valid && !mem_ready;
  wire [3:0]  region = mem_addr[31:28];
  wire        wr = |mem_wstrb;

  // ---------------- RAM: 4 byte lanes of 14336 x 8 (56 KB) ----------------
  reg [7:0] ram0 [0:14335];
  reg [7:0] ram1 [0:14335];
  reg [7:0] ram2 [0:14335];
  reg [7:0] ram3 [0:14335];
  initial begin
`include "init_ram.vh"                  // the firmware (tools/gen_init.py from fw/firmware.bin)
  end
  wire [13:0] ra = mem_addr[15:2];
  wire        ram_sel = acc && (region == 4'd0);
  reg  [31:0] ram_q;
  always @(posedge clk) begin
    ram_q <= {ram3[ra], ram2[ra], ram1[ra], ram0[ra]};
    if (ram_sel && mem_wstrb[0]) ram0[ra] <= mem_wdata[7:0];
    if (ram_sel && mem_wstrb[1]) ram1[ra] <= mem_wdata[15:8];
    if (ram_sel && mem_wstrb[2]) ram2[ra] <= mem_wdata[23:16];
    if (ram_sel && mem_wstrb[3]) ram3[ra] <= mem_wdata[31:24];
  end

  // ---------------- display list: 4 word lanes of 512 x 32 (bank, command) ----------------
  wire [8:0]  dl_addr;
  reg  [31:0] dl0 [0:511];
  reg  [31:0] dl1 [0:511];
  reg  [31:0] dl2 [0:511];
  reg  [31:0] dl3 [0:511];
  reg  [127:0] dl_q;
  wire [8:0]  dl_wa = mem_addr[12:4];              // {bank, command}
  wire        dl_we = acc && (region == 4'd1) && wr;
  always @(posedge clk) begin
    dl_q <= {dl3[dl_addr], dl2[dl_addr], dl1[dl_addr], dl0[dl_addr]};
    if (dl_we && mem_addr[3:2] == 2'd0) dl0[dl_wa] <= mem_wdata;
    if (dl_we && mem_addr[3:2] == 2'd1) dl1[dl_wa] <= mem_wdata;
    if (dl_we && mem_addr[3:2] == 2'd2) dl2[dl_wa] <= mem_wdata;
    if (dl_we && mem_addr[3:2] == 2'd3) dl3[dl_wa] <= mem_wdata;
  end

  // ---------------- gdata: 2 banks x 512 words ----------------
  wire [10:0] gd_addr;                             // {bank, word} from the renderer
  reg  [31:0] gd [0:1023];
  reg  [31:0] gd_q;
  wire        gd_we = acc && (region == 4'd2) && wr;
  wire [9:0]  gd_ra = {gd_addr[10], gd_addr[8:0]};
  wire [9:0]  gd_wa = {mem_addr[12], mem_addr[10:2]};
  always @(posedge clk) begin
    gd_q <= gd[gd_ra];
    if (gd_we) gd[gd_wa] <= mem_wdata;
  end

  // ---------------- SLAM engine ----------------
  wire [31:0] sl_rdata;
  wire        mf_req, mf_v, mf_busy, sl_busy;
  wire [13:0] mf_cell;
  wire [7:0]  mf_n;
  wire [8:0]  mf_d;
  slam u_slam (
      .clk(clk), .rst_n(rst_n),
      .sel_r(mem_valid && region == 4'd5), .sel_v(mem_valid && region == 4'd6), .sel_g(mem_valid && region == 4'd7),
      .wr(wr), .addr(mem_addr[15:0]), .wdata(mem_wdata), .rdata(sl_rdata), .ready(sl_ready), .busy_o(sl_busy),
      .mf_req(mf_req), .mf_cell(mf_cell), .mf_n(mf_n), .mf_v(mf_v), .mf_d(mf_d), .mf_busy(mf_busy));

  // ---------------- rotary encoder ----------------
  wire [15:0] enc_count;
  wire        enc_pressed;
  wire [1:0]  enc_ab;
  encoder u_enc (
      .clk(clk), .rst_n(rst_n), .pin_clk(enc_clk), .pin_dt(enc_dt), .pin_sw(enc_sw),
      .count(enc_count), .pressed(enc_pressed), .ab(enc_ab));

  // ---------------- UART ----------------
  wire [4:0]  tx_level;
  wire [7:0]  rx_d;
  wire        rx_v;
  wire        io_sel = acc && region == 4'd3;
  uart u_uart (.clk(clk), .rst_n(rst_n), .tx_we(io_sel && wr && mem_addr[7:2] == 6'h08), .tx_d(mem_wdata[7:0]),
               .tx_level(tx_level), .txd(uart_tx), .rxd(uart_rx), .rx_d(rx_d), .rx_v(rx_v),
               .rx_ack(io_sel && !wr && mem_addr[7:2] == 6'h09));

  // ---------------- I/O ----------------
  reg         bank_sel;
  reg  [15:0] bg;
  reg  [31:0] cycles;
  reg  [31:0] io_q;
  reg  [31:0] map0, map1, map0_c, map1_c;          // written, committed with the bank
  reg  [4:0]  mapctl, mapctl_c;
  reg  [1:0]  rsel;                                // read data source: 0 RAM, 1 I/O
  wire [31:0] frame_cnt;
  wire [15:0] stat_max, stat_over;
  wire        pal_we = io_sel && wr && mem_addr[7];
  // a UART write waits while the FIFO is full
  wire        io_wait = io_sel && wr && mem_addr[7:2] == 6'h08 && tx_level == 5'd16;
  always @(posedge clk) begin
    cycles <= cycles + 32'd1;
    mem_ready_r <= 1'b0;
    if (acc && region <= 4'd3 && !io_wait) begin
      mem_ready_r <= 1'b1;
      rsel <= (region == 4'd3) ? 2'd1 : 2'd0;
      case (mem_addr[7:2])
        6'h00: io_q <= frame_cnt;
        6'h01: io_q <= {19'd0, dip, 5'd0, keys};
        6'h04: io_q <= {stat_over, stat_max};
        6'h05: io_q <= cycles;
        6'h06: io_q <= {13'd0, enc_ab, enc_pressed, enc_count};
        6'h08: io_q <= {27'd0, tx_level};
        6'h09: io_q <= {23'd0, rx_v, rx_d};
        6'h0A: io_q <= {27'd0, mapctl};
        6'h0B: io_q <= map0;
        6'h0C: io_q <= map1;
        6'h0D: io_q <= {31'd0, sl_busy};
        default: io_q <= 32'd0;
      endcase
      if (region == 4'd3 && wr && !mem_addr[7]) begin
        if (mem_addr[7:2] == 6'h02) begin bank_sel <= mem_wdata[0]; map0_c <= map0; map1_c <= map1; mapctl_c <= mapctl; end
        if (mem_addr[7:2] == 6'h03) bg <= mem_wdata[15:0];
        if (mem_addr[7:2] == 6'h07) leds <= mem_wdata[3:0];
        if (mem_addr[7:2] == 6'h0A) mapctl <= mem_wdata[4:0];
        if (mem_addr[7:2] == 6'h0B) map0 <= mem_wdata;
        if (mem_addr[7:2] == 6'h0C) map1 <= mem_wdata;
      end
    end
    if (!rst_n) begin
      mem_ready_r <= 1'b0;
      bank_sel <= 1'b0;
      bg <= 16'd0;
      cycles <= 32'd0;
      leds <= 4'd0;
      map0 <= 32'd0; map1 <= 32'd0; mapctl <= 5'd0; map0_c <= 32'd0; map1_c <= 32'd0; mapctl_c <= 5'd0;
    end
  end
  assign mem_rdata = sl_ready ? sl_rdata : (rsel == 2'd1) ? io_q : ram_q;

  // ---------------- renderer ----------------
  gpu u_gpu (
      .clk(clk), .rst_n(rst_n),
      .dl_addr(dl_addr), .dl_data(dl_q), .gd_addr(gd_addr), .gd_data(gd_q),
      .map0(map0_c), .map1(map1_c), .mapctl(mapctl_c), .mf_req(mf_req), .mf_cell(mf_cell), .mf_n(mf_n), .mf_v(mf_v),
      .mf_d(mf_d), .mf_busy(mf_busy),
      .pal_we(pal_we), .pal_wa(mem_addr[6:2]), .pal_wd(mem_wdata[15:0]),
      .bank_sel(bank_sel), .bg(bg), .frame_cnt(frame_cnt), .stat_max(stat_max), .stat_over(stat_over),
      .lcd_clk(lcd_clk), .lcd_de(lcd_de), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_rgb(lcd_rgb));

endmodule
