/*
 * tangprimer20k_top - SLAM Lab on the Sipeed Tang Primer 20K (GW2A-LV18PG256C8/I7 SOM on the Dock)
 * with the 4.3" 480 x 272 RGB LCD on the 40-pin FPC
 * SPDX-License-Identifier: MIT
 *
 *   27 MHz oscillator (H11) -> rPLL -> 45 MHz system clock; the 9 MHz LCD clock is made in gpu
 *   Key0 (T10, reset supervisor): reset    Key1..Key3 (T3, T2, D7; 1.5 V banks, low = pressed)
 *   DIP SW0..SW4 (high = on)    LED2..LED5 (low = on)    UART to the BL702 (M11 TX, T13 RX)
 *   optional rotary encoder on PMOD0: A = T8 (pin 7), B = P8 (pin 8), SW = R8 (pin 9)
 */

`default_nettype none

module tangprimer20k_top (
    input  wire       clk27,
    input  wire       rst_key_n,
    input  wire [2:0] key_n,        // Key1, Key2, Key3
    input  wire [4:0] sw,
    output wire [3:0] led_n,        // LED2..LED5
    input  wire       enc_a,
    input  wire       enc_b,
    input  wire       enc_sw,
    output wire       uart_tx,
    input  wire       uart_rx,
    output wire       lcd_clk,
    output wire       lcd_de,
    output wire       lcd_hs,
    output wire       lcd_vs,
    output wire       lcd_bl,
    output wire [4:0] lcd_r,
    output wire [5:0] lcd_g,
    output wire [4:0] lcd_b
);

  // CLKOUT = 27 * (FBDIV_SEL + 1) / (IDIV_SEL + 1) = 27 * 5 / 3 = 45 MHz, VCO = 45 * 16 = 720 MHz
  wire clk_sys, pll_lock;
  rPLL #(
      .FCLKIN("27"), .DYN_IDIV_SEL("false"), .IDIV_SEL(2), .DYN_FBDIV_SEL("false"), .FBDIV_SEL(4),
      .DYN_ODIV_SEL("false"), .ODIV_SEL(16), .PSDA_SEL("0000"), .DYN_DA_EN("true"), .DUTYDA_SEL("1000"),
      .CLKOUT_FT_DIR(1'b1), .CLKOUTP_FT_DIR(1'b1), .CLKOUT_DLY_STEP(0), .CLKOUTP_DLY_STEP(0),
      .CLKFB_SEL("internal"), .CLKOUT_BYPASS("false"), .CLKOUTP_BYPASS("false"), .CLKOUTD_BYPASS("false"),
      .DYN_SDIV_SEL(2), .CLKOUTD_SRC("CLKOUT"), .CLKOUTD3_SRC("CLKOUT"), .DEVICE("GW2A-18C")
  ) u_pll (
      .CLKOUT(clk_sys), .LOCK(pll_lock), .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(), .RESET(1'b0), .RESET_P(1'b0),
      .CLKIN(clk27), .CLKFB(1'b0), .FBDSEL(6'b000000), .IDSEL(6'b000000), .ODSEL(6'b000000), .PSDA(4'b0000),
      .DUTYDA(4'b0000), .FDLY(4'b0000));

  // reset: Key0 / supervisor and PLL lock, released synchronously
  reg [3:0] rst_sync;
  always @(posedge clk_sys) rst_sync <= {rst_sync[2:0], pll_lock & rst_key_n};
  wire rst_n = rst_sync[3];

  // keys and switches: two-flop synchronisers (the firmware samples them once per frame)
  reg [2:0] k1, k2;
  reg [4:0] s1, s2;
  reg       r1, r2;
  always @(posedge clk_sys) begin
    k1 <= ~key_n; k2 <= k1;
    s1 <= sw; s2 <= s1;
    r1 <= uart_rx; r2 <= r1;
  end

  wire [15:0] rgb;
  wire [3:0]  leds;
  soc u_soc (
      .clk(clk_sys), .rst_n(rst_n), .keys(k2), .dip(s2), .enc_clk(enc_a), .enc_dt(enc_b), .enc_sw(enc_sw),
      .uart_rx(r2), .uart_tx(uart_tx), .leds(leds),
      .lcd_clk(lcd_clk), .lcd_de(lcd_de), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_rgb(rgb), .trap());
  assign led_n = ~leds;
  assign lcd_bl = 1'b1;
  assign lcd_r = rgb[15:11];
  assign lcd_g = rgb[10:5];
  assign lcd_b = rgb[4:0];

endmodule
