// 27 MHz oscillator, 45 MHz system clock from the PLL
create_clock -name clk27 -period 37.037 -waveform {0 18.518} [get_ports {clk27}]
create_generated_clock -name clk_sys -source [get_ports {clk27}] -master_clock clk27 -multiply_by 5 -divide_by 3 [get_pins {u_pll/CLKOUT}]
