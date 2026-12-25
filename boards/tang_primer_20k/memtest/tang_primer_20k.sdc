// Tang Primer 20K (GW2A-18C) — DDR3-800 (396 MHz CK / 99 MHz clk_x1) Timing Constraints
create_clock -name sys_clk   -period 37.037 -waveform {0 18.518} [get_ports {sys_clk}]
create_clock -name clk_x4    -period 2.525  -waveform {0 1.262}  [get_pins {*u_pll/u_dhcen0/CLKOUT}]
create_clock -name clk_x4_90 -period 2.525  -waveform {0.631 1.894} [get_pins {*u_pll/u_dhcen1/CLKOUT}]
create_clock -name clk_x1    -period 10.101 -waveform {0 5.050}  [get_pins {*u_pll/u_clkdiv/CLKOUT}]

set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_x4 clk_x4_90 clk_x1}]
set_false_path -from [get_ports {sys_resetn}]
set_false_path -to   [get_ports {uart_tx leds[*]}]
set_false_path -from [get_clocks {sys_clk}] -to [get_pins {*u_pll/hclk_stop_sync*/D}]
set_false_path -from [get_clocks {sys_clk}] -to [get_pins {*u_pll/hclk_stop_sync*/PRESET}]
set_false_path -to   [get_pins {*u_pll/u_dhcen*/CE}]
set_false_path -to   [get_pins {*u_dq_ides/CALIB}]
