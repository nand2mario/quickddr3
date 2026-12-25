// Tang Primer 20K (GW2A-18C) — 720p HDMI QuickDDR3 Framebuffer Timing Constraints
create_clock -name sys_clk   -period 37.037 -waveform {0 18.518} [get_ports {sys_clk}]
create_clock -name clk_x4    -period 3.367  -waveform {0 1.684}  [get_pins {*u_pll/u_dhcen0/CLKOUT}]
create_clock -name clk_x4_90 -period 3.367  -waveform {0.842 2.525} [get_pins {*u_pll/u_dhcen1/CLKOUT}]
create_clock -name clk_x1    -period 13.468 -waveform {0 6.734}  [get_pins {*u_pll/u_clkdiv/CLKOUT}]
create_clock -name hclk5     -period 2.694  -waveform {0 1.347}  [get_pins {*pll_hdmi_inst/CLKOUT}]

set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_x4 clk_x4_90 clk_x1 hclk5}]

set_false_path -from [get_ports {key}]
set_false_path -to   [get_ports {leds[*]}]
set_false_path -from [get_clocks {sys_clk}] -to [get_pins {*u_pll/hclk_stop_sync*/D}]
set_false_path -from [get_clocks {sys_clk}] -to [get_pins {*u_pll/hclk_stop_sync*/PRESET}]
set_false_path -to   [get_pins {*u_pll/u_dhcen*/CE}]
set_false_path -to   [get_pins {*u_dq_ides/CALIB}]
