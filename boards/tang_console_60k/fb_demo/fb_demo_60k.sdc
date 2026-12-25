create_clock -name sys_clk   -period 20.000 -waveform {0 10.000}     [get_ports {clk_g}]
create_clock -name clk_27    -period 37.037 -waveform {0 18.518}     [get_pins {*u_pll_27/g_plla.u_plla/CLKOUT0}]
create_clock -name clk_x4    -period 3.367  -waveform {0 1.684}      [get_pins {*u_qddr3/g_pll_gw5a.u_pll/g_plla.u_plla/CLKOUT0}]
create_clock -name clk_x4_90 -period 3.367  -waveform {0.842 2.525}  [get_pins {*u_qddr3/g_pll_gw5a.u_pll/g_plla.u_plla/CLKOUT1}]
create_clock -name clk_x1    -period 13.468 -waveform {0 6.734}      [get_pins {*u_qddr3/g_pll_gw5a.u_pll/u_clkdiv/CLKOUT}]
create_clock -name hclk5     -period 2.694  -waveform {0 1.347}      [get_pins {*pll_hdmi_inst/CLKOUT0}]
create_clock -name hclk      -period 13.468 -waveform {0 6.734}      [get_pins {*pll_hdmi_inst/CLKOUT1}]

set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_27}] -group [get_clocks {clk_x4 clk_x4_90 clk_x1}] -group [get_clocks {hclk5 hclk}]

set_false_path -from [get_clocks {clk_x1}] -to [get_clocks {clk_x4}]
set_false_path -from [get_clocks {clk_x1}] -to [get_clocks {clk_x4_90}]
