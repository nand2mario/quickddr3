create_clock -name sys_clk   -period 20.000 -waveform {0 10.000}    [get_ports {clk_50m}]
create_clock -name clk_x4    -period 2.500  -waveform {0 1.250}     [get_pins {*u_pll/g_plla.u_plla/CLKOUT0}]
create_clock -name clk_x4_90 -period 2.500  -waveform {0.625 1.875} [get_pins {*u_pll/g_plla.u_plla/CLKOUT1}]
create_clock -name clk_x1    -period 10.000 -waveform {0 5.000}     [get_pins {*u_pll/u_clkdiv/CLKOUT}]

set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_x4 clk_x4_90 clk_x1}]
// Quasi-static calibration delay registers -> IODELAY -> IDES8
set_false_path -from [get_clocks {clk_x1}] -to [get_clocks {clk_x4}]
set_false_path -from [get_clocks {clk_x1}] -to [get_clocks {clk_x4_90}]
