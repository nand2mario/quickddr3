set SCRIPT_DIR [file dirname [file normalize [info script]]]
set BOARD_DIR  [file normalize "$SCRIPT_DIR/.."]
set ROOT       [file normalize "$SCRIPT_DIR/../../../.."]
cd $SCRIPT_DIR

set_device GW5AT-LV60PG484AC1/I0 -device_version B
set_option -verilog_std sysv2017
set_option -vccx 3.3

add_file -type verilog $ROOT/rtl/phy/gw5a/ddr3_phy_gw5a.v
add_file -type verilog $ROOT/rtl/phy/gw5a/ddr3_pll_gw5a.v
add_file -type verilog $ROOT/rtl/core/ddr3_calib.v
add_file -type verilog $ROOT/rtl/core/ddr3_ctrl_core.v
add_file -type verilog $ROOT/rtl/core/ddr3_top.v
add_file -type verilog $ROOT/rtl/ddr3_async_adapter.v
add_file -type verilog $ROOT/rtl/quickddr3.v
add_file -type verilog $ROOT/examples/memtest/ddr3_memtest.v
add_file -type verilog $BOARD_DIR/top.v
add_file -type cst     $BOARD_DIR/memtest_60k.cst
add_file -type sdc     $BOARD_DIR/memtest_60k.sdc

set_option -top_module top_l1
set_option -output_base_name memtest_60k_l1
set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 0
set_option -gen_text_timing_rpt 1
set_option -use_cpu_as_gpio 1
run all
