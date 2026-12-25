set SCRIPT_DIR [file dirname [file normalize [info script]]]
set BOARD_DIR  [file normalize "$SCRIPT_DIR/.."]
set ROOT       [file normalize "$SCRIPT_DIR/../../../.."]
cd $SCRIPT_DIR

set_device GW2A-LV18PG256C8/I7 -device_version C
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1

add_file -type verilog $ROOT/rtl/phy/gw2a/ddr3_phy_gw2a.v
add_file -type verilog $ROOT/rtl/phy/gw2a/ddr3_pll_gw2a.v
add_file -type verilog $ROOT/rtl/core/ddr3_calib.v
add_file -type verilog $ROOT/rtl/core/ddr3_ctrl_core.v
add_file -type verilog $ROOT/rtl/core/ddr3_top.v
add_file -type verilog $ROOT/rtl/ddr3_async_adapter.v
add_file -type verilog $ROOT/rtl/quickddr3.v
add_file -type verilog $ROOT/examples/memtest/ddr3_memtest.v
add_file -type verilog $BOARD_DIR/top.v
add_file -type cst     $BOARD_DIR/tang_primer_20k.cst
add_file -type sdc     $BOARD_DIR/tang_primer_20k.sdc

set_option -top_module top_l2
set_option -output_base_name memtest_20k_l2
set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 0
set_option -gen_text_timing_rpt 1
run all
