set SCRIPT_DIR [file dirname [file normalize [info script]]]
set BOARD_DIR  [file normalize "$SCRIPT_DIR/.."]
set ROOT       [file normalize "$SCRIPT_DIR/../../../.."]
set FB         "$ROOT/examples/fb_demo"
cd $SCRIPT_DIR

set_device GW5AST-LV138PG484AC1/I0 -device_version B

add_file $ROOT/rtl/phy/gw5a/ddr3_phy_gw5a.v
add_file $ROOT/rtl/phy/gw5a/ddr3_pll_gw5a.v
add_file $ROOT/rtl/core/ddr3_calib.v
add_file $ROOT/rtl/core/ddr3_ctrl_core.v
add_file $ROOT/rtl/core/ddr3_top.v
add_file $ROOT/rtl/ddr3_async_adapter.v
add_file $ROOT/rtl/quickddr3.v

add_file $FB/pll_50_to_27.v
add_file $FB/ddr3_framebuffer.v
add_file $FB/fb_demo_top.v
add_file $BOARD_DIR/top.v

add_file $FB/hdmi2/audio_clock_regeneration_packet.sv
add_file $FB/hdmi2/audio_info_frame.sv
add_file $FB/hdmi2/audio_sample_packet.sv
add_file $FB/hdmi2/auxiliary_video_information_info_frame.sv
add_file $FB/hdmi2/hdmi.sv
add_file $FB/hdmi2/packet_assembler.sv
add_file $FB/hdmi2/packet_picker.sv
add_file $FB/hdmi2/serializer.sv
add_file $FB/hdmi2/source_product_description_info_frame.sv
add_file $FB/hdmi2/tmds_channel.sv

add_file $BOARD_DIR/fb_demo_138k.cst
add_file $BOARD_DIR/fb_demo_138k.sdc

set_option -top_module top
set_option -verilog_std sysv2017
set_option -output_base_name fb_demo_138k
set_option -gen_text_timing_rpt 1
set_option -use_done_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_cpu_as_gpio 1

run all
