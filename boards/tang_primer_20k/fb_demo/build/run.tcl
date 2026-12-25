set SCRIPT_DIR [file dirname [file normalize [info script]]]
set BOARD_DIR  [file normalize "$SCRIPT_DIR/.."]
set ROOT       [file normalize "$SCRIPT_DIR/../../../.."]
set FB         "$ROOT/examples/fb_demo"
cd $SCRIPT_DIR

set_device -name GW2A-18C GW2A-LV18PG256C8/I7

add_file $ROOT/rtl/phy/gw2a/ddr3_phy_gw2a.v
add_file $ROOT/rtl/phy/gw2a/ddr3_pll_gw2a.v
add_file $ROOT/rtl/core/ddr3_calib.v
add_file $ROOT/rtl/core/ddr3_ctrl_core.v
add_file $ROOT/rtl/core/ddr3_top.v
add_file $ROOT/rtl/ddr3_async_adapter.v
add_file $ROOT/rtl/quickddr3.v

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

add_file $BOARD_DIR/fb_demo_20k.cst
add_file $BOARD_DIR/fb_demo_20k.sdc

set_option -verilog_std sysv2017
set_option -top_module top
set_option -output_base_name fb_demo_20k
set_option -use_sspi_as_gpio 1
set_option -place_option 1
set_option -gen_text_timing_rpt 1

run all
