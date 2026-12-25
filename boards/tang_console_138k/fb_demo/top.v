// =============================================================================
// Tang Console 138K (GW5AST-138B) — QuickDDR3 720p60 HDMI Framebuffer Demo
// =============================================================================

`timescale 1ns/1ps

module top (
    input  wire        clk_g,
    input  wire        key,
    output wire [7:0]  leds,

    output wire [14:0] ddr_addr,
    output wire [2:0]  ddr_bank,
    output wire        ddr_cs,
    output wire        ddr_ras,
    output wire        ddr_cas,
    output wire        ddr_we,
    output wire        ddr_ck,
    output wire        ddr_ck_n,
    output wire        ddr_cke,
    output wire        ddr_odt,
    output wire        ddr_reset_n,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs,
    inout  wire [1:0]  ddr_dqs_n,

    output wire        tmds_clk_n,
    output wire        tmds_clk_p,
    output wire [2:0]  tmds_d_n,
    output wire [2:0]  tmds_d_p
);
    fb_demo_top #(
        .PHY_FAMILY ("GW5A"),
        .PLL_TYPE   ("PLL"),
        .DEBUG_BAR  (0)
    ) u_top (.*);
endmodule
