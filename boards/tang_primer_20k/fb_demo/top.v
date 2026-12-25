// =============================================================================
// Tang Primer 20K (GW2A-LV18PG256C8/I7 + Dock) — QuickDDR3 720p60 HDMI Demo
// =============================================================================

`timescale 1ns/1ps

module top (
    input  wire        sys_clk,     // 27 MHz (H11)
    input  wire        key,         // S1 button (T3, active-low, toggles scene)
    output wire [7:0]  leds,

    output wire [12:0] ddr_addr,
    output wire        ddr_addr_13, // C8 tied LOW for 1Gb chip
    output wire [2:0]  ddr_bank,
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
    wire [14:0] ddr_addr_full;
    assign ddr_addr    = ddr_addr_full[12:0];
    assign ddr_addr_13 = 1'b0;

    fb_demo_top #(
        .PHY_FAMILY ("GW2A"),
        .DEBUG_BAR  (0)
    ) u_top (
        .clk_g       (sys_clk),
        .key         (key),
        .leds        (leds),
        .ddr_addr    (ddr_addr_full),
        .ddr_bank    (ddr_bank),
        .ddr_cs      (),
        .ddr_ras     (ddr_ras),
        .ddr_cas     (ddr_cas),
        .ddr_we      (ddr_we),
        .ddr_ck      (ddr_ck),
        .ddr_ck_n    (ddr_ck_n),
        .ddr_cke     (ddr_cke),
        .ddr_odt     (ddr_odt),
        .ddr_reset_n (ddr_reset_n),
        .ddr_dm      (ddr_dm),
        .ddr_dq      (ddr_dq),
        .ddr_dqs     (ddr_dqs),
        .ddr_dqs_n   (ddr_dqs_n),
        .tmds_clk_n  (tmds_clk_n),
        .tmds_clk_p  (tmds_clk_p),
        .tmds_d_n    (tmds_d_n),
        .tmds_d_p    (tmds_d_p)
    );
endmodule
