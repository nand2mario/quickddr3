// =============================================================================
// QuickDDR3 Top-Level Core (Controller Core + MPR Calibration + GW5A/GW2A PHY)
// =============================================================================
// Pluggable PHY architecture:
//   PHY_FAMILY = "GW5A" -> ddr3_phy_gw5a (GW5AT-60B & GW5AST-138B)
//   PHY_FAMILY = "GW2A" -> ddr3_phy_gw2a (GW2A-18C, Tang Primer 20K)
//
// Scheduler modes (identical native valid/ready API):
//   LOOKAHEAD = 0 (default): Level 1 (2-entry skid queue, smallest LUTs)
//   LOOKAHEAD = 1          : Level 2 (4-entry in-order PRE/ACT bank lookahead)
// =============================================================================

`timescale 1ns/1ps

module ddr3_top #(
    parameter PHY_FAMILY = "GW5A",
    parameter LOOKAHEAD  = 0,
    parameter ROW_BITS   = 15,
    parameter COL_BITS   = 10,
    parameter BA_BITS    = 3,
    parameter LANES      = 2,
    parameter TAG_BITS   = 4,
    parameter ADDR_MAP   = "RBC",
    parameter CK_MHZ     = 400,
    parameter DENSITY_GB = 4,
    parameter SIM_FAST   = 0,
    parameter DATA_W     = LANES * 64,
    parameter STRB_W     = LANES * 8,
    parameter ADDR_W     = ROW_BITS + BA_BITS + (COL_BITS - 3)
)(
    // Clocks & Resets
    input  wire                 clk_x1,
    input  wire                 clk_x4,
    input  wire                 clk_x4_90,
    input  wire                 phy_rst,
    input  wire                 sys_rst,

    // Status & Calibration Diagnostics
    output wire                 init_done,
    output wire                 calib_err,
    output wire [31:0]          calib_info,

    // Native User Request Channel (clk_x1 domain)
    input  wire                 req_valid,
    output wire                 req_ready,
    input  wire                 req_we,
    input  wire [ADDR_W-1:0]    req_addr,
    input  wire [DATA_W-1:0]    req_wdata,
    input  wire [STRB_W-1:0]    req_wstrb,
    input  wire [TAG_BITS-1:0]  req_tag,

    // Native User Read Response Channel (clk_x1 domain, strictly in-order)
    output wire                 rd_valid,
    output wire [DATA_W-1:0]    rd_data,
    output wire [TAG_BITS-1:0]  rd_tag,

    // Physical DDR3 Pins
    output wire                 ddr_ck_p,
    output wire                 ddr_ck_n,
    output wire                 ddr_reset_n,
    output wire                 ddr_cke,
    output wire                 ddr_cs_n,
    output wire                 ddr_ras_n,
    output wire                 ddr_cas_n,
    output wire                 ddr_we_n,
    output wire                 ddr_odt,
    output wire [BA_BITS-1:0]   ddr_ba,
    output wire [ROW_BITS-1:0]  ddr_addr,
    output wire [LANES-1:0]     ddr_dm,
    inout  wire [LANES*8-1:0]   ddr_dq,
    inout  wire [LANES-1:0]     ddr_dqs_p,
    inout  wire [LANES-1:0]     ddr_dqs_n
);
    // Calibration <-> Core / PHY wires
    wire                  cal_reset_n;
    wire [3:0]            cal_cke, cal_cs_n, cal_ras_n, cal_cas_n, cal_we_n, cal_odt;
    wire [BA_BITS*4-1:0]  cal_ba;
    wire [ROW_BITS*4-1:0] cal_addr;
    wire [LANES*8-1:0]    idly_dq_step;
    wire [LANES-1:0]      idly_dq_ld;
    wire [LANES-1:0]      rx_calib_pulse;
    wire [3:0]            rd_latency;

    wire [3:0]            core_cs_n, core_ras_n, core_cas_n, core_we_n, core_odt;
    wire [BA_BITS*4-1:0]  core_ba;
    wire [ROW_BITS*4-1:0] core_addr;
    wire [DATA_W-1:0]     core_wr_dq;
    wire [STRB_W-1:0]     core_wr_dm;
    wire [3:0]            core_wr_dq_oen;
    wire [7:0]            core_wr_dqs_pat;
    wire [3:0]            core_wr_dqs_oen;

    wire [DATA_W-1:0]     phy_rd_dq;

    // Mux command bus cleanly between calibration and runtime controller core
    wire                  phy_cmd_reset_n = init_done ? 1'b1       : cal_reset_n;
    wire [3:0]            phy_cmd_cke     = init_done ? 4'b1111    : cal_cke;
    wire [3:0]            phy_cmd_cs_n    = init_done ? core_cs_n  : cal_cs_n;
    wire [3:0]            phy_cmd_ras_n   = init_done ? core_ras_n : cal_ras_n;
    wire [3:0]            phy_cmd_cas_n   = init_done ? core_cas_n : cal_cas_n;
    wire [3:0]            phy_cmd_we_n    = init_done ? core_we_n  : cal_we_n;
    wire [3:0]            phy_cmd_odt     = init_done ? core_odt   : cal_odt;
    wire [BA_BITS*4-1:0]  phy_cmd_ba      = init_done ? core_ba    : cal_ba;
    wire [ROW_BITS*4-1:0] phy_cmd_addr    = init_done ? core_addr  : cal_addr;

    localparam integer CAL_MAX_TAP  = (PHY_FAMILY == "GW2A") ? 127  : 255;
    localparam integer CAL_WAIT_CYC = (PHY_FAMILY == "GW2A") ? 4096 : 65535;

    ddr3_calib #(
        .ROW_BITS      (ROW_BITS),
        .BA_BITS       (BA_BITS),
        .LANES         (LANES),
        .CK_MHZ        (CK_MHZ),
        .DENSITY_GB    (DENSITY_GB),
        .IDLY_MAX_TAP  (CAL_MAX_TAP),
        .IDLY_WAIT_CYC (CAL_WAIT_CYC),
        .SIM_FAST      (SIM_FAST)
    ) u_calib (
        .clk            (clk_x1),
        .rst            (sys_rst),
        .cmd_reset_n    (cal_reset_n),
        .cmd_cke        (cal_cke),
        .cmd_cs_n       (cal_cs_n),
        .cmd_ras_n      (cal_ras_n),
        .cmd_cas_n      (cal_cas_n),
        .cmd_we_n       (cal_we_n),
        .cmd_odt        (cal_odt),
        .cmd_ba         (cal_ba),
        .cmd_addr       (cal_addr),
        .idly_dq_step   (idly_dq_step),
        .idly_dq_ld     (idly_dq_ld),
        .rx_calib_pulse (rx_calib_pulse),
        .rd_dq          (phy_rd_dq),
        .init_done      (init_done),
        .calib_err      (calib_err),
        .rd_latency     (rd_latency),
        .calib_info     (calib_info)
    );

    ddr3_ctrl_core #(
        .LOOKAHEAD  (LOOKAHEAD),
        .ROW_BITS   (ROW_BITS),
        .COL_BITS   (COL_BITS),
        .BA_BITS    (BA_BITS),
        .LANES      (LANES),
        .TAG_BITS   (TAG_BITS),
        .ADDR_MAP   (ADDR_MAP),
        .CK_MHZ     (CK_MHZ),
        .DENSITY_GB (DENSITY_GB)
    ) u_core (
        .clk        (clk_x1),
        .rst        (sys_rst),
        .init_done  (init_done),
        .rd_latency (rd_latency),
        .req_valid  (req_valid),
        .req_ready  (req_ready),
        .req_we     (req_we),
        .req_addr   (req_addr),
        .req_wdata  (req_wdata),
        .req_wstrb  (req_wstrb),
        .req_tag    (req_tag),
        .rd_valid   (rd_valid),
        .rd_data    (rd_data),
        .rd_tag     (rd_tag),
        .cmd_cs_n   (core_cs_n),
        .cmd_ras_n  (core_ras_n),
        .cmd_cas_n  (core_cas_n),
        .cmd_we_n   (core_we_n),
        .cmd_odt    (core_odt),
        .cmd_ba     (core_ba),
        .cmd_addr   (core_addr),
        .wr_dq      (core_wr_dq),
        .wr_dm      (core_wr_dm),
        .wr_dq_oen  (core_wr_dq_oen),
        .wr_dqs_pat (core_wr_dqs_pat),
        .wr_dqs_oen (core_wr_dqs_oen),
        .rd_dq      (phy_rd_dq)
    );

    generate
        if (PHY_FAMILY == "GW5A") begin : g_phy_gw5a
            ddr3_phy_gw5a #(
                .ROW_BITS (ROW_BITS),
                .BA_BITS  (BA_BITS),
                .LANES    (LANES)
            ) u_phy (
                .clk_x4         (clk_x4),
                .clk_x4_90      (clk_x4_90),
                .clk_x1         (clk_x1),
                .phy_rst        (phy_rst),
                .sys_rst        (sys_rst),
                .cmd_reset_n    (phy_cmd_reset_n),
                .cmd_cke        (phy_cmd_cke),
                .cmd_cs_n       (phy_cmd_cs_n),
                .cmd_ras_n      (phy_cmd_ras_n),
                .cmd_cas_n      (phy_cmd_cas_n),
                .cmd_we_n       (phy_cmd_we_n),
                .cmd_odt        (phy_cmd_odt),
                .cmd_ba         (phy_cmd_ba),
                .cmd_addr       (phy_cmd_addr),
                .wr_dq          (core_wr_dq),
                .wr_dm          (core_wr_dm),
                .wr_dq_oen      (core_wr_dq_oen),
                .wr_dqs_pat     (core_wr_dqs_pat),
                .wr_dqs_oen     (core_wr_dqs_oen),
                .idly_dq_step   (idly_dq_step),
                .idly_dq_ld     (idly_dq_ld),
                .rx_calib_pulse (rx_calib_pulse),
                .rd_dq          (phy_rd_dq),
                .ddr_ck_p       (ddr_ck_p),
                .ddr_ck_n       (ddr_ck_n),
                .ddr_reset_n    (ddr_reset_n),
                .ddr_cke        (ddr_cke),
                .ddr_cs_n       (ddr_cs_n),
                .ddr_ras_n      (ddr_ras_n),
                .ddr_cas_n      (ddr_cas_n),
                .ddr_we_n       (ddr_we_n),
                .ddr_odt        (ddr_odt),
                .ddr_ba         (ddr_ba),
                .ddr_addr       (ddr_addr),
                .ddr_dm         (ddr_dm),
                .ddr_dq         (ddr_dq),
                .ddr_dqs_p      (ddr_dqs_p),
                .ddr_dqs_n      (ddr_dqs_n)
            );
        end else if (PHY_FAMILY == "GW2A") begin : g_phy_gw2a
            ddr3_phy_gw2a #(
                .ROW_BITS (ROW_BITS),
                .BA_BITS  (BA_BITS),
                .LANES    (LANES)
            ) u_phy (
                .clk_x4         (clk_x4),
                .clk_x4_90      (clk_x4_90),
                .clk_x1         (clk_x1),
                .phy_rst        (phy_rst),
                .sys_rst        (sys_rst),
                .cmd_reset_n    (phy_cmd_reset_n),
                .cmd_cke        (phy_cmd_cke),
                .cmd_cs_n       (phy_cmd_cs_n),
                .cmd_ras_n      (phy_cmd_ras_n),
                .cmd_cas_n      (phy_cmd_cas_n),
                .cmd_we_n       (phy_cmd_we_n),
                .cmd_odt        (phy_cmd_odt),
                .cmd_ba         (phy_cmd_ba),
                .cmd_addr       (phy_cmd_addr),
                .wr_dq          (core_wr_dq),
                .wr_dm          (core_wr_dm),
                .wr_dq_oen      (core_wr_dq_oen),
                .wr_dqs_pat     (core_wr_dqs_pat),
                .wr_dqs_oen     (core_wr_dqs_oen),
                .idly_dq_step   (idly_dq_step),
                .idly_dq_ld     (idly_dq_ld),
                .rx_calib_pulse (rx_calib_pulse),
                .rd_dq          (phy_rd_dq),
                .ddr_ck_p       (ddr_ck_p),
                .ddr_ck_n       (ddr_ck_n),
                .ddr_reset_n    (ddr_reset_n),
                .ddr_cke        (ddr_cke),
                .ddr_cs_n       (ddr_cs_n),
                .ddr_ras_n      (ddr_ras_n),
                .ddr_cas_n      (ddr_cas_n),
                .ddr_we_n       (ddr_we_n),
                .ddr_odt        (ddr_odt),
                .ddr_ba         (ddr_ba),
                .ddr_addr       (ddr_addr),
                .ddr_dm         (ddr_dm),
                .ddr_dq         (ddr_dq),
                .ddr_dqs_p      (ddr_dqs_p),
                .ddr_dqs_n      (ddr_dqs_n)
            );
        end
    endgenerate
endmodule
