// =============================================================================
// QuickDDR3 — Single-Module All-in-One DDR3 Controller Wrapper (GW5A & GW2A)
// =============================================================================
// Embeds the family PLL (ddr3_pll_gw5a / ddr3_pll_gw2a) + ddr3_top + optional
// asynchronous user-clock adapter (ddr3_async_adapter):
//
//   ASYNC_CLK = 0 (default):
//     Zero CDC overhead! User logic runs directly on clk_out (clk_x1) and
//     rst_out (sys_rst). Tie usr_clk=1'b0, usr_rst=1'b0, rd_ready=1'b1.
//
//   ASYNC_CLK = 1:
//     User logic runs on any usr_clk / usr_rst (independent of DDR3 frequency).
//     ddr3_async_adapter handles CDC with compact dual-clock FIFOs and read-credit
//     overflow protection. rd_ready supports user backpressure.
//
// Frequency presets (FREQ_MODE):
//   PHY_FAMILY == "GW5A":
//     0: 50 MHz -> 400 MHz CK / 100.00 MHz clk_x1 (DDR3-800)
//     1: 27 MHz -> 297 MHz CK /  74.25 MHz clk_x1 (DDR3-594, 720p HDMI)
//     2: 50 MHz -> 300 MHz CK /  75.00 MHz clk_x1 (DDR3-600)
//   PHY_FAMILY == "GW2A":
//     0: 27 MHz -> 396 MHz CK /  99.00 MHz clk_x1 (DDR3-800)
//     1: 27 MHz -> 297 MHz CK /  74.25 MHz clk_x1 (DDR3-594, 720p HDMI)
//     2: 27 MHz -> 324 MHz CK /  81.00 MHz clk_x1 (DDR3-648)
// =============================================================================

`timescale 1ns/1ps

module quickddr3 #(
    parameter PHY_FAMILY = "GW5A",     // "GW5A" or "GW2A"
    parameter PLL_TYPE   = "PLLA",     // GW5A only: "PLLA" (60K) or "PLL" (138K)
    parameter DEVICE     = "GW2A-18C", // GW2A only: rPLL DEVICE string
    parameter FREQ_MODE  = 0,
    parameter LOOKAHEAD  = 0,          // 0 = Level 1 (minimal LUTs), 1 = Level 2 (bank lookahead)
    parameter ASYNC_CLK  = 0,          // 0 = user on clk_out (clk_x1), 1 = user on usr_clk
    parameter ROW_BITS   = 15,
    parameter COL_BITS   = 10,
    parameter BA_BITS    = 3,
    parameter LANES      = 2,
    parameter TAG_BITS   = 4,
    parameter ADDR_MAP   = "RBC",      // "RBC" or "BRC"
    parameter DENSITY_GB = 4,          // 1, 2, 4, or 8 Gb
    parameter REQ_DEPTH  = 8,          // Async request FIFO depth (when ASYNC_CLK=1)
    parameter RD_DEPTH   = 8,          // Async read FIFO depth    (when ASYNC_CLK=1)
    parameter SIM_FAST   = 0,
    parameter DATA_W     = LANES * 64,
    parameter STRB_W     = LANES * 8,
    parameter ADDR_W     = ROW_BITS + BA_BITS + (COL_BITS - 3)
)(
    // Reference Clock & External Active-Low Reset
    input  wire                 clkin,
    input  wire                 rst_n,

    // Generated DDR3 1:4 Clock, Reset & PLL Lock (usable when ASYNC_CLK=0 or downstream)
    output wire                 clk_out,
    output wire                 rst_out,
    output wire                 pll_lock,

    // Optional Asynchronous User Clock Domain (used only when ASYNC_CLK=1)
    input  wire                 usr_clk,
    input  wire                 usr_rst,

    // Calibration Status (in usr_clk domain if ASYNC_CLK=1, else clk_out domain)
    output wire                 init_done,
    output wire                 calib_err,
    output wire [31:0]          calib_info,

    // Native Request Channel (in usr_clk domain if ASYNC_CLK=1, else clk_out domain)
    input  wire                 req_valid,
    output wire                 req_ready,
    input  wire                 req_we,
    input  wire [ADDR_W-1:0]    req_addr,
    input  wire [DATA_W-1:0]    req_wdata,
    input  wire [STRB_W-1:0]    req_wstrb,
    input  wire [TAG_BITS-1:0]  req_tag,

    // Native Read Response Channel (in usr_clk domain if ASYNC_CLK=1, else clk_out domain)
    output wire                 rd_valid,
    input  wire                 rd_ready,  // Backpressure when ASYNC_CLK=1 (ignored when ASYNC_CLK=0)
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
    localparam integer CK_MHZ_AUTO =
        (PHY_FAMILY == "GW2A") ? ((FREQ_MODE == 1) ? 297 : (FREQ_MODE == 2) ? 324 : 396) :
                                 ((FREQ_MODE == 1) ? 297 : (FREQ_MODE == 2) ? 300 : 400);

    // -------------------------------------------------------------------------
    // 1. Family Clock Generator (Dual-HCLK 0°/+90° + 1:4 CLKDIV + Reset Seq)
    // -------------------------------------------------------------------------
    wire clk_x4, clk_x4_90, clk_x1, phy_rst, sys_rst;

    assign clk_out = clk_x1;
    assign rst_out = sys_rst;

    generate
        if (PHY_FAMILY == "GW2A") begin : g_pll_gw2a
            ddr3_pll_gw2a #(
                .FREQ_MODE (FREQ_MODE),
                .DEVICE    (DEVICE),
                .SIM_FAST  (SIM_FAST)
            ) u_pll (
                .clkin     (clkin),
                .rst_n     (rst_n),
                .clk_x4    (clk_x4),
                .clk_x4_90 (clk_x4_90),
                .clk_x1    (clk_x1),
                .pll_lock  (pll_lock),
                .phy_rst   (phy_rst),
                .sys_rst   (sys_rst)
            );
        end else begin : g_pll_gw5a
            ddr3_pll_gw5a #(
                .PLL_TYPE  (PLL_TYPE),
                .FREQ_MODE (FREQ_MODE),
                .SIM_FAST  (SIM_FAST)
            ) u_pll (
                .clkin     (clkin),
                .rst_n     (rst_n),
                .clk_x4    (clk_x4),
                .clk_x4_90 (clk_x4_90),
                .clk_x1    (clk_x1),
                .pll_lock  (pll_lock),
                .phy_rst   (phy_rst),
                .sys_rst   (sys_rst)
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2. Optional Async User-Clock Bridge (ASYNC_CLK=1) or Direct Bypass (0)
    // -------------------------------------------------------------------------
    wire                ddr_init_done, ddr_calib_err;
    wire                ddr_req_valid, ddr_req_ready, ddr_req_we;
    wire [ADDR_W-1:0]   ddr_req_addr;
    wire [DATA_W-1:0]   ddr_req_wdata;
    wire [STRB_W-1:0]   ddr_req_wstrb;
    wire [TAG_BITS-1:0] ddr_req_tag;
    wire                ddr_rd_valid;
    wire [DATA_W-1:0]   ddr_rd_data;
    wire [TAG_BITS-1:0] ddr_rd_tag;

    generate
        if (ASYNC_CLK != 0) begin : g_async
            ddr3_async_adapter #(
                .ADDR_W    (ADDR_W),
                .DATA_W    (DATA_W),
                .STRB_W    (STRB_W),
                .TAG_BITS  (TAG_BITS),
                .REQ_DEPTH (REQ_DEPTH),
                .RD_DEPTH  (RD_DEPTH)
            ) u_async (
                .usr_clk       (usr_clk),
                .usr_rst       (usr_rst),
                .usr_init_done (init_done),
                .usr_calib_err (calib_err),
                .usr_req_valid (req_valid),
                .usr_req_ready (req_ready),
                .usr_req_we    (req_we),
                .usr_req_addr  (req_addr),
                .usr_req_wdata (req_wdata),
                .usr_req_wstrb (req_wstrb),
                .usr_req_tag   (req_tag),
                .usr_rd_valid  (rd_valid),
                .usr_rd_ready  (rd_ready),
                .usr_rd_data   (rd_data),
                .usr_rd_tag    (rd_tag),
                .ddr_clk       (clk_x1),
                .ddr_rst       (sys_rst),
                .ddr_init_done (ddr_init_done),
                .ddr_calib_err (ddr_calib_err),
                .ddr_req_valid (ddr_req_valid),
                .ddr_req_ready (ddr_req_ready),
                .ddr_req_we    (ddr_req_we),
                .ddr_req_addr  (ddr_req_addr),
                .ddr_req_wdata (ddr_req_wdata),
                .ddr_req_wstrb (ddr_req_wstrb),
                .ddr_req_tag   (ddr_req_tag),
                .ddr_rd_valid  (ddr_rd_valid),
                .ddr_rd_data   (ddr_rd_data),
                .ddr_rd_tag    (ddr_rd_tag)
            );
        end else begin : g_sync
            assign init_done     = ddr_init_done;
            assign calib_err     = ddr_calib_err;
            assign ddr_req_valid = req_valid;
            assign req_ready     = ddr_req_ready;
            assign ddr_req_we    = req_we;
            assign ddr_req_addr  = req_addr;
            assign ddr_req_wdata = req_wdata;
            assign ddr_req_wstrb = req_wstrb;
            assign ddr_req_tag   = req_tag;
            assign rd_valid      = ddr_rd_valid;
            assign rd_data       = ddr_rd_data;
            assign rd_tag        = ddr_rd_tag;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3. DDR3 Controller Core + MPR Calibrator + GW5A/GW2A PHY
    // -------------------------------------------------------------------------
    ddr3_top #(
        .PHY_FAMILY (PHY_FAMILY),
        .LOOKAHEAD  (LOOKAHEAD),
        .ROW_BITS   (ROW_BITS),
        .COL_BITS   (COL_BITS),
        .BA_BITS    (BA_BITS),
        .LANES      (LANES),
        .TAG_BITS   (TAG_BITS),
        .ADDR_MAP   (ADDR_MAP),
        .CK_MHZ     (CK_MHZ_AUTO),
        .DENSITY_GB (DENSITY_GB),
        .SIM_FAST   (SIM_FAST)
    ) u_ddr3 (
        .clk_x1      (clk_x1),
        .clk_x4      (clk_x4),
        .clk_x4_90   (clk_x4_90),
        .phy_rst     (phy_rst),
        .sys_rst     (sys_rst),
        .init_done   (ddr_init_done),
        .calib_err   (ddr_calib_err),
        .calib_info  (calib_info),
        .req_valid   (ddr_req_valid),
        .req_ready   (ddr_req_ready),
        .req_we      (ddr_req_we),
        .req_addr    (ddr_req_addr),
        .req_wdata   (ddr_req_wdata),
        .req_wstrb   (ddr_req_wstrb),
        .req_tag     (ddr_req_tag),
        .rd_valid    (ddr_rd_valid),
        .rd_data     (ddr_rd_data),
        .rd_tag      (ddr_rd_tag),
        .ddr_ck_p    (ddr_ck_p),
        .ddr_ck_n    (ddr_ck_n),
        .ddr_reset_n (ddr_reset_n),
        .ddr_cke     (ddr_cke),
        .ddr_cs_n    (ddr_cs_n),
        .ddr_ras_n   (ddr_ras_n),
        .ddr_cas_n   (ddr_cas_n),
        .ddr_we_n    (ddr_we_n),
        .ddr_odt     (ddr_odt),
        .ddr_ba      (ddr_ba),
        .ddr_addr    (ddr_addr),
        .ddr_dm      (ddr_dm),
        .ddr_dq      (ddr_dq),
        .ddr_dqs_p   (ddr_dqs_p),
        .ddr_dqs_n   (ddr_dqs_n)
    );
endmodule
