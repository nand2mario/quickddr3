// =============================================================================
// Tang Console 138K (GW5AST-138B) — QuickDDR3 Full-512MB Memtest Wrapper
// =============================================================================

`timescale 1ns/1ps

module top_memtest_138k #(
    parameter LOOKAHEAD = 0
)(
    input  wire        clk_50m,
    input  wire        rst_key_n,
    output wire        uart_tx,
    output wire [7:0]  leds,

    output wire        ddr_ck_p,
    output wire        ddr_ck_n,
    output wire        ddr_reset_n,
    output wire        ddr_cke,
    output wire        ddr_cs_n,
    output wire        ddr_ras_n,
    output wire        ddr_cas_n,
    output wire        ddr_we_n,
    output wire        ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [14:0] ddr_addr,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p,
    inout  wire [1:0]  ddr_dqs_n
);
    wire         clk_x1, sys_rst, init_done, calib_err;
    wire [31:0]  calib_info;
    wire         req_valid, req_ready, req_we;
    wire [24:0]  req_addr;
    wire [127:0] req_wdata;
    wire [15:0]  req_wstrb;
    wire         rd_valid;
    wire [127:0] rd_data;

    quickddr3 #(
        .PHY_FAMILY ("GW5A"),
        .PLL_TYPE   ("PLL"),
        .FREQ_MODE  (0),  // 50 MHz -> 400 MHz CK / 100 MHz clk_x1
        .LOOKAHEAD  (LOOKAHEAD),
        .ASYNC_CLK  (0),
        .ROW_BITS   (15),
        .COL_BITS   (10),
        .BA_BITS    (3),
        .LANES      (2),
        .TAG_BITS   (4),
        .ADDR_MAP   ("RBC"),
        .DENSITY_GB (4),
        .SIM_FAST   (0)
    ) u_qddr3 (
        .clkin       (clk_50m),
        .rst_n       (rst_key_n),
        .clk_out     (clk_x1),
        .rst_out     (sys_rst),
        .pll_lock    (),
        .usr_clk     (1'b0),
        .usr_rst     (1'b0),
        .init_done   (init_done),
        .calib_err   (calib_err),
        .calib_info  (calib_info),
        .req_valid   (req_valid),
        .req_ready   (req_ready),
        .req_we      (req_we),
        .req_addr    (req_addr),
        .req_wdata   (req_wdata),
        .req_wstrb   (req_wstrb),
        .req_tag     (4'd0),
        .rd_valid    (rd_valid),
        .rd_ready    (1'b1),
        .rd_data     (rd_data),
        .rd_tag      (),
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

    ddr3_memtest #(
        .ADDR_W    (25), // 512 MB (33,554,432 x 16B bursts)
        .CLK_MHZ   (100),
        .LOOKAHEAD (LOOKAHEAD)
    ) u_memtest (
        .clk        (clk_x1),
        .rst        (sys_rst),
        .init_done  (init_done),
        .calib_err  (calib_err),
        .calib_info (calib_info),
        .req_valid  (req_valid),
        .req_ready  (req_ready),
        .req_we     (req_we),
        .req_addr   (req_addr),
        .req_wdata  (req_wdata),
        .req_wstrb  (req_wstrb),
        .rd_valid   (rd_valid),
        .rd_data    (rd_data),
        .uart_tx    (uart_tx),
        .leds       (leds)
    );
endmodule

module top_l1 (
    input  wire        clk_50m, rst_key_n,
    output wire        uart_tx,
    output wire [7:0]  leds,
    output wire        ddr_ck_p, ddr_ck_n, ddr_reset_n, ddr_cke, ddr_cs_n,
    output wire        ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [14:0] ddr_addr,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p, ddr_dqs_n
);
    top_memtest_138k #(.LOOKAHEAD(0)) u_top (.*);
endmodule

module top_l2 (
    input  wire        clk_50m, rst_key_n,
    output wire        uart_tx,
    output wire [7:0]  leds,
    output wire        ddr_ck_p, ddr_ck_n, ddr_reset_n, ddr_cke, ddr_cs_n,
    output wire        ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [14:0] ddr_addr,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p, ddr_dqs_n
);
    top_memtest_138k #(.LOOKAHEAD(1)) u_top (.*);
endmodule
