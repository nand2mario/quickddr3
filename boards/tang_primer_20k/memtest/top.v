// =============================================================================
// Tang Primer 20K (GW2A-LV18PG256C8/I7) — QuickDDR3 Full-128MB Memtest Wrapper
// =============================================================================
// Showcases single-module quickddr3 + shared ddr3_memtest (396 MHz CK / 99 MHz).
// =============================================================================

`timescale 1ns/1ps

module top_memtest_20k #(
    parameter LOOKAHEAD = 0
)(
    input  wire        sys_clk,      // 27 MHz (H11)
    input  wire        sys_resetn,   // T2 (Bank 4, 1.5V)
    output wire        uart_tx,      // M11 (115200 8N1)
    output wire [7:0]  leds,

    output wire        ddr_ck_p,
    output wire        ddr_ck_n,
    output wire        ddr_reset_n,
    output wire        ddr_cke,
    output wire        ddr_ras_n,
    output wire        ddr_cas_n,
    output wire        ddr_we_n,
    output wire        ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [12:0] ddr_addr,
    output wire        ddr_addr_13,  // C8 tied LOW for 1Gb chip
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p,
    inout  wire [1:0]  ddr_dqs_n
);
    assign ddr_addr_13 = 1'b0;

    wire         clk_x1, sys_rst, init_done, calib_err;
    wire [31:0]  calib_info;
    wire         req_valid, req_ready, req_we;
    wire [22:0]  req_addr;
    wire [127:0] req_wdata;
    wire [15:0]  req_wstrb;
    wire         rd_valid;
    wire [127:0] rd_data;

    quickddr3 #(
        .PHY_FAMILY ("GW2A"),
        .DEVICE     ("GW2A-18C"),
        .FREQ_MODE  (0),  // 27 MHz -> 396 MHz CK / 99 MHz clk_x1
        .LOOKAHEAD  (LOOKAHEAD),
        .ASYNC_CLK  (0),
        .ROW_BITS   (13),
        .COL_BITS   (10),
        .BA_BITS    (3),
        .LANES      (2),
        .TAG_BITS   (4),
        .ADDR_MAP   ("RBC"),
        .DENSITY_GB (1),
        .SIM_FAST   (0)
    ) u_qddr3 (
        .clkin       (sys_clk),
        .rst_n       (sys_resetn),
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
        .ddr_cs_n    (), // Hardwired LOW on Tang Primer 20K PCB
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
        .ADDR_W    (23), // 128 MB (8,388,608 x 16B bursts)
        .CLK_MHZ   (99),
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
    input  wire        sys_clk,
    input  wire        sys_resetn,
    output wire        uart_tx,
    output wire [7:0]  leds,
    output wire        ddr_ck_p, ddr_ck_n, ddr_reset_n, ddr_cke,
    output wire        ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [12:0] ddr_addr,
    output wire        ddr_addr_13,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p, ddr_dqs_n
);
    top_memtest_20k #(.LOOKAHEAD(0)) u_top (.*);
endmodule

module top_l2 (
    input  wire        sys_clk,
    input  wire        sys_resetn,
    output wire        uart_tx,
    output wire [7:0]  leds,
    output wire        ddr_ck_p, ddr_ck_n, ddr_reset_n, ddr_cke,
    output wire        ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt,
    output wire [2:0]  ddr_ba,
    output wire [12:0] ddr_addr,
    output wire        ddr_addr_13,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p, ddr_dqs_n
);
    top_memtest_20k #(.LOOKAHEAD(1)) u_top (.*);
endmodule
