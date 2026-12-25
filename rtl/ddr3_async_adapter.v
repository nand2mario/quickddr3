// =============================================================================
// QuickDDR3 Asynchronous User-Clock Adapter (Gray-Code Dual-Clock FIFO)
// =============================================================================
// Bridges an arbitrary user clock domain (usr_clk / usr_rst) to the DDR3
// controller's 1:4 clock domain (ddr_clk = clk_x1 / ddr_rst = sys_rst) behind
// the exact same native valid/ready API, plus usr_rd_ready backpressure!
//
// Features:
//   - Compact 8-entry Gray-code dual-clock FIFOs (synthesizer chooses SSRAM or
//     BSRAM per device; synchronous ddr3_top / ASYNC_CLK=0 uses 0 BSRAM)
//   - Credit-based read throttling in ddr_clk guarantees ddr_rd_valid can NEVER
//     overflow the read FIFO, even when usr_clk << ddr_clk or usr_rd_ready == 0
//   - Full 1 burst/cycle streaming throughput across arbitrary clock ratios
//   - Synchronized usr_init_done and usr_calib_err status outputs
// =============================================================================

`timescale 1ns/1ps

module qddr3_async_fifo #(
    parameter WIDTH = 32,
    parameter DEPTH = 8  // power of 2 >= 4
)(
    input  wire             wclk,
    input  wire             wrst,
    input  wire             wpush,
    input  wire [WIDTH-1:0] wdata,
    output wire             wfull,

    input  wire             rclk,
    input  wire             rrst,
    input  wire             rpop,
    output wire [WIDTH-1:0] rdata,
    output wire             rempty,
    output wire [AW:0]      rptr_bin_in_wclk
);
    localparam integer AW = $clog2(DEPTH);

    // Dual-domain synchronized reset (asserts async if either side resets,
    // deasserts synchronously in each clock domain)
    wire rst_any = wrst || rrst;
    (* syn_srlstyle = "registers" *) reg [1:0] wrst_sh = 2'b11;
    (* syn_srlstyle = "registers" *) reg [1:0] rrst_sh = 2'b11;

    always @(posedge wclk or posedge rst_any) begin
        if (rst_any) wrst_sh <= 2'b11;
        else         wrst_sh <= {wrst_sh[0], 1'b0};
    end
    always @(posedge rclk or posedge rst_any) begin
        if (rst_any) rrst_sh <= 2'b11;
        else         rrst_sh <= {rrst_sh[0], 1'b0};
    end
    wire w_rst = wrst_sh[1];
    wire r_rst = rrst_sh[1];

    // Binary <-> Gray helpers
    function automatic [AW:0] bin2gray(input [AW:0] b);
        bin2gray = b ^ {1'b0, b[AW:1]};
    endfunction

    function automatic [AW:0] gray2bin(input [AW:0] g);
        integer i;
        begin
            gray2bin[AW] = g[AW];
            for (i = AW - 1; i >= 0; i = i - 1)
                gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction

    // Distributed SSRAM storage
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    // Write clock domain
    reg  [AW:0] wptr_bin;
    reg  [AW:0] wptr_gray;
    (* syn_srlstyle = "registers" *) reg [AW:0] rptr_gray_w1, rptr_gray_w2;

    wire [AW:0] wptr_bin_nxt  = wptr_bin + {{AW{1'b0}}, (wpush && !wfull)};
    wire [AW:0] wptr_gray_nxt = bin2gray(wptr_bin_nxt);

    // Standard Cummings full condition (top 2 Gray bits inverted, rest equal)
    assign wfull = w_rst ||
                   (wptr_gray == {~rptr_gray_w2[AW:AW-1], rptr_gray_w2[AW-2:0]});

    assign rptr_bin_in_wclk = gray2bin(rptr_gray_w2);

    always @(posedge wclk or posedge w_rst) begin
        if (w_rst) begin
            wptr_bin     <= {(AW+1){1'b0}};
            wptr_gray    <= {(AW+1){1'b0}};
            rptr_gray_w1 <= {(AW+1){1'b0}};
            rptr_gray_w2 <= {(AW+1){1'b0}};
        end else begin
            rptr_gray_w1 <= rptr_gray;
            rptr_gray_w2 <= rptr_gray_w1;
            if (wpush && !wfull) begin
                mem[wptr_bin[AW-1:0]] <= wdata;
                wptr_bin              <= wptr_bin_nxt;
                wptr_gray             <= wptr_gray_nxt;
            end
        end
    end

    // Read clock domain (FWFT async read from SSRAM)
    reg  [AW:0] rptr_bin;
    reg  [AW:0] rptr_gray;
    (* syn_srlstyle = "registers" *) reg [AW:0] wptr_gray_r1, wptr_gray_r2;

    wire [AW:0] rptr_bin_nxt  = rptr_bin + {{AW{1'b0}}, (rpop && !rempty)};
    wire [AW:0] rptr_gray_nxt = bin2gray(rptr_bin_nxt);

    assign rempty = r_rst || (rptr_gray == wptr_gray_r2);
    assign rdata  = mem[rptr_bin[AW-1:0]];

    always @(posedge rclk or posedge r_rst) begin
        if (r_rst) begin
            rptr_bin     <= {(AW+1){1'b0}};
            rptr_gray    <= {(AW+1){1'b0}};
            wptr_gray_r1 <= {(AW+1){1'b0}};
            wptr_gray_r2 <= {(AW+1){1'b0}};
        end else begin
            wptr_gray_r1 <= wptr_gray;
            wptr_gray_r2 <= wptr_gray_r1;
            if (rpop && !rempty) begin
                rptr_bin  <= rptr_bin_nxt;
                rptr_gray <= rptr_gray_nxt;
            end
        end
    end
endmodule

module ddr3_async_adapter #(
    parameter ADDR_W    = 25,
    parameter DATA_W    = 128,
    parameter STRB_W    = DATA_W / 8,
    parameter TAG_BITS  = 4,
    parameter REQ_DEPTH = 8, // power of 2 >= 4
    parameter RD_DEPTH  = 8  // power of 2 >= 4
)(
    // User clock domain (arbitrary frequency / phase)
    input  wire                usr_clk,
    input  wire                usr_rst,
    output wire                usr_init_done,
    output wire                usr_calib_err,
    input  wire                usr_req_valid,
    output wire                usr_req_ready,
    input  wire                usr_req_we,
    input  wire [ADDR_W-1:0]   usr_req_addr,
    input  wire [DATA_W-1:0]   usr_req_wdata,
    input  wire [STRB_W-1:0]   usr_req_wstrb,
    input  wire [TAG_BITS-1:0] usr_req_tag,
    output wire                usr_rd_valid,
    input  wire                usr_rd_ready,
    output wire [DATA_W-1:0]   usr_rd_data,
    output wire [TAG_BITS-1:0] usr_rd_tag,

    // DDR controller clock domain (clk_x1)
    input  wire                ddr_clk,
    input  wire                ddr_rst,
    input  wire                ddr_init_done,
    input  wire                ddr_calib_err,
    output wire                ddr_req_valid,
    input  wire                ddr_req_ready,
    output wire                ddr_req_we,
    output wire [ADDR_W-1:0]   ddr_req_addr,
    output wire [DATA_W-1:0]   ddr_req_wdata,
    output wire [STRB_W-1:0]   ddr_req_wstrb,
    output wire [TAG_BITS-1:0] ddr_req_tag,
    input  wire                ddr_rd_valid,
    input  wire [DATA_W-1:0]   ddr_rd_data,
    input  wire [TAG_BITS-1:0] ddr_rd_tag
);
    localparam integer REQ_W = 1 + ADDR_W + DATA_W + STRB_W + TAG_BITS;
    localparam integer RD_W  = DATA_W + TAG_BITS;
    localparam integer RD_AW = $clog2(RD_DEPTH);

    // Synchronize init_done & calib_err into usr_clk
    (* syn_srlstyle = "registers" *) reg [1:0] init_sync = 2'b00;
    (* syn_srlstyle = "registers" *) reg [1:0] err_sync  = 2'b00;
    always @(posedge usr_clk or posedge usr_rst) begin
        if (usr_rst) begin
            init_sync <= 2'b00;
            err_sync  <= 2'b00;
        end else begin
            init_sync <= {init_sync[0], ddr_init_done};
            err_sync  <= {err_sync[0],  ddr_calib_err};
        end
    end
    assign usr_init_done = init_sync[1];
    assign usr_calib_err = err_sync[1];

    // -------------------------------------------------------------------------
    // 1. Request Async FIFO (usr_clk -> ddr_clk)
    // -------------------------------------------------------------------------
    wire             req_wfull, req_rempty;
    wire [REQ_W-1:0] req_wpack = {usr_req_we, usr_req_addr, usr_req_wdata, usr_req_wstrb, usr_req_tag};
    wire [REQ_W-1:0] req_rpack;
    wire             req_pop;

    qddr3_async_fifo #(
        .WIDTH (REQ_W),
        .DEPTH (REQ_DEPTH)
    ) u_req_fifo (
        .wclk             (usr_clk),
        .wrst             (usr_rst),
        .wpush            (usr_req_valid && usr_req_ready),
        .wdata            (req_wpack),
        .wfull            (req_wfull),
        .rclk             (ddr_clk),
        .rrst             (ddr_rst),
        .rpop             (req_pop),
        .rdata            (req_rpack),
        .rempty           (req_rempty),
        .rptr_bin_in_wclk ()
    );

    assign usr_req_ready = usr_init_done && !req_wfull;
    assign {ddr_req_we, ddr_req_addr, ddr_req_wdata, ddr_req_wstrb, ddr_req_tag} = req_rpack;

    // -------------------------------------------------------------------------
    // 2. Read Response Async FIFO (ddr_clk -> usr_clk) + Exact Credit Tracker
    // -------------------------------------------------------------------------
    // rd_issued_cnt counts every read accepted by ddr3_top (mod 2*RD_DEPTH).
    // Comparing against rd_rptr_bin_ddr (reads popped by usr_clk) bounds total
    // (in-flight + buffered) reads to <= RD_DEPTH, guaranteeing zero overflow!
    wire             rd_rempty;
    wire [RD_AW:0]   rd_rptr_bin_ddr;
    wire [RD_W-1:0]  rd_rpack;

    wire rst_any = usr_rst || ddr_rst;
    (* syn_srlstyle = "registers" *) reg [1:0] ddr_rst_sh = 2'b11;
    always @(posedge ddr_clk or posedge rst_any) begin
        if (rst_any) ddr_rst_sh <= 2'b11;
        else         ddr_rst_sh <= {ddr_rst_sh[0], 1'b0};
    end
    wire d_rst = ddr_rst_sh[1];

    reg  [RD_AW:0] rd_issued_cnt;
    wire [RD_AW:0] rd_committed = rd_issued_cnt - rd_rptr_bin_ddr;
    wire           rd_has_credit = (rd_committed < RD_DEPTH[RD_AW:0]);

    assign ddr_req_valid = !d_rst && !req_rempty && (ddr_req_we || rd_has_credit);
    assign req_pop       = ddr_req_valid && ddr_req_ready;

    always @(posedge ddr_clk or posedge d_rst) begin
        if (d_rst) begin
            rd_issued_cnt <= {(RD_AW+1){1'b0}};
        end else if (req_pop && !ddr_req_we) begin
            rd_issued_cnt <= rd_issued_cnt + {{RD_AW{1'b0}}, 1'b1};
        end
    end

    qddr3_async_fifo #(
        .WIDTH (RD_W),
        .DEPTH (RD_DEPTH)
    ) u_rd_fifo (
        .wclk             (ddr_clk),
        .wrst             (ddr_rst),
        .wpush            (ddr_rd_valid),
        .wdata            ({ddr_rd_data, ddr_rd_tag}),
        .wfull            (),
        .rclk             (usr_clk),
        .rrst             (usr_rst),
        .rpop             (usr_rd_valid && usr_rd_ready),
        .rdata            (rd_rpack),
        .rempty           (rd_rempty),
        .rptr_bin_in_wclk (rd_rptr_bin_ddr)
    );

    assign usr_rd_valid = !rd_rempty;
    assign {usr_rd_data, usr_rd_tag} = rd_rpack;
endmodule
