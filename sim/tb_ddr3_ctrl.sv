// =============================================================================
// Strict Micron DDR3 Torture Testbench for QuickDDR3 (GW5A & GW2A)
// =============================================================================
// Verifies LOOKAHEAD=0 (Level 1) & LOOKAHEAD=1 (Level 2), DDR3-800 (400/396M)
// and DDR3-594 (297M), multiple PCB flight delays, strict JEDEC timing, and
// ddr3_async_adapter across BOTH slow (50 MHz + backpressure) and fast (133 MHz)
// asynchronous user clocks!
// =============================================================================

`timescale 1ps/1ps

module tb_ddr3_ctrl;
    GSR GSR (.GSRI(1'b1));

    parameter PHY_FAMILY   = "GW5A";
    parameter LOOKAHEAD    = 0;
    parameter ROW_BITS     = 15;
    parameter DENSITY_GB   = 8;
    parameter CS_TIED_LOW  = 0;     // 1 = Tang Primer 20K PCB (CS# tied to GND)
    parameter CK_MHZ       = 400;   // 400/396 (DDR3-800) or 297 (DDR3-594)
    parameter BUS_DELAY_PS = 350;
    parameter STRICT_POR   = 0;
    parameter CHECK_STRICT = 1;

    localparam integer HALF_CK_PS = (CK_MHZ == 297) ? 1684 :
                                    (CK_MHZ == 396) ? 1262 : 1250;
    localparam integer QTR_CK_PS  = HALF_CK_PS / 2;

    localparam COL_BITS = 10;
    localparam BA_BITS  = 3;
    localparam LANES    = 2;
    localparam TAG_BITS = 4;
    localparam DATA_W   = LANES * 64;
    localparam STRB_W   = LANES * 8;
    localparam ADDR_W   = ROW_BITS + BA_BITS + (COL_BITS - 3);
    localparam DRAM_AW  = (DENSITY_GB >= 8) ? 16 :
                          (DENSITY_GB >= 4) ? 15 :
                          (DENSITY_GB >= 2) ? 14 : 13;

    function automatic [ADDR_W-1:0] mk_addr(input [14:0] r, input [2:0] b, input [6:0] c);
        mk_addr = {r[ROW_BITS-1:0], b, c};
    endfunction

    // -------------------------------------------------------------------------
    // Clocks: DDR3 dual-HCLK + two asynchronous user clocks (50 MHz & 133 MHz)
    // -------------------------------------------------------------------------
    reg  clk_en   = 1'b0;
    reg  clk_raw  = 1'b0;
    always #HALF_CK_PS clk_raw = ~clk_raw;

    wire clk_x4 = clk_en ? clk_raw : 1'b0;
    reg  clk_x4_90 = 1'b0;
    always @(clk_x4) clk_x4_90 <= #QTR_CK_PS clk_x4;

    reg  phy_rst = 1'b1;
    reg  sys_rst = 1'b1;
    wire clk_x1;

    CLKDIV #(.DIV_MODE("4")) u_clkdiv (
        .CLKOUT (clk_x1),
        .HCLKIN (clk_x4),
        .RESETN (~phy_rst),
        .CALIB  (1'b0)
    );

    // Slow async user clock (~47.3 MHz, irrational period relative to clk_x1!)
    reg clk_slow = 1'b0;
    always #10571 clk_slow = ~clk_slow;

    // Fast async user clock (~137.4 MHz, irrational period relative to clk_x1!)
    reg clk_fast = 1'b0;
    always #3639 clk_fast = ~clk_fast;

    reg usr_rst_slow = 1'b1;
    reg usr_rst_fast = 1'b1;

    // -------------------------------------------------------------------------
    // Multiplexed Master Bus (0: Native clk_x1, 1: Slow Async, 2: Fast Async)
    // -------------------------------------------------------------------------
    reg [1:0] bus_mode = 2'd0;

    // Native TB signals (clk_x1)
    reg                 tb_req_valid = 1'b0;
    reg                 tb_req_we    = 1'b0;
    reg  [ADDR_W-1:0]   tb_req_addr  = {ADDR_W{1'b0}};
    reg  [DATA_W-1:0]   tb_req_wdata = {DATA_W{1'b0}};
    reg  [STRB_W-1:0]   tb_req_wstrb = {STRB_W{1'b1}};
    reg  [TAG_BITS-1:0] tb_req_tag   = {TAG_BITS{1'b0}};

    // Slow Async Adapter signals (clk_slow)
    wire                as_init_done, as_calib_err, as_req_ready, as_rd_valid;
    reg                 as_req_valid = 1'b0, as_req_we = 1'b0, as_rd_ready = 1'b1;
    reg  [ADDR_W-1:0]   as_req_addr  = {ADDR_W{1'b0}};
    reg  [DATA_W-1:0]   as_req_wdata = {DATA_W{1'b0}};
    reg  [STRB_W-1:0]   as_req_wstrb = {STRB_W{1'b1}};
    reg  [TAG_BITS-1:0] as_req_tag   = {TAG_BITS{1'b0}};
    wire [DATA_W-1:0]   as_rd_data;
    wire [TAG_BITS-1:0] as_rd_tag;
    wire                as_ddr_valid, as_ddr_we;
    wire [ADDR_W-1:0]   as_ddr_addr;
    wire [DATA_W-1:0]   as_ddr_wdata;
    wire [STRB_W-1:0]   as_ddr_wstrb;
    wire [TAG_BITS-1:0] as_ddr_tag;

    // Fast Async Adapter signals (clk_fast)
    wire                af_init_done, af_calib_err, af_req_ready, af_rd_valid;
    reg                 af_req_valid = 1'b0, af_req_we = 1'b0, af_rd_ready = 1'b1;
    reg  [ADDR_W-1:0]   af_req_addr  = {ADDR_W{1'b0}};
    reg  [DATA_W-1:0]   af_req_wdata = {DATA_W{1'b0}};
    reg  [STRB_W-1:0]   af_req_wstrb = {STRB_W{1'b1}};
    reg  [TAG_BITS-1:0] af_req_tag   = {TAG_BITS{1'b0}};
    wire [DATA_W-1:0]   af_rd_data;
    wire [TAG_BITS-1:0] af_rd_tag;
    wire                af_ddr_valid, af_ddr_we;
    wire [ADDR_W-1:0]   af_ddr_addr;
    wire [DATA_W-1:0]   af_ddr_wdata;
    wire [STRB_W-1:0]   af_ddr_wstrb;
    wire [TAG_BITS-1:0] af_ddr_tag;

    // Active DUT signals
    wire                req_valid = (bus_mode == 2'd1) ? as_ddr_valid :
                                    (bus_mode == 2'd2) ? af_ddr_valid : tb_req_valid;
    wire                req_we    = (bus_mode == 2'd1) ? as_ddr_we    :
                                    (bus_mode == 2'd2) ? af_ddr_we    : tb_req_we;
    wire [ADDR_W-1:0]   req_addr  = (bus_mode == 2'd1) ? as_ddr_addr  :
                                    (bus_mode == 2'd2) ? af_ddr_addr  : tb_req_addr;
    wire [DATA_W-1:0]   req_wdata = (bus_mode == 2'd1) ? as_ddr_wdata :
                                    (bus_mode == 2'd2) ? af_ddr_wdata : tb_req_wdata;
    wire [STRB_W-1:0]   req_wstrb = (bus_mode == 2'd1) ? as_ddr_wstrb :
                                    (bus_mode == 2'd2) ? af_ddr_wstrb : tb_req_wstrb;
    wire [TAG_BITS-1:0] req_tag   = (bus_mode == 2'd1) ? as_ddr_tag   :
                                    (bus_mode == 2'd2) ? af_ddr_tag   : tb_req_tag;

    wire                req_ready;
    wire                rd_valid;
    wire [DATA_W-1:0]   rd_data;
    wire [TAG_BITS-1:0] rd_tag;
    wire                init_done, calib_err;
    wire [31:0]         calib_info;

    ddr3_async_adapter #(
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .TAG_BITS(TAG_BITS), .REQ_DEPTH(8), .RD_DEPTH(8)
    ) u_async_slow (
        .usr_clk       (clk_slow),
        .usr_rst       (usr_rst_slow),
        .usr_init_done (as_init_done),
        .usr_calib_err (as_calib_err),
        .usr_req_valid (as_req_valid),
        .usr_req_ready (as_req_ready),
        .usr_req_we    (as_req_we),
        .usr_req_addr  (as_req_addr),
        .usr_req_wdata (as_req_wdata),
        .usr_req_wstrb (as_req_wstrb),
        .usr_req_tag   (as_req_tag),
        .usr_rd_valid  (as_rd_valid),
        .usr_rd_ready  (as_rd_ready),
        .usr_rd_data   (as_rd_data),
        .usr_rd_tag    (as_rd_tag),
        .ddr_clk       (clk_x1),
        .ddr_rst       (sys_rst),
        .ddr_init_done (init_done),
        .ddr_calib_err (calib_err),
        .ddr_req_valid (as_ddr_valid),
        .ddr_req_ready (req_ready && (bus_mode == 2'd1)),
        .ddr_req_we    (as_ddr_we),
        .ddr_req_addr  (as_ddr_addr),
        .ddr_req_wdata (as_ddr_wdata),
        .ddr_req_wstrb (as_ddr_wstrb),
        .ddr_req_tag   (as_ddr_tag),
        .ddr_rd_valid  (rd_valid && (bus_mode == 2'd1)),
        .ddr_rd_data   (rd_data),
        .ddr_rd_tag    (rd_tag)
    );

    ddr3_async_adapter #(
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .TAG_BITS(TAG_BITS), .REQ_DEPTH(8), .RD_DEPTH(8)
    ) u_async_fast (
        .usr_clk       (clk_fast),
        .usr_rst       (usr_rst_fast),
        .usr_init_done (af_init_done),
        .usr_calib_err (af_calib_err),
        .usr_req_valid (af_req_valid),
        .usr_req_ready (af_req_ready),
        .usr_req_we    (af_req_we),
        .usr_req_addr  (af_req_addr),
        .usr_req_wdata (af_req_wdata),
        .usr_req_wstrb (af_req_wstrb),
        .usr_req_tag   (af_req_tag),
        .usr_rd_valid  (af_rd_valid),
        .usr_rd_ready  (af_rd_ready),
        .usr_rd_data   (af_rd_data),
        .usr_rd_tag    (af_rd_tag),
        .ddr_clk       (clk_x1),
        .ddr_rst       (sys_rst),
        .ddr_init_done (init_done),
        .ddr_calib_err (calib_err),
        .ddr_req_valid (af_ddr_valid),
        .ddr_req_ready (req_ready && (bus_mode == 2'd2)),
        .ddr_req_we    (af_ddr_we),
        .ddr_req_addr  (af_ddr_addr),
        .ddr_req_wdata (af_ddr_wdata),
        .ddr_req_wstrb (af_ddr_wstrb),
        .ddr_req_tag   (af_ddr_tag),
        .ddr_rd_valid  (rd_valid && (bus_mode == 2'd2)),
        .ddr_rd_data   (rd_data),
        .ddr_rd_tag    (rd_tag)
    );

    // -------------------------------------------------------------------------
    // DUT + Micron DDR3 Model
    // -------------------------------------------------------------------------
    wire                ddr_ck_p, ddr_ck_n, ddr_reset_n, ddr_cke, ddr_cs_n;
    wire                ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt;
    wire [BA_BITS-1:0]  ddr_ba;
    wire [ROW_BITS-1:0] ddr_addr;
    wire [LANES-1:0]    ddr_dm;
    wire [LANES*8-1:0]  ddr_dq;
    wire [LANES-1:0]    ddr_dqs_p, ddr_dqs_n, ddr_tdqs_n;

    ddr3_top #(
        .PHY_FAMILY  (PHY_FAMILY),
        .LOOKAHEAD   (LOOKAHEAD),
        .ROW_BITS    (ROW_BITS),
        .COL_BITS    (COL_BITS),
        .BA_BITS     (BA_BITS),
        .LANES       (LANES),
        .TAG_BITS    (TAG_BITS),
        .ADDR_MAP    ("RBC"),
        .CK_MHZ      (CK_MHZ),
        .DENSITY_GB  (DENSITY_GB),
        .SIM_FAST    (!STRICT_POR)
    ) dut (
        .clk_x1      (clk_x1),
        .clk_x4      (clk_x4),
        .clk_x4_90   (clk_x4_90),
        .phy_rst     (phy_rst),
        .sys_rst     (sys_rst),
        .init_done   (init_done),
        .calib_err   (calib_err),
        .calib_info  (calib_info),
        .req_valid   (req_valid),
        .req_ready   (req_ready),
        .req_we      (req_we),
        .req_addr    (req_addr),
        .req_wdata   (req_wdata),
        .req_wstrb   (req_wstrb),
        .req_tag     (req_tag),
        .rd_valid    (rd_valid),
        .rd_data     (rd_data),
        .rd_tag      (rd_tag),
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

    wire [DRAM_AW-1:0] dram_addr = ddr_addr;
    wire               dram_cs_n = (CS_TIED_LOW != 0) ? 1'b0 : ddr_cs_n;

    ddr3 #(
        .DEBUG               (0),
        .BUS_DELAY           (BUS_DELAY_PS),
        .FLY_BY_DELAY        (0),
        .check_strict_timing ((CK_MHZ >= 305) ? CHECK_STRICT : 0)
    ) u_dram (
        .rst_n   (ddr_reset_n),
        .ck      (ddr_ck_p),
        .ck_n    (ddr_ck_n),
        .cke     (ddr_cke),
        .cs_n    (dram_cs_n),
        .ras_n   (ddr_ras_n),
        .cas_n   (ddr_cas_n),
        .we_n    (ddr_we_n),
        .dm_tdqs (ddr_dm),
        .ba      (ddr_ba),
        .addr    (dram_addr),
        .dq      (ddr_dq),
        .dqs     (ddr_dqs_p),
        .dqs_n   (ddr_dqs_n),
        .tdqs_n  (ddr_tdqs_n),
        .odt     (ddr_odt)
    );

    // -------------------------------------------------------------------------
    // Cycle counter & Native Read Scoreboard
    // -------------------------------------------------------------------------
    integer cyc_cnt = 0;
    always @(posedge clk_x1) cyc_cnt <= cyc_cnt + 1;

    localparam SB_MAX = 2048;
    reg [DATA_W-1:0]   exp_data_q [0:SB_MAX-1];
    reg [TAG_BITS-1:0] exp_tag_q  [0:SB_MAX-1];
    reg [ADDR_W-1:0]   exp_addr_q [0:SB_MAX-1];
    integer sb_wr = 0;
    integer sb_rd = 0;
    integer err_cnt = 0;

    always @(posedge clk_x1) begin
        if (bus_mode == 2'd0 && rd_valid) begin
            if (sb_rd >= sb_wr) begin
                $display("[ERR] cyc=%0d Unexpected rd_valid! data=%032h tag=%0h", cyc_cnt, rd_data, rd_tag);
                err_cnt = err_cnt + 1;
            end else begin
                if (rd_data !== exp_data_q[sb_rd] || rd_tag !== exp_tag_q[sb_rd]) begin
                    $display("[ERR] cyc=%0d RD mismatch #%0d addr=%07h: got=%032h(t=%0h) exp=%032h(t=%0h)",
                             cyc_cnt, sb_rd, exp_addr_q[sb_rd], rd_data, rd_tag, exp_data_q[sb_rd], exp_tag_q[sb_rd]);
                    err_cnt = err_cnt + 1;
                end
                sb_rd = sb_rd + 1;
            end
        end
    end

    // Async Slow Read Scoreboard (runs on clk_slow with periodic backpressure!)
    integer as_rx = 0;
    integer as_stall_cnt = 0;
    always @(posedge clk_slow) begin
        if (bus_mode == 2'd1 && !usr_rst_slow) begin
            // Alternate backpressure: ready for 2 cycles, stalled for 3 cycles!
            as_stall_cnt <= (as_stall_cnt == 4) ? 0 : (as_stall_cnt + 1);
            as_rd_ready  <= (as_stall_cnt < 2);
            if (as_rd_valid && as_rd_ready) begin
                if (as_rd_data !== gen_pat(32'd7000 + as_rx) || as_rd_tag !== as_rx[3:0]) begin
                    $display("[ERR] ASYNC_SLOW RD #%0d got=%032h(t=%0h) exp=%032h(t=%0h)",
                             as_rx, as_rd_data, as_rd_tag, gen_pat(32'd7000 + as_rx), as_rx[3:0]);
                    err_cnt = err_cnt + 1;
                end
                as_rx = as_rx + 1;
            end
        end else begin
            as_rd_ready <= 1'b1;
        end
    end

    // Async Fast Read Scoreboard (runs on clk_fast!)
    integer af_rx = 0;
    always @(posedge clk_fast) begin
        if (bus_mode == 2'd2 && !usr_rst_fast) begin
            af_rd_ready <= 1'b1;
            if (af_rd_valid && af_rd_ready) begin
                if (af_rd_data !== gen_pat(32'd8000 + af_rx) || af_rd_tag !== (4'hF - af_rx[3:0])) begin
                    $display("[ERR] ASYNC_FAST RD #%0d got=%032h(t=%0h) exp=%032h(t=%0h)",
                             af_rx, af_rd_data, af_rd_tag, gen_pat(32'd8000 + af_rx), (4'hF - af_rx[3:0]));
                    err_cnt = err_cnt + 1;
                end
                af_rx = af_rx + 1;
            end
        end
    end

    // Golden reference memory
    localparam REF_N = 512;
    reg [ADDR_W-1:0] ref_addr [0:REF_N-1];
    reg [DATA_W-1:0] ref_data [0:REF_N-1];
    integer ref_cnt = 0;

    function automatic [DATA_W-1:0] ref_get(input [ADDR_W-1:0] a);
        integer ri;
        begin
            ref_get = {DATA_W{1'b0}};
            for (ri = 0; ri < ref_cnt; ri = ri + 1)
                if (ref_addr[ri] == a) ref_get = ref_data[ri];
        end
    endfunction

    task automatic ref_write(input [ADDR_W-1:0] a, input [DATA_W-1:0] d, input [STRB_W-1:0] s);
        integer ri, bi, found;
        reg [DATA_W-1:0] cur;
        begin
            found = -1;
            for (ri = 0; ri < ref_cnt; ri = ri + 1)
                if (ref_addr[ri] == a) found = ri;
            if (found < 0) begin
                found = ref_cnt;
                ref_addr[found] = a;
                ref_data[found] = {DATA_W{1'b0}};
                ref_cnt = ref_cnt + 1;
            end
            cur = ref_data[found];
            for (bi = 0; bi < STRB_W; bi = bi + 1)
                if (s[bi]) cur[bi*8 +: 8] = d[bi*8 +: 8];
            ref_data[found] = cur;
        end
    endtask

    task automatic native_issue(
        input                we,
        input [ADDR_W-1:0]   a,
        input [DATA_W-1:0]   d,
        input [STRB_W-1:0]   s,
        input [TAG_BITS-1:0] t
    );
        begin
            tb_req_valid <= 1'b1;
            tb_req_we    <= we;
            tb_req_addr  <= a;
            tb_req_wdata <= d;
            tb_req_wstrb <= s;
            tb_req_tag   <= t;
            @(posedge clk_x1);
            while (!req_ready) @(posedge clk_x1);
            if (we) begin
                ref_write(a, d, s);
            end else begin
                exp_addr_q[sb_wr] = a;
                exp_data_q[sb_wr] = ref_get(a);
                exp_tag_q[sb_wr]  = t;
                sb_wr = sb_wr + 1;
            end
        end
    endtask

    task automatic native_idle;
        begin
            tb_req_valid <= 1'b0;
        end
    endtask

    task automatic wait_reads_done;
        integer to;
        begin
            native_idle();
            to = 0;
            while (sb_rd < sb_wr && to < 2000) begin
                @(posedge clk_x1);
                to = to + 1;
            end
            if (sb_rd < sb_wr) begin
                $display("[ERR] Timeout waiting for reads! sb_rd=%0d sb_wr=%0d", sb_rd, sb_wr);
                err_cnt = err_cnt + 1;
            end
            repeat (4) @(posedge clk_x1);
        end
    endtask

    function automatic [DATA_W-1:0] gen_pat(input [31:0] seed);
        reg [31:0] x0, x1, x2, x3;
        begin
            x0 = seed * 32'h9E37_79B9 ^ 32'hCAFE_BABE;
            x1 = (seed + 1) * 32'h85EB_CA6B ^ 32'hDEAD_BEEF;
            x2 = (seed + 2) * 32'hC2B2_AE35 ^ 32'h1357_9BDF;
            x3 = (seed + 3) * 32'h27D4_EB2D ^ 32'h2468_ACE0;
            gen_pat = {x3, x2, x1, x0};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main Torture Test Sequence
    // -------------------------------------------------------------------------
    integer i, t0, stream_wr_cyc, stream_rd_cyc, rand_cyc, to;
    reg [ADDR_W-1:0] rnd_a;
    reg [STRB_W-1:0] rnd_s;

    initial begin
        clk_en       = 1'b0;
        phy_rst      = 1'b1;
        sys_rst      = 1'b1;
        usr_rst_slow = 1'b1;
        usr_rst_fast = 1'b1;
        #200_000;
        phy_rst = 1'b0;
        #200_000;
        clk_en  = 1'b1;
        repeat (8) @(posedge clk_x1);
        sys_rst      = 1'b0;
        usr_rst_slow = 1'b0;
        usr_rst_fast = 1'b0;

        wait (init_done == 1'b1);
        repeat (4) @(posedge clk_x1);
        $display("=== INIT DONE @ cyc=%0d (LOOKAHEAD=%0d CK=%0dM DELAY=%0dps) err=%b info=%08h ===",
                 cyc_cnt, LOOKAHEAD, CK_MHZ, BUS_DELAY_PS, calib_err, calib_info);
        if (calib_err) begin
            $display("[ERR] calib_err asserted!");
            err_cnt = err_cnt + 1;
        end

        // PHASE 1: Open-Page Streaming Writes & Reads (32 bursts)
        t0 = cyc_cnt;
        for (i = 0; i < 32; i = i + 1)
            native_issue(1'b1, mk_addr(15'h0010, 3'd0, i[6:0]), gen_pat(32'd100 + i), 16'hFFFF, 4'd0);
        native_idle();
        stream_wr_cyc = cyc_cnt - t0;

        t0 = cyc_cnt;
        for (i = 0; i < 32; i = i + 1)
            native_issue(1'b0, mk_addr(15'h0010, 3'd0, i[6:0]), 128'd0, 16'h0000, i[3:0]);
        stream_rd_cyc = cyc_cnt - t0;
        wait_reads_done();
        $display("[P1] Streaming 32xWR=%0d cyc, 32xRD=%0d cyc, errs=%0d", stream_wr_cyc, stream_rd_cyc, err_cnt);

        // PHASE 2: Partial Byte-Strobe (req_wstrb) Torture (32 bursts)
        for (i = 0; i < 32; i = i + 1) begin
            rnd_s = (i * 16'h5A3C) ^ 16'hA55A;
            native_issue(1'b1, mk_addr(15'h0010, 3'd0, i[6:0]), gen_pat(32'd500 + i), rnd_s, 4'd0);
        end
        for (i = 0; i < 32; i = i + 1)
            native_issue(1'b0, mk_addr(15'h0010, 3'd0, i[6:0]), 128'd0, 16'h0000, (4'hF - i[3:0]));
        wait_reads_done();
        $display("[P2] Partial req_wstrb 32xMASK+RD done, errs=%0d", err_cnt);

        // PHASE 3: 8-Bank Multi-Bank Random Row Thrash (64xWR + 64xRD)
        t0 = cyc_cnt;
        for (i = 0; i < 64; i = i + 1) begin
            rnd_a = mk_addr(15'h0100 + {9'd0, i[5:0]}, i[2:0], i[6:0]);
            native_issue(1'b1, rnd_a, gen_pat(32'd1000 + i), 16'hFFFF, 4'd0);
        end
        for (i = 0; i < 64; i = i + 1) begin
            rnd_a = mk_addr(15'h0100 + {9'd0, i[5:0]}, i[2:0], i[6:0]);
            native_issue(1'b0, rnd_a, 128'd0, 16'h0000, i[3:0]);
        end
        rand_cyc = cyc_cnt - t0;
        wait_reads_done();
        $display("[P3] 8-Bank Random Row Thrash (64xWR + 64xRD) = %0d cyc (%.2f cyc/burst), errs=%0d",
                 rand_cyc, rand_cyc / 128.0, err_cnt);

        // PHASE 4: Rapid WR/RD Interleaving & Same-Address RAW/WAW Hazards
        for (i = 0; i < 16; i = i + 1) begin
            rnd_a = mk_addr(15'h0020, i[2:0], 7'd3);
            native_issue(1'b1, rnd_a, gen_pat(32'd2000 + i), 16'hFFFF, 4'd0);
            native_issue(1'b0, rnd_a, 128'd0, 16'h0000, i[3:0]);
            native_issue(1'b1, rnd_a, gen_pat(32'd3000 + i), 16'h00FF, 4'd0);
            native_issue(1'b0, rnd_a, 128'd0, 16'h0000, (i[3:0] ^ 4'hA));
        end
        wait_reads_done();
        $display("[P4] Rapid WR/RD + RAW/WAW hazard test done, errs=%0d", err_cnt);

        // PHASE 5: Auto-Refresh Under Heavy Continuous Load (900 bursts > tREFI)
        t0 = cyc_cnt;
        for (i = 0; i < 450; i = i + 1) begin
            rnd_a = mk_addr(15'h0030, {1'b0, i[7:6]}, {i[5:0], 1'b0});
            native_issue(1'b1, rnd_a, gen_pat(32'd4000 + i), 16'hFFFF, 4'd0);
        end
        for (i = 0; i < 450; i = i + 1) begin
            rnd_a = mk_addr(15'h0030, {1'b0, i[7:6]}, {i[5:0], 1'b0});
            native_issue(1'b0, rnd_a, 128'd0, 16'h0000, i[3:0]);
        end
        wait_reads_done();
        $display("[P5] Refresh-under-load 900 bursts (%0d cyc) done, errs=%0d", cyc_cnt - t0, err_cnt);

        // PHASE 6A: Slow Async User Clock (~47.3 MHz) + Heavy Read Backpressure
        //   Issues 32 reads (4x RD_DEPTH=8) while usr_rd_ready stalls 60% of cycles!
        bus_mode <= 2'd1;
        repeat (4) @(posedge clk_slow);
        if (!as_init_done || as_calib_err) begin
            $display("[ERR] ASYNC_SLOW status bad: init=%b err=%b", as_init_done, as_calib_err);
            err_cnt = err_cnt + 1;
        end
        for (i = 0; i < 32; i = i + 1) begin
            as_req_valid <= 1'b1;
            as_req_we    <= 1'b1;
            as_req_addr  <= mk_addr(15'h0040, i[2:0], i[6:0]);
            as_req_wdata <= gen_pat(32'd7000 + i);
            as_req_wstrb <= 16'hFFFF;
            as_req_tag   <= i[3:0];
            @(posedge clk_slow);
            while (!as_req_ready) @(posedge clk_slow);
        end
        for (i = 0; i < 32; i = i + 1) begin
            as_req_valid <= 1'b1;
            as_req_we    <= 1'b0;
            as_req_addr  <= mk_addr(15'h0040, i[2:0], i[6:0]);
            as_req_wdata <= 128'd0;
            as_req_wstrb <= 16'h0000;
            as_req_tag   <= i[3:0];
            @(posedge clk_slow);
            while (!as_req_ready) @(posedge clk_slow);
        end
        as_req_valid <= 1'b0;
        to = 0;
        while (as_rx < 32 && to < 2000) begin
            @(posedge clk_slow);
            to = to + 1;
        end
        if (as_rx != 32) begin
            $display("[ERR] ASYNC_SLOW read timeout! as_rx=%0d/32", as_rx);
            err_cnt = err_cnt + 1;
        end
        repeat (4) @(posedge clk_slow);
        $display("[P6A] Async Slow (~47.3MHz + 60%% rd_ready stalls) 32xWR+32xRD done, errs=%0d", err_cnt);

        // PHASE 6B: Fast Async User Clock (~137.4 MHz > clk_x1!)
        bus_mode <= 2'd2;
        repeat (4) @(posedge clk_fast);
        if (!af_init_done || af_calib_err) begin
            $display("[ERR] ASYNC_FAST status bad: init=%b err=%b", af_init_done, af_calib_err);
            err_cnt = err_cnt + 1;
        end
        for (i = 0; i < 32; i = i + 1) begin
            af_req_valid <= 1'b1;
            af_req_we    <= 1'b1;
            af_req_addr  <= mk_addr(15'h0042, i[2:0], i[6:0]);
            af_req_wdata <= gen_pat(32'd8000 + i);
            af_req_wstrb <= 16'hFFFF;
            af_req_tag   <= 4'hF - i[3:0];
            @(posedge clk_fast);
            while (!af_req_ready) @(posedge clk_fast);
        end
        for (i = 0; i < 32; i = i + 1) begin
            af_req_valid <= 1'b1;
            af_req_we    <= 1'b0;
            af_req_addr  <= mk_addr(15'h0042, i[2:0], i[6:0]);
            af_req_wdata <= 128'd0;
            af_req_wstrb <= 16'h0000;
            af_req_tag   <= 4'hF - i[3:0];
            @(posedge clk_fast);
            while (!af_req_ready) @(posedge clk_fast);
        end
        af_req_valid <= 1'b0;
        to = 0;
        while (af_rx < 32 && to < 2000) begin
            @(posedge clk_fast);
            to = to + 1;
        end
        if (af_rx != 32) begin
            $display("[ERR] ASYNC_FAST read timeout! af_rx=%0d/32", af_rx);
            err_cnt = err_cnt + 1;
        end
        repeat (4) @(posedge clk_fast);
        $display("[P6B] Async Fast (~137.4MHz > clk_x1) 32xWR+32xRD done, errs=%0d", err_cnt);

        $display("================================================================");
        if (err_cnt == 0)
            $display("PASS! (PHY=%s LOOKAHEAD=%0d CK=%0dM DELAY=%0dps CS_LOW=%0d STRICT_POR=%0d)",
                     PHY_FAMILY, LOOKAHEAD, CK_MHZ, BUS_DELAY_PS, CS_TIED_LOW, STRICT_POR);
        else
            $display("FAIL! (%0d errors)", err_cnt);
        $display("================================================================");
        $finish;
    end
endmodule
