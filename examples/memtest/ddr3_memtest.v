// =============================================================================
// QuickDDR3 Shared Full-Memory Stress Test & Bandwidth Benchmark
// =============================================================================
// Shared across all boards (Tang Primer 20K 128 MB, Tang Console 60K/138K 512 MB):
//   - T1: Full-capacity streaming write + readback verify (2^ADDR_W x 16B bursts)
//   - T2: 65,536 random 8-bank row-miss writes + reads (benchmarks L1 vs L2)
//   - T3: 65,536 partial byte-masked (req_wstrb / DM) writes + readback verify
//   - T4: 200 ms idle auto-refresh retention verify across all 8 banks
//   - Prints compact hex telemetry over UART (115200 8N1) and loops forever
// =============================================================================

`timescale 1ns/1ps

module qddr3_uart_tx #(
    parameter CLKS_PER_BIT = 868
)(
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] data,
    input  wire       valid,
    output wire       ready,
    output reg        tx
);
    reg [9:0]  shreg;
    reg [3:0]  bit_cnt;
    reg [10:0] clk_cnt;

    assign ready = (bit_cnt == 4'd0);

    always @(posedge clk) begin
        if (rst) begin
            tx      <= 1'b1;
            bit_cnt <= 4'd0;
            clk_cnt <= 11'd0;
            shreg   <= 10'h3FF;
        end else if (bit_cnt == 4'd0) begin
            tx <= 1'b1;
            if (valid) begin
                shreg   <= {1'b1, data, 1'b0};
                bit_cnt <= 4'd10;
                clk_cnt <= 11'd0;
            end
        end else begin
            tx <= shreg[0];
            if (clk_cnt == CLKS_PER_BIT - 1) begin
                clk_cnt <= 11'd0;
                shreg   <= {1'b1, shreg[9:1]};
                bit_cnt <= bit_cnt - 4'd1;
            end else begin
                clk_cnt <= clk_cnt + 11'd1;
            end
        end
    end
endmodule

module ddr3_memtest #(
    parameter ADDR_W    = 25,  // 23 = 128 MB (1Gb), 25 = 512 MB (4Gb)
    parameter CLK_MHZ   = 100, // clk_x1 frequency in MHz (99 or 100)
    parameter LOOKAHEAD = 0    // printed in UART banner
)(
    input  wire              clk,
    input  wire              rst,
    input  wire              init_done,
    input  wire              calib_err,
    input  wire [31:0]       calib_info,

    output reg               req_valid,
    input  wire              req_ready,
    output reg               req_we,
    output reg  [ADDR_W-1:0] req_addr,
    output reg  [127:0]      req_wdata,
    output reg  [15:0]       req_wstrb,

    input  wire              rd_valid,
    input  wire [127:0]      rd_data,

    output wire              uart_tx,
    output wire [7:0]        leds
);
    localparam integer UART_DIV     = (CLK_MHZ * 1000000 + 57600) / 115200;
    localparam integer WAIT_200MS   = CLK_MHZ * 200000;
    localparam integer PAUSE_CYC    = CLK_MHZ * 1500000;
    localparam [ADDR_W:0] T1_LAST   = {1'b0, {ADDR_W{1'b1}}};
    localparam [ADDR_W:0] T1_COUNT  = {1'b1, {ADDR_W{1'b0}}};

    // Fast address-based 128-bit pattern generator (2 LUT levels)
    function automatic [127:0] make_pat(input [ADDR_W-1:0] a, input [31:0] salt);
        reg [31:0] a32, h0, h1, h2, h3;
        begin
            a32 = {{(32-ADDR_W){1'b0}}, a};
            h0  = (a32 ^ {9'h15A, a32[22:0]}) ^ salt ^ {a32[15:0], a32[22:7]};
            h1  = (~h0) ^ 32'h1357_9BDF;
            h2  = {h0[15:0], h0[31:16]} ^ 32'hCAFE_BABE;
            h3  = {h0[7:0], h0[31:8]} ^ 32'h2468_ACE0;
            make_pat = {h3, h2, h1, h0};
        end
    endfunction

    function automatic [15:0] make_mask(input [15:0] idx);
        make_mask = {idx[7:0], ~idx[7:0]} ^ 16'hA55A;
    endfunction

    function automatic [127:0] merge_bytes(input [127:0] old_d, input [127:0] new_d, input [15:0] strb);
        integer b;
        begin
            for (b = 0; b < 16; b = b + 1)
                merge_bytes[b*8 +: 8] = strb[b] ? new_d[b*8 +: 8] : old_d[b*8 +: 8];
        end
    endfunction

    // Random multi-bank row-miss address generator ({row, bank[2:0], col[6:0]})
    localparam integer ROW_W = ADDR_W - 10;
    function automatic [ADDR_W-1:0] rand_bank_addr(input [15:0] idx);
        reg [12:0] r13;
        begin
            r13 = idx[15:3] ^ {idx[2:0], 10'd0};
            rand_bank_addr = {{{(ROW_W-13){1'b0}}, r13}, idx[2:0], idx[6:0]};
        end
    endfunction

    function automatic [ADDR_W-1:0] t4_addr(input [11:0] idx);
        t4_addr = {{{(ROW_W-3){1'b0}}, 3'd1}, idx[2:0], idx[11:5]};
    endfunction

    localparam [3:0]
        ST_WAIT_INIT = 4'd0,
        ST_T1_WR     = 4'd1,
        ST_T1_RD     = 4'd2,
        ST_T2_WR     = 4'd3,
        ST_T2_RD     = 4'd4,
        ST_T3_WR1    = 4'd5,
        ST_T3_WR2    = 4'd6,
        ST_T3_RD     = 4'd7,
        ST_T4_WR     = 4'd8,
        ST_T4_WAIT   = 4'd9,
        ST_T4_RD     = 4'd10,
        ST_PRINT     = 4'd11,
        ST_PAUSE     = 4'd12;

    reg [3:0]      st;
    reg [ADDR_W:0] tx_idx;
    reg [ADDR_W:0] rx_idx;
    reg [31:0]     cyc_timer;
    reg [31:0]     t1_wr_cyc, t1_rd_cyc, t2_cyc;
    reg [31:0]     err_t1, err_t2, err_t3, err_t4;
    reg [7:0]      run_num;
    reg [31:0]     salt;

    reg            chk_vld, chk_vld2;
    reg [127:0]    chk_got, chk_exp;
    reg [3:0]      chk_st, chk_st2;
    reg [3:0]      chk_mis;

    wire [11:0]       next_t4_idx = tx_idx[11:0] + 12'd1;
    wire [ADDR_W-1:0] t3_rx_addr  = {{(ADDR_W-16){1'b0}}, rx_idx[15:0]};
    wire [ADDR_W-1:0] t3_tx_nxt   = {{(ADDR_W-16){1'b0}}, (tx_idx[15:0] + 16'd1)};

    wire [127:0] cur_exp_data =
        (st == ST_T1_RD) ? make_pat(rx_idx[ADDR_W-1:0], salt) :
        (st == ST_T2_RD) ? make_pat(rand_bank_addr(rx_idx[15:0]), salt ^ 32'h2222_2222) :
        (st == ST_T3_RD) ? merge_bytes(
                               make_pat(t3_rx_addr, salt ^ 32'h3333_0000),
                               make_pat(t3_rx_addr, salt ^ 32'h3333_FFFF),
                               make_mask(rx_idx[15:0])
                           ) :
                           make_pat(t4_addr(rx_idx[11:0]), salt ^ 32'h4444_4444);

    // UART reporter
    reg  [7:0] u_data;
    reg        u_valid;
    wire       u_ready;

    qddr3_uart_tx #(.CLKS_PER_BIT(UART_DIV)) u_uart (
        .clk   (clk),
        .rst   (rst),
        .data  (u_data),
        .valid (u_valid),
        .ready (u_ready),
        .tx    (uart_tx)
    );

    function automatic [7:0] hex_ch(input [3:0] v);
        hex_ch = (v < 4'd10) ? (8'h30 + {4'd0, v}) : (8'h41 + {4'd0, v - 4'd10});
    endfunction

    reg [6:0]  p_step;
    reg [31:0] p_hex;
    reg [3:0]  p_nib;
    reg        p_in_hex;

    wire all_pass = init_done && !calib_err && (err_t1 == 32'd0) && (err_t2 == 32'd0) &&
                    (err_t3 == 32'd0) && (err_t4 == 32'd0);

    reg [25:0] hb;

    always @(posedge clk) begin
        if (rst) begin
            st        <= ST_WAIT_INIT;
            tx_idx    <= {(ADDR_W+1){1'b0}};
            rx_idx    <= {(ADDR_W+1){1'b0}};
            cyc_timer <= 32'd0;
            t1_wr_cyc <= 32'd0;
            t1_rd_cyc <= 32'd0;
            t2_cyc    <= 32'd0;
            err_t1    <= 32'd0;
            err_t2    <= 32'd0;
            err_t3    <= 32'd0;
            err_t4    <= 32'd0;
            run_num   <= 8'd0;
            salt      <= 32'h1234_5678;
            req_valid <= 1'b0;
            req_we    <= 1'b0;
            req_addr  <= {ADDR_W{1'b0}};
            req_wdata <= 128'd0;
            req_wstrb <= 16'hFFFF;
            chk_vld   <= 1'b0;
            chk_vld2  <= 1'b0;
            chk_got   <= 128'd0;
            chk_exp   <= 128'd0;
            chk_st    <= 4'd0;
            chk_st2   <= 4'd0;
            chk_mis   <= 4'd0;
            u_valid   <= 1'b0;
            u_data    <= 8'd0;
            p_step    <= 7'd0;
            p_hex     <= 32'd0;
            p_nib     <= 4'd0;
            p_in_hex  <= 1'b0;
            hb        <= 26'd0;
        end else begin
            hb      <= hb + 26'd1;
            u_valid <= 1'b0;

            // 2-stage pipelined read-data verifier
            chk_vld <= rd_valid;
            chk_got <= rd_data;
            chk_exp <= cur_exp_data;
            chk_st  <= st;
            if (rd_valid) rx_idx <= rx_idx + {{ADDR_W{1'b0}}, 1'b1};

            chk_vld2   <= chk_vld;
            chk_st2    <= chk_st;
            chk_mis[0] <= (chk_got[ 31:  0] != chk_exp[ 31:  0]);
            chk_mis[1] <= (chk_got[ 63: 32] != chk_exp[ 63: 32]);
            chk_mis[2] <= (chk_got[ 95: 64] != chk_exp[ 95: 64]);
            chk_mis[3] <= (chk_got[127: 96] != chk_exp[127: 96]);

            if (chk_vld2 && (|chk_mis)) begin
                case (chk_st2)
                    ST_T1_RD: err_t1 <= err_t1 + 32'd1;
                    ST_T2_RD: err_t2 <= err_t2 + 32'd1;
                    ST_T3_RD: err_t3 <= err_t3 + 32'd1;
                    ST_T4_RD: err_t4 <= err_t4 + 32'd1;
                    default: ;
                endcase
            end

            case (st)
                ST_WAIT_INIT: begin
                    req_valid <= 1'b0;
                    if (init_done) begin
                        tx_idx    <= {(ADDR_W+1){1'b0}};
                        rx_idx    <= {(ADDR_W+1){1'b0}};
                        cyc_timer <= 32'd0;
                        err_t1    <= 32'd0;
                        err_t2    <= 32'd0;
                        err_t3    <= 32'd0;
                        err_t4    <= 32'd0;
                        req_valid <= 1'b1;
                        req_we    <= 1'b1;
                        req_addr  <= {ADDR_W{1'b0}};
                        req_wdata <= make_pat({ADDR_W{1'b0}}, salt);
                        req_wstrb <= 16'hFFFF;
                        st        <= ST_T1_WR;
                    end
                end

                ST_T1_WR: begin
                    cyc_timer <= cyc_timer + 32'd1;
                    if (req_valid && req_ready) begin
                        if (tx_idx == T1_LAST) begin
                            req_valid <= 1'b1;
                            req_we    <= 1'b0;
                            req_addr  <= {ADDR_W{1'b0}};
                            t1_wr_cyc <= cyc_timer + 32'd1;
                            cyc_timer <= 32'd0;
                            tx_idx    <= {(ADDR_W+1){1'b0}};
                            rx_idx    <= {(ADDR_W+1){1'b0}};
                            st        <= ST_T1_RD;
                        end else begin
                            tx_idx    <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr  <= tx_idx[ADDR_W-1:0] + {{(ADDR_W-1){1'b0}}, 1'b1};
                            req_wdata <= make_pat(tx_idx[ADDR_W-1:0] + {{(ADDR_W-1){1'b0}}, 1'b1}, salt);
                        end
                    end
                end

                ST_T1_RD: begin
                    cyc_timer <= cyc_timer + 32'd1;
                    if (req_valid && req_ready) begin
                        if (tx_idx == T1_LAST) begin
                            req_valid <= 1'b0;
                        end else begin
                            tx_idx   <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr <= tx_idx[ADDR_W-1:0] + {{(ADDR_W-1){1'b0}}, 1'b1};
                        end
                    end
                    if (!req_valid && (rx_idx == T1_COUNT) && !chk_vld && !chk_vld2) begin
                        t1_rd_cyc <= cyc_timer;
                        cyc_timer <= 32'd0;
                        tx_idx    <= {(ADDR_W+1){1'b0}};
                        rx_idx    <= {(ADDR_W+1){1'b0}};
                        req_valid <= 1'b1;
                        req_we    <= 1'b1;
                        req_addr  <= rand_bank_addr(16'd0);
                        req_wdata <= make_pat(rand_bank_addr(16'd0), salt ^ 32'h2222_2222);
                        req_wstrb <= 16'hFFFF;
                        st        <= ST_T2_WR;
                    end
                end

                ST_T2_WR: begin
                    cyc_timer <= cyc_timer + 32'd1;
                    if (req_valid && req_ready) begin
                        if (tx_idx[15:0] == 16'hFFFF) begin
                            req_valid <= 1'b1;
                            req_we    <= 1'b0;
                            req_addr  <= rand_bank_addr(16'd0);
                            tx_idx    <= {(ADDR_W+1){1'b0}};
                            rx_idx    <= {(ADDR_W+1){1'b0}};
                            st        <= ST_T2_RD;
                        end else begin
                            tx_idx    <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr  <= rand_bank_addr(tx_idx[15:0] + 16'd1);
                            req_wdata <= make_pat(rand_bank_addr(tx_idx[15:0] + 16'd1), salt ^ 32'h2222_2222);
                        end
                    end
                end

                ST_T2_RD: begin
                    cyc_timer <= cyc_timer + 32'd1;
                    if (req_valid && req_ready) begin
                        if (tx_idx[15:0] == 16'hFFFF) begin
                            req_valid <= 1'b0;
                        end else begin
                            tx_idx   <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr <= rand_bank_addr(tx_idx[15:0] + 16'd1);
                        end
                    end
                    if (!req_valid && (rx_idx == {{(ADDR_W-16){1'b0}}, 17'h10000}) && !chk_vld && !chk_vld2) begin
                        t2_cyc    <= cyc_timer;
                        tx_idx    <= {(ADDR_W+1){1'b0}};
                        rx_idx    <= {(ADDR_W+1){1'b0}};
                        req_valid <= 1'b1;
                        req_we    <= 1'b1;
                        req_addr  <= {ADDR_W{1'b0}};
                        req_wdata <= make_pat({ADDR_W{1'b0}}, salt ^ 32'h3333_0000);
                        req_wstrb <= 16'hFFFF;
                        st        <= ST_T3_WR1;
                    end
                end

                ST_T3_WR1: begin
                    if (req_valid && req_ready) begin
                        if (tx_idx[15:0] == 16'hFFFF) begin
                            tx_idx    <= {(ADDR_W+1){1'b0}};
                            req_addr  <= {ADDR_W{1'b0}};
                            req_wdata <= make_pat({ADDR_W{1'b0}}, salt ^ 32'h3333_FFFF);
                            req_wstrb <= make_mask(16'd0);
                            st        <= ST_T3_WR2;
                        end else begin
                            tx_idx    <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr  <= t3_tx_nxt;
                            req_wdata <= make_pat(t3_tx_nxt, salt ^ 32'h3333_0000);
                        end
                    end
                end

                ST_T3_WR2: begin
                    if (req_valid && req_ready) begin
                        if (tx_idx[15:0] == 16'hFFFF) begin
                            tx_idx    <= {(ADDR_W+1){1'b0}};
                            rx_idx    <= {(ADDR_W+1){1'b0}};
                            req_we    <= 1'b0;
                            req_addr  <= {ADDR_W{1'b0}};
                            req_wstrb <= 16'hFFFF;
                            st        <= ST_T3_RD;
                        end else begin
                            tx_idx    <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr  <= t3_tx_nxt;
                            req_wdata <= make_pat(t3_tx_nxt, salt ^ 32'h3333_FFFF);
                            req_wstrb <= make_mask(tx_idx[15:0] + 16'd1);
                        end
                    end
                end

                ST_T3_RD: begin
                    if (req_valid && req_ready) begin
                        if (tx_idx[15:0] == 16'hFFFF) req_valid <= 1'b0;
                        else begin
                            tx_idx   <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr <= t3_tx_nxt;
                        end
                    end
                    if (!req_valid && (rx_idx == {{(ADDR_W-16){1'b0}}, 17'h10000}) && !chk_vld && !chk_vld2) begin
                        tx_idx    <= {(ADDR_W+1){1'b0}};
                        rx_idx    <= {(ADDR_W+1){1'b0}};
                        req_valid <= 1'b1;
                        req_we    <= 1'b1;
                        req_addr  <= t4_addr(12'd0);
                        req_wdata <= make_pat(t4_addr(12'd0), salt ^ 32'h4444_4444);
                        req_wstrb <= 16'hFFFF;
                        st        <= ST_T4_WR;
                    end
                end

                ST_T4_WR: begin
                    if (req_valid && req_ready) begin
                        if (tx_idx[11:0] == 12'd4095) begin
                            req_valid <= 1'b0;
                            cyc_timer <= 32'd0;
                            st        <= ST_T4_WAIT;
                        end else begin
                            tx_idx    <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr  <= t4_addr(next_t4_idx);
                            req_wdata <= make_pat(t4_addr(next_t4_idx), salt ^ 32'h4444_4444);
                        end
                    end
                end

                ST_T4_WAIT: begin
                    if (cyc_timer == WAIT_200MS[31:0]) begin
                        tx_idx    <= {(ADDR_W+1){1'b0}};
                        rx_idx    <= {(ADDR_W+1){1'b0}};
                        req_valid <= 1'b1;
                        req_we    <= 1'b0;
                        req_addr  <= t4_addr(12'd0);
                        st        <= ST_T4_RD;
                    end else begin
                        cyc_timer <= cyc_timer + 32'd1;
                    end
                end

                ST_T4_RD: begin
                    if (req_valid && req_ready) begin
                        if (tx_idx[11:0] == 12'd4095) req_valid <= 1'b0;
                        else begin
                            tx_idx   <= tx_idx + {{ADDR_W{1'b0}}, 1'b1};
                            req_addr <= t4_addr(next_t4_idx);
                        end
                    end
                    if (!req_valid && (rx_idx == {{(ADDR_W-12){1'b0}}, 13'd4096}) && !chk_vld && !chk_vld2) begin
                        p_step   <= 7'd0;
                        p_in_hex <= 1'b0;
                        run_num  <= run_num + 8'd1;
                        st       <= ST_PRINT;
                    end
                end

                ST_PRINT: begin
                    if (u_ready && !u_valid) begin
                        if (p_in_hex) begin
                            u_data  <= hex_ch(p_hex[31:28]);
                            u_valid <= 1'b1;
                            p_hex   <= {p_hex[27:0], 4'd0};
                            if (p_nib == 4'd1) p_in_hex <= 1'b0;
                            else               p_nib    <= p_nib - 4'd1;
                        end else begin
                            p_step <= p_step + 7'd1;
                            case (p_step)
                                7'd0:  begin u_data <= 8'h0D; u_valid <= 1'b1; end
                                7'd1:  begin u_data <= 8'h0A; u_valid <= 1'b1; end
                                7'd2:  begin u_data <= "Q";   u_valid <= 1'b1; end
                                7'd3:  begin u_data <= "D";   u_valid <= 1'b1; end
                                7'd4:  begin u_data <= "3";   u_valid <= 1'b1; end
                                7'd5:  begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd6:  begin u_data <= "L";   u_valid <= 1'b1; end
                                7'd7:  begin u_data <= "A";   u_valid <= 1'b1; end
                                7'd8:  begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd9:  begin u_data <= LOOKAHEAD ? "1" : "0"; u_valid <= 1'b1; end
                                7'd10: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd11: begin u_data <= "#";   u_valid <= 1'b1; end
                                7'd12: begin p_hex <= {run_num, 24'd0}; p_nib <= 4'd2; p_in_hex <= 1'b1; end
                                7'd13: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd14: begin u_data <= "C";   u_valid <= 1'b1; end
                                7'd15: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd16: begin p_hex <= calib_info; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd17: begin u_data <= 8'h0D; u_valid <= 1'b1; end
                                7'd18: begin u_data <= 8'h0A; u_valid <= 1'b1; end
                                7'd19: begin u_data <= "T";   u_valid <= 1'b1; end
                                7'd20: begin u_data <= "1";   u_valid <= 1'b1; end
                                7'd21: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd22: begin u_data <= "W";   u_valid <= 1'b1; end
                                7'd23: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd24: begin p_hex <= t1_wr_cyc; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd25: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd26: begin u_data <= "R";   u_valid <= 1'b1; end
                                7'd27: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd28: begin p_hex <= t1_rd_cyc; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd29: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd30: begin u_data <= "E";   u_valid <= 1'b1; end
                                7'd31: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd32: begin p_hex <= err_t1; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd33: begin u_data <= 8'h0D; u_valid <= 1'b1; end
                                7'd34: begin u_data <= 8'h0A; u_valid <= 1'b1; end
                                7'd35: begin u_data <= "T";   u_valid <= 1'b1; end
                                7'd36: begin u_data <= "2";   u_valid <= 1'b1; end
                                7'd37: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd38: begin p_hex <= t2_cyc; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd39: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd40: begin u_data <= "E";   u_valid <= 1'b1; end
                                7'd41: begin u_data <= "2";   u_valid <= 1'b1; end
                                7'd42: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd43: begin p_hex <= err_t2; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd44: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd45: begin u_data <= "E";   u_valid <= 1'b1; end
                                7'd46: begin u_data <= "3";   u_valid <= 1'b1; end
                                7'd47: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd48: begin p_hex <= err_t3; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd49: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd50: begin u_data <= "E";   u_valid <= 1'b1; end
                                7'd51: begin u_data <= "4";   u_valid <= 1'b1; end
                                7'd52: begin u_data <= "=";   u_valid <= 1'b1; end
                                7'd53: begin p_hex <= err_t4; p_nib <= 4'd8; p_in_hex <= 1'b1; end
                                7'd54: begin u_data <= " ";   u_valid <= 1'b1; end
                                7'd55: begin u_data <= all_pass ? "P" : "F"; u_valid <= 1'b1; end
                                7'd56: begin u_data <= 8'h0D; u_valid <= 1'b1; end
                                7'd57: begin u_data <= 8'h0A; u_valid <= 1'b1; end
                                default: begin
                                    cyc_timer <= 32'd0;
                                    salt      <= salt + 32'h9E37_79B9;
                                    st        <= ST_PAUSE;
                                end
                            endcase
                        end
                    end
                end

                ST_PAUSE: begin
                    if (cyc_timer == PAUSE_CYC[31:0]) begin
                        st <= ST_WAIT_INIT;
                    end else begin
                        cyc_timer <= cyc_timer + 32'd1;
                    end
                end

                default: st <= ST_WAIT_INIT;
            endcase
        end
    end

    assign leds = ~{st, hb[25], ~calib_err, all_pass, init_done};
endmodule
