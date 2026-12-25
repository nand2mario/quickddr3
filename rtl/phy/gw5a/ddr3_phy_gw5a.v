// =============================================================================
// GW5A (Arora V) DDR3 Physical Layer — Option 1b Dual-HCLK Architecture
// =============================================================================
// Proven on real Tang Console 60K (GW5AT-60B) and 138K (GW5AST-138B) silicon:
//   - TX: Dual-HCLK OSER8 (clk_x4 0° for CK/CMD/DQS; clk_x4_90 +90° lag for DQ/DM)
//   - RX: IOBUF -> dynamic IODELAY (8-bit DLYSTEP + 2-cycle VALUE pipeline) ->
//         IDES8 with hardware CALIB bitslip (0 fabric LUTs, 24 FFs total!)
//   - Zero DDRDLL, zero DQS primitive, zero DHCE, zero pll_stop / mDRP.
// =============================================================================

`timescale 1ns/1ps

module ddr3_phy_gw5a #(
    parameter ROW_BITS = 15,
    parameter BA_BITS  = 3,
    parameter LANES    = 2
)(
    // Clocks & Resets
    input  wire                  clk_x4,          // 0° HCLK (CK / CMD / DQS TX, DQ RX)
    input  wire                  clk_x4_90,       // +90° lag HCLK (DQ / DM TX)
    input  wire                  clk_x1,          // 1:4 controller clock (from CLKDIV)
    input  wire                  phy_rst,         // IOLOGIC async reset (released with RESET_O=1)
    input  wire                  sys_rst,         // clk_x1 synchronous reset for fabric regs

    // 4-slot SDR Command Bus (clk_x1 domain; slot 0 = earliest DDR3 cycle)
    input  wire                  cmd_reset_n,
    input  wire [3:0]            cmd_cke,
    input  wire [3:0]            cmd_cs_n,
    input  wire [3:0]            cmd_ras_n,
    input  wire [3:0]            cmd_cas_n,
    input  wire [3:0]            cmd_we_n,
    input  wire [3:0]            cmd_odt,
    input  wire [BA_BITS*4-1:0]  cmd_ba,
    input  wire [ROW_BITS*4-1:0] cmd_addr,

    // Write Data & Strobe Bus (clk_x1 domain)
    // Beat b (0..7) at wr_dq[b*LANES*8 +: LANES*8], wr_dm[b*LANES +: LANES]
    input  wire [LANES*64-1:0]   wr_dq,
    input  wire [LANES*8-1:0]    wr_dm,           // active-HIGH mask (1 = suppress byte)
    input  wire [3:0]            wr_dq_oen,       // active-LOW per DDR pair (TX0..TX3)
    input  wire [7:0]            wr_dqs_pat,      // LSB-first D0..D7
    input  wire [3:0]            wr_dqs_oen,      // active-LOW per DDR pair (TX0..TX3)

    // Per-lane RX Calibration Controls (clk_x1 domain)
    input  wire [LANES*8-1:0]    idly_dq_step,
    input  wire [LANES-1:0]      idly_dq_ld,
    input  wire [LANES-1:0]      rx_calib_pulse,  // 1-cycle pulse to IDES8.CALIB

    // Read Data Output (clk_x1 domain, direct from IDES8 PCLK output)
    output wire [LANES*64-1:0]   rd_dq,

    // Physical DDR3 Pins
    output wire                  ddr_ck_p,
    output wire                  ddr_ck_n,
    output wire                  ddr_reset_n,
    output wire                  ddr_cke,
    output wire                  ddr_cs_n,
    output wire                  ddr_ras_n,
    output wire                  ddr_cas_n,
    output wire                  ddr_we_n,
    output wire                  ddr_odt,
    output wire [BA_BITS-1:0]    ddr_ba,
    output wire [ROW_BITS-1:0]   ddr_addr,
    output wire [LANES-1:0]      ddr_dm,
    inout  wire [LANES*8-1:0]    ddr_dq,
    inout  wire [LANES-1:0]      ddr_dqs_p,
    inout  wire [LANES-1:0]      ddr_dqs_n
);
    localparam DQ_W = LANES * 8;

    // -------------------------------------------------------------------------
    // 1. Per-lane IODELAY dynamic loader (DLYSTEP + 2-cycle delayed VALUE pulse)
    //    Ensures DLYSTEP is completely stable for 2 full clk_x1 cycles BEFORE
    //    VALUE rises (matching Gowin silicon timing on GW5AST-138B & GW5AT-60B).
    // -------------------------------------------------------------------------
    (* syn_preserve = 1 *) reg [7:0]       dq_step_r [0:LANES-1];
    (* syn_preserve = 1 *) reg [LANES-1:0] dq_val_d1;
    (* syn_preserve = 1 *) reg [LANES-1:0] dq_val_d2;
    (* syn_preserve = 1 *) reg [LANES-1:0] dq_val_r;
    (* syn_preserve = 1 *) reg [LANES-1:0] dq_calib_r;

    integer l;
    always @(posedge clk_x1) begin
        if (sys_rst) begin
            for (l = 0; l < LANES; l = l + 1)
                dq_step_r[l] <= 8'd0;
            dq_val_d1  <= {LANES{1'b0}};
            dq_val_d2  <= {LANES{1'b0}};
            dq_val_r   <= {LANES{1'b0}};
            dq_calib_r <= {LANES{1'b0}};
        end else begin
            for (l = 0; l < LANES; l = l + 1) begin
                if (idly_dq_ld[l])
                    dq_step_r[l] <= idly_dq_step[l*8 +: 8];
            end
            dq_val_d1  <= idly_dq_ld;
            dq_val_d2  <= dq_val_d1;
            dq_val_r   <= dq_val_d2;
            dq_calib_r <= rx_calib_pulse;
        end
    end

    // -------------------------------------------------------------------------
    // 2. CK / CK# (180° inverted via 0,1,0,1,0,1,0,1 on clk_x4) & RESET#
    // -------------------------------------------------------------------------
    wire ck_oser;
    OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_ck_oser (
        .Q0(ck_oser), .Q1(),
        .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
        .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
        .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
        .PCLK(clk_x1), .FCLK(clk_x4), .RESET(phy_rst)
    );
    ELVDS_OBUF u_ck_obuf  (.O(ddr_ck_p), .OB(ddr_ck_n), .I(ck_oser));
    OBUF       u_rst_obuf (.O(ddr_reset_n), .I(cmd_reset_n));

    // -------------------------------------------------------------------------
    // 3. Command & Address (4 SDR slots duplicated to DDR pairs on clk_x4)
    // -------------------------------------------------------------------------
    localparam CMD_W = 6 + BA_BITS + ROW_BITS;
    wire [CMD_W-1:0] cmd_s0 = {cmd_cke[0], cmd_cs_n[0], cmd_ras_n[0], cmd_cas_n[0], cmd_we_n[0], cmd_odt[0],
                               cmd_ba[0*BA_BITS +: BA_BITS], cmd_addr[0*ROW_BITS +: ROW_BITS]};
    wire [CMD_W-1:0] cmd_s1 = {cmd_cke[1], cmd_cs_n[1], cmd_ras_n[1], cmd_cas_n[1], cmd_we_n[1], cmd_odt[1],
                               cmd_ba[1*BA_BITS +: BA_BITS], cmd_addr[1*ROW_BITS +: ROW_BITS]};
    wire [CMD_W-1:0] cmd_s2 = {cmd_cke[2], cmd_cs_n[2], cmd_ras_n[2], cmd_cas_n[2], cmd_we_n[2], cmd_odt[2],
                               cmd_ba[2*BA_BITS +: BA_BITS], cmd_addr[2*ROW_BITS +: ROW_BITS]};
    wire [CMD_W-1:0] cmd_s3 = {cmd_cke[3], cmd_cs_n[3], cmd_ras_n[3], cmd_cas_n[3], cmd_we_n[3], cmd_odt[3],
                               cmd_ba[3*BA_BITS +: BA_BITS], cmd_addr[3*ROW_BITS +: ROW_BITS]};
    wire [CMD_W-1:0] cmd_out;

    genvar c;
    generate
        for (c = 0; c < CMD_W; c = c + 1) begin : g_cmd
            wire q0_c;
            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_cmd_oser (
                .Q0(q0_c), .Q1(),
                .D0(cmd_s0[c]), .D1(cmd_s0[c]),
                .D2(cmd_s1[c]), .D3(cmd_s1[c]),
                .D4(cmd_s2[c]), .D5(cmd_s2[c]),
                .D6(cmd_s3[c]), .D7(cmd_s3[c]),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .PCLK(clk_x1), .FCLK(clk_x4), .RESET(phy_rst)
            );
            OBUF u_cmd_obuf (.O(cmd_out[c]), .I(q0_c));
        end
    endgenerate
    assign {ddr_cke, ddr_cs_n, ddr_ras_n, ddr_cas_n, ddr_we_n, ddr_odt, ddr_ba, ddr_addr} = cmd_out;

    // -------------------------------------------------------------------------
    // 4. DM TX (OSER8 on clk_x4_90 -> OBUF)
    // -------------------------------------------------------------------------
    genvar m;
    generate
        for (m = 0; m < LANES; m = m + 1) begin : g_dm
            wire dm_q0;
            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dm_oser (
                .Q0(dm_q0), .Q1(),
                .D0(wr_dm[0*LANES + m]), .D1(wr_dm[1*LANES + m]),
                .D2(wr_dm[2*LANES + m]), .D3(wr_dm[3*LANES + m]),
                .D4(wr_dm[4*LANES + m]), .D5(wr_dm[5*LANES + m]),
                .D6(wr_dm[6*LANES + m]), .D7(wr_dm[7*LANES + m]),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .PCLK(clk_x1), .FCLK(clk_x4_90), .RESET(phy_rst)
            );
            OBUF u_dm_obuf (.O(ddr_dm[m]), .I(dm_q0));
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 5. DQ[DQ_W-1:0]: OSER8(clk_x4_90) TX + IOBUF + dynamic IODELAY + IDES8.CALIB
    // -------------------------------------------------------------------------
    genvar i, bt;
    generate
        for (i = 0; i < DQ_W; i = i + 1) begin : g_dq
            localparam LANE = i / 8;
            wire       dq_tx, dq_oen, dq_rx_raw, dq_idly_o;
            wire [7:0] dq_raw_q;

            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dq_oser (
                .Q0(dq_tx), .Q1(dq_oen),
                .D0(wr_dq[0*DQ_W + i]), .D1(wr_dq[1*DQ_W + i]),
                .D2(wr_dq[2*DQ_W + i]), .D3(wr_dq[3*DQ_W + i]),
                .D4(wr_dq[4*DQ_W + i]), .D5(wr_dq[5*DQ_W + i]),
                .D6(wr_dq[6*DQ_W + i]), .D7(wr_dq[7*DQ_W + i]),
                .TX0(wr_dq_oen[0]), .TX1(wr_dq_oen[1]), .TX2(wr_dq_oen[2]), .TX3(wr_dq_oen[3]),
                .PCLK(clk_x1), .FCLK(clk_x4_90), .RESET(phy_rst)
            );
            IOBUF u_dq_iobuf (.O(dq_rx_raw), .IO(ddr_dq[i]), .I(dq_tx), .OEN(dq_oen));
            IODELAY #(.C_STATIC_DLY(0), .DYN_DLY_EN("TRUE"), .ADAPT_EN("FALSE")) u_dq_idly (
                .DO(dq_idly_o), .DF(), .DI(dq_rx_raw),
                .SDTAP(1'b0), .DLYSTEP(dq_step_r[LANE]), .VALUE(dq_val_r[LANE])
            );
            IDES8 u_dq_ides (
                .Q0(dq_raw_q[0]), .Q1(dq_raw_q[1]), .Q2(dq_raw_q[2]), .Q3(dq_raw_q[3]),
                .Q4(dq_raw_q[4]), .Q5(dq_raw_q[5]), .Q6(dq_raw_q[6]), .Q7(dq_raw_q[7]),
                .D(dq_idly_o),
                .CALIB(dq_calib_r[LANE]),
                .PCLK(clk_x1), .FCLK(clk_x4), .RESET(phy_rst)
            );
            for (bt = 0; bt < 8; bt = bt + 1) begin : g_pack
                assign rd_dq[bt*DQ_W + i] = dq_raw_q[bt];
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 6. DQS[LANES-1:0]: OSER8(clk_x4) TX + ELVDS_IOBUF
    // -------------------------------------------------------------------------
    genvar s;
    generate
        for (s = 0; s < LANES; s = s + 1) begin : g_dqs
            wire dqs_tx, dqs_oen;

            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dqs_oser (
                .Q0(dqs_tx), .Q1(dqs_oen),
                .D0(wr_dqs_pat[0]), .D1(wr_dqs_pat[1]), .D2(wr_dqs_pat[2]), .D3(wr_dqs_pat[3]),
                .D4(wr_dqs_pat[4]), .D5(wr_dqs_pat[5]), .D6(wr_dqs_pat[6]), .D7(wr_dqs_pat[7]),
                .TX0(wr_dqs_oen[0]), .TX1(wr_dqs_oen[1]), .TX2(wr_dqs_oen[2]), .TX3(wr_dqs_oen[3]),
                .PCLK(clk_x1), .FCLK(clk_x4), .RESET(phy_rst)
            );
            ELVDS_IOBUF u_dqs_iobuf (
                .O(), .IO(ddr_dqs_p[s]), .IOB(ddr_dqs_n[s]),
                .I(dqs_tx), .OEN(dqs_oen)
            );
        end
    endgenerate
endmodule
