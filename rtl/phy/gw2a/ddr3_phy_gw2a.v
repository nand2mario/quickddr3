// =============================================================================
// GW2A (Arora) DDR3 Physical Layer — Option 1b Dual-HCLK Architecture
// =============================================================================
// Drop-in peer to ddr3_phy_gw5a.v behind the exact same core/calib PHY contract:
//   - TX: Dual-HCLK OSER8 (clk_x4 0° on HCLK0 for CK/CMD/DQS;
//                          clk_x4_90 +90° lag on HCLK1 for DQ/DM)
//   - RX: IOBUF -> dynamic GW2A IODELAY (0..127 taps, ~22.5 ps/tap, lock-step
//         per lane via gw2a_idly_ctrl) -> IDES8 (FCLK=clk_x4_90 to satisfy
//         GW2A CK0012 shared-IOBUF FCLK rule) with hardware CALIB bitslip
//   - Zero DQS primitive, zero DLL, zero OSER8_MEM, zero IDES8_MEM!
//   - Always uses plain IODELAY (never IODELAYA, which gates VALUE on DO edges).
// =============================================================================

`timescale 1ns/1ps

// Translates parallel (ld, target_tap[6:0]) into lock-step GW2A IODELAY pulses:
//   1. Pull SDTAP=0 for 1 cycle -> resets all 8 IODELAY cells in lane to tap 0
//   2. Raise SDTAP=1, SETN=0 and emit `target_tap` falling edges (1->0) on VALUE
// Guarantees 0 bit-to-bit drift across all 8 DQ pins in the byte lane.
module gw2a_idly_ctrl (
    input  wire       clk,
    input  wire       rst,
    input  wire       ld,
    input  wire [6:0] target_tap,
    (* syn_preserve = 1 *) output reg sdtap,
    (* syn_preserve = 1 *) output reg setn,
    (* syn_preserve = 1 *) output reg value
);
    localparam [1:0]
        S_IDLE = 2'd0,
        S_CLR  = 2'd1,
        S_HIGH = 2'd2,
        S_LOW  = 2'd3;

    reg [1:0] st;
    reg [6:0] rem;

    always @(posedge clk) begin
        if (rst) begin
            st    <= S_IDLE;
            rem   <= 7'd0;
            sdtap <= 1'b0;
            setn  <= 1'b0;
            value <= 1'b0;
        end else begin
            setn <= 1'b0;
            if (ld) begin
                rem   <= target_tap;
                sdtap <= 1'b0;
                value <= 1'b0;
                st    <= S_CLR;
            end else begin
                case (st)
                    S_CLR: begin
                        sdtap <= 1'b1;
                        value <= 1'b0;
                        if (rem == 7'd0) st <= S_IDLE;
                        else             st <= S_HIGH;
                    end
                    S_HIGH: begin
                        sdtap <= 1'b1;
                        value <= 1'b1;
                        st    <= S_LOW;
                    end
                    S_LOW: begin
                        sdtap <= 1'b1;
                        value <= 1'b0; // 1 -> 0 falling edge increments IODELAY by +1
                        if (rem == 7'd1) begin
                            rem <= 7'd0;
                            st  <= S_IDLE;
                        end else begin
                            rem <= rem - 7'd1;
                            st  <= S_HIGH;
                        end
                    end
                    default: begin
                        sdtap <= 1'b1;
                        value <= 1'b0;
                    end
                endcase
            end
        end
    end
endmodule

module ddr3_phy_gw2a #(
    parameter ROW_BITS = 13,
    parameter BA_BITS  = 3,
    parameter LANES    = 2
)(
    // Clocks & Resets
    input  wire                  clk_x4,          // 0° HCLK (CK / CMD / DQS TX)
    input  wire                  clk_x4_90,       // +90° lag HCLK (DQ TX+RX, DM TX)
    input  wire                  clk_x1,          // 1:4 controller clock (from CLKDIV)
    input  wire                  phy_rst,         // IOLOGIC async reset (released with DHCEN stopped)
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
    input  wire [LANES*64-1:0]   wr_dq,
    input  wire [LANES*8-1:0]    wr_dm,           // active-HIGH mask (1 = suppress byte)
    input  wire [3:0]            wr_dq_oen,       // active-LOW per DDR pair (TX0..TX3)
    input  wire [7:0]            wr_dqs_pat,      // LSB-first D0..D7
    input  wire [3:0]            wr_dqs_oen,      // active-LOW per DDR pair (TX0..TX3)

    // Per-lane RX Calibration Controls (clk_x1 domain)
    input  wire [LANES*8-1:0]    idly_dq_step,    // bits [6:0] used (0..127 taps)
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
    // 1. Per-lane GW2A IODELAY serial step controllers (lock-step 0..127 taps)
    // -------------------------------------------------------------------------
    wire [LANES-1:0] lane_sdtap;
    wire [LANES-1:0] lane_setn;
    wire [LANES-1:0] lane_value;
    (* syn_preserve = 1 *) reg [LANES-1:0] dq_calib_r;

    always @(posedge clk_x1) begin
        if (sys_rst) dq_calib_r <= {LANES{1'b0}};
        else         dq_calib_r <= rx_calib_pulse;
    end

    genvar gi;
    generate
        for (gi = 0; gi < LANES; gi = gi + 1) begin : g_idly_ctrl
            gw2a_idly_ctrl u_idly_ctrl (
                .clk        (clk_x1),
                .rst        (sys_rst),
                .ld         (idly_dq_ld[gi]),
                .target_tap (idly_dq_step[gi*8 +: 7]),
                .sdtap      (lane_sdtap[gi]),
                .setn       (lane_setn[gi]),
                .value      (lane_value[gi])
            );
        end
    endgenerate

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
    // 4. DQS[LANES-1:0] (TX on clk_x4 0° -> edge-aligned with CK, 90° after DQ)
    // -------------------------------------------------------------------------
    genvar ld;
    generate
        for (ld = 0; ld < LANES; ld = ld + 1) begin : g_dqs
            wire dqs_o, dqs_oen;
            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dqs_oser (
                .Q0(dqs_o), .Q1(dqs_oen),
                .D0(wr_dqs_pat[0]), .D1(wr_dqs_pat[1]),
                .D2(wr_dqs_pat[2]), .D3(wr_dqs_pat[3]),
                .D4(wr_dqs_pat[4]), .D5(wr_dqs_pat[5]),
                .D6(wr_dqs_pat[6]), .D7(wr_dqs_pat[7]),
                .TX0(wr_dqs_oen[0]), .TX1(wr_dqs_oen[1]),
                .TX2(wr_dqs_oen[2]), .TX3(wr_dqs_oen[3]),
                .PCLK(clk_x1), .FCLK(clk_x4), .RESET(phy_rst)
            );
            ELVDS_IOBUF u_dqs_iobuf (
                .O(), .IO(ddr_dqs_p[ld]), .IOB(ddr_dqs_n[ld]),
                .I(dqs_o), .OEN(dqs_oen)
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 5. DM[LANES-1:0] (TX on clk_x4_90 +90° lag -> center-aligned with DQS)
    // -------------------------------------------------------------------------
    genvar lm;
    generate
        for (lm = 0; lm < LANES; lm = lm + 1) begin : g_dm
            wire dm_o;
            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dm_oser (
                .Q0(dm_o), .Q1(),
                .D0(wr_dm[0*LANES + lm]), .D1(wr_dm[1*LANES + lm]),
                .D2(wr_dm[2*LANES + lm]), .D3(wr_dm[3*LANES + lm]),
                .D4(wr_dm[4*LANES + lm]), .D5(wr_dm[5*LANES + lm]),
                .D6(wr_dm[6*LANES + lm]), .D7(wr_dm[7*LANES + lm]),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .PCLK(clk_x1), .FCLK(clk_x4_90), .RESET(phy_rst)
            );
            OBUF u_dm_obuf (.O(ddr_dm[lm]), .I(dm_o));
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 6. DQ[DQ_W-1:0]: TX OSER8(clk_x4_90) + RX IODELAY -> IDES8(clk_x4_90).CALIB
    //    (Both OSER8 and IDES8 share FCLK=clk_x4_90 to satisfy GW2A CK0012!)
    // -------------------------------------------------------------------------
    genvar d, bt;
    generate
        for (d = 0; d < DQ_W; d = d + 1) begin : g_dq
            localparam integer LANE_ID = d / 8;
            wire       dq_o, dq_oen, dq_i, dq_i_dly;
            wire [7:0] dq_raw;

            OSER8 #(.HWL("false"), .TXCLK_POL(1'b0)) u_dq_oser (
                .Q0(dq_o), .Q1(dq_oen),
                .D0(wr_dq[0*DQ_W + d]), .D1(wr_dq[1*DQ_W + d]),
                .D2(wr_dq[2*DQ_W + d]), .D3(wr_dq[3*DQ_W + d]),
                .D4(wr_dq[4*DQ_W + d]), .D5(wr_dq[5*DQ_W + d]),
                .D6(wr_dq[6*DQ_W + d]), .D7(wr_dq[7*DQ_W + d]),
                .TX0(wr_dq_oen[0]), .TX1(wr_dq_oen[1]),
                .TX2(wr_dq_oen[2]), .TX3(wr_dq_oen[3]),
                .PCLK(clk_x1), .FCLK(clk_x4_90), .RESET(phy_rst)
            );

            IOBUF u_dq_iobuf (
                .O(dq_i), .IO(ddr_dq[d]), .I(dq_o), .OEN(dq_oen)
            );

            // Plain GW2A IODELAY (0..127 taps, ~22.5 ps/tap, falling-edge VALUE step)
            IODELAY #(.C_STATIC_DLY(0)) u_dq_idly (
                .DO    (dq_i_dly),
                .DF    (),
                .DI    (dq_i),
                .SDTAP (lane_sdtap[LANE_ID]),
                .SETN  (lane_setn[LANE_ID]),
                .VALUE (lane_value[LANE_ID])
            );

            // Shares FCLK=clk_x4_90 with u_dq_oser on the same IOBUF (GW2A CK0012 rule)
            IDES8 u_dq_ides (
                .Q0(dq_raw[0]), .Q1(dq_raw[1]), .Q2(dq_raw[2]), .Q3(dq_raw[3]),
                .Q4(dq_raw[4]), .Q5(dq_raw[5]), .Q6(dq_raw[6]), .Q7(dq_raw[7]),
                .D(dq_i_dly),
                .CALIB(dq_calib_r[LANE_ID]),
                .PCLK(clk_x1), .FCLK(clk_x4_90), .RESET(phy_rst)
            );

            for (bt = 0; bt < 8; bt = bt + 1) begin : g_pack
                assign rd_dq[bt*DQ_W + d] = dq_raw[bt];
            end
        end
    endgenerate
endmodule
