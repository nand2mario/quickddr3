// =============================================================================
// GW5A (Arora V) Dual-HCLK DDR3 PLL + CLKDIV + RESET_O Sequencer
// =============================================================================
// Supports:
//   PLL_TYPE = "PLLA": GW5AT-60B (VCO 700-1400 MHz, PE is phase-advance on silicon!)
//   PLL_TYPE = "PLL" : GW5AST-138B (VCO 650-1300 MHz, uses gw5a_pll_init sweep)
//
// Frequency presets (FREQ_MODE):
//   0: 50 MHz -> 400 MHz CK / 100 MHz clk_x1 (DDR3-800)
//      - VCO=1200 MHz, MDIV=24, ODIV=3 (both 60K PLLA & 138K PLL)
//      - 60K (PLLA): CLKOUT1 PE=(2,2); 138K (PLL @ PLL_B[2]): CLKOUT1 PE=(0,6)
//   1: 27 MHz -> 297 MHz CK / 74.25 MHz clk_x1 (DDR3-594, 720p HDMI framebuffer!)
//      - VCO=891 MHz,  MDIV=33, ODIV=3, CLKOUT1 PE=(0,6) (both 60K & 138K)
//   2: 50 MHz -> 300 MHz CK / 75 MHz clk_x1 (DDR3-600)
//      - VCO=1200 MHz, MDIV=24, ODIV=4, CLKOUT1 PE=(3,0) (60K) / (1,0) (138K)
//
// Clean RESET_O dual-HCLK reset sequence (0 STA violations, 320 ns IOLOGIC margin):
//   1. POR wait -> release PLL RESET
//   2. Wait for PLL LOCK (VCO locked)
//   3. Assert RESET_O=1 & phy_rst=1 for 16 clkin cycles (stops clk_x4/clk_x4_90, resets IOLOGIC+CLKDIV)
//   4. Release phy_rst=0 while keeping RESET_O=1 for 16 clkin cycles (320+ ns recovery margin)
//   5. Release RESET_O=0 -> clk_x4, clk_x4_90, and clk_x1 start in exact phase lock!
//   6. Release clk_x1-synchronized sys_rst once LOCK==1 in RUN state.
// =============================================================================

`timescale 1ns/1ps

// =============================================================================
// Lightweight Open-Source PLL_INIT for GW5AST-138B (PLL DYN_ICP/DYN_LPF sweep)
// =============================================================================
module gw5a_pll_init #(
    parameter CLKIN_MHZ = 50,
    parameter MULTI_FAC = 16,
    parameter SIM_FAST  = 0
)(
    input  wire       init_clk,
    input  wire       rst,
    input  wire       pll_lock_in,
    output reg        pll_rst_out,
    output reg  [5:0] icpsel,
    output reg  [2:0] lpfres,
    output wire       lock_out
);
    localparam integer WAIT_CYC = SIM_FAST ? 16 : (CLKIN_MHZ * 2000); // 2 ms per step

    reg [17:0] wcnt;
    reg [3:0]  idx;
    reg [5:0]  lmask;
    reg [2:0]  st;
    reg        final_step;
    (* syn_srlstyle = "registers" *) reg [1:0] lk_sync;

    localparam [2:0] S_LOAD = 3'd0, S_RST = 3'd1, S_WAIT = 3'd2, S_SAMPLE = 3'd3, S_DONE = 3'd4;

    // 11-entry (lpfres, icpsel) table per UG306 MULTI_FAC range
    function [8:0] lut_cfg;
        input [3:0] a;
        begin
            if (MULTI_FAC > 34) begin
                case (a)
                    4'd0:  lut_cfg = {3'd4, 6'd0};
                    4'd1:  lut_cfg = {3'd4, 6'd1};
                    4'd2:  lut_cfg = {3'd5, 6'd1};
                    4'd3:  lut_cfg = {3'd5, 6'd3};
                    4'd4:  lut_cfg = {3'd5, 6'd7};
                    4'd5:  lut_cfg = {3'd6, 6'd5};
                    4'd7:  lut_cfg = {3'd4, 6'd2};
                    4'd8:  lut_cfg = {3'd5, 6'd2};
                    4'd9:  lut_cfg = {3'd5, 6'd4};
                    4'd10: lut_cfg = {3'd6, 6'd3};
                    default: lut_cfg = {3'd5, 6'd2};
                endcase
            end else if (MULTI_FAC > 16) begin
                case (a)
                    4'd0:  lut_cfg = {3'd4, 6'd0};
                    4'd1:  lut_cfg = {3'd4, 6'd0};
                    4'd2:  lut_cfg = {3'd5, 6'd0};
                    4'd3:  lut_cfg = {3'd5, 6'd1};
                    4'd4:  lut_cfg = {3'd5, 6'd3};
                    4'd5:  lut_cfg = {3'd6, 6'd2};
                    4'd7:  lut_cfg = {3'd4, 6'd1};
                    4'd8:  lut_cfg = {3'd5, 6'd1};
                    4'd9:  lut_cfg = {3'd5, 6'd2};
                    4'd10: lut_cfg = {3'd6, 6'd1};
                    default: lut_cfg = {3'd5, 6'd1};
                endcase
            end else begin
                case (a)
                    4'd0:  lut_cfg = {3'd4, 6'd0};
                    4'd1:  lut_cfg = {3'd4, 6'd0};
                    4'd2:  lut_cfg = {3'd5, 6'd0};
                    4'd3:  lut_cfg = {3'd5, 6'd0};
                    4'd4:  lut_cfg = {3'd5, 6'd1};
                    4'd5:  lut_cfg = {3'd6, 6'd1};
                    4'd7:  lut_cfg = {3'd4, 6'd0};
                    4'd8:  lut_cfg = {3'd5, 6'd0};
                    4'd9:  lut_cfg = {3'd5, 6'd1};
                    4'd10: lut_cfg = {3'd6, 6'd0};
                    default: lut_cfg = {3'd5, 6'd0};
                endcase
            end
        end
    endfunction

    function [3:0] pick_best;
        input [5:0] m;
        begin
            casex (m)
                6'b111_111: pick_best = 4'd8;
                6'b011_111: pick_best = 4'd8;
                6'b111_110: pick_best = 4'd8;
                6'b111_10x: pick_best = 4'd9;
                6'bx01_111: pick_best = 4'd7;
                6'b011_110: pick_best = 4'd8;
                6'bxx0_111: pick_best = 4'd1;
                6'bx01_110: pick_best = 4'd2;
                6'b011_10x: pick_best = 4'd3;
                6'b111_0xx: pick_best = 4'd4;
                6'bxxx_011: pick_best = 4'd1;
                6'bxx0_110: pick_best = 4'd7;
                6'bx01_100: pick_best = 4'd8;
                6'b011_000: pick_best = 4'd9;
                6'b110_000: pick_best = 4'd10;
                6'bxxx_x01: pick_best = 4'd0;
                6'bxxx_010: pick_best = 4'd1;
                6'bxx0_100: pick_best = 4'd2;
                6'bx01_000: pick_best = 4'd3;
                6'b010_000: pick_best = 4'd4;
                6'b100_000: pick_best = 4'd5;
                default:    pick_best = 4'd8;
            endcase
        end
    endfunction

    always @(posedge init_clk) begin
        if (rst) begin
            st          <= S_LOAD;
            idx         <= 4'd0;
            wcnt        <= 18'd0;
            lmask       <= 6'd0;
            final_step  <= 1'b0;
            pll_rst_out <= 1'b1;
            {lpfres, icpsel} <= lut_cfg(4'd0);
            lk_sync     <= 2'b00;
        end else begin
            lk_sync <= {lk_sync[0], pll_lock_in};
            case (st)
                S_LOAD: begin
                    {lpfres, icpsel} <= lut_cfg(idx);
                    pll_rst_out      <= 1'b1;
                    wcnt             <= 18'd0;
                    st               <= S_RST;
                end
                S_RST: begin
                    pll_rst_out <= 1'b1;
                    if (wcnt == 18'd15) begin
                        pll_rst_out <= 1'b0;
                        wcnt        <= 18'd0;
                        st          <= final_step ? S_DONE : S_WAIT;
                    end else begin
                        wcnt <= wcnt + 18'd1;
                    end
                end
                S_WAIT: begin
                    pll_rst_out <= 1'b0;
                    if (wcnt == WAIT_CYC[17:0]) begin
                        st <= S_SAMPLE;
                    end else begin
                        wcnt <= wcnt + 18'd1;
                    end
                end
                S_SAMPLE: begin
                    lmask[idx[2:0]] <= lk_sync[1];
                    if (idx == 4'd5) begin
                        idx        <= pick_best({lk_sync[1], lmask[4:0]});
                        final_step <= 1'b1;
                        st         <= S_LOAD;
                    end else begin
                        idx <= idx + 4'd1;
                        st  <= S_LOAD;
                    end
                end
                S_DONE: begin
                    pll_rst_out <= 1'b0;
                end
                default: st <= S_LOAD;
            endcase
        end
    end

    assign lock_out = (st == S_DONE) && lk_sync[1];
endmodule

module ddr3_pll_gw5a #(
    parameter PLL_TYPE  = "PLLA", // "PLLA" (GW5AT-60B) or "PLL" (GW5AST-138B)
    parameter FREQ_MODE = 0,      // 0: 50->400/100, 1: 27->297/74.25, 2: 50->300/75
    parameter SIM_FAST  = 0
)(
    input  wire clkin,       // 50 MHz (FREQ_MODE 0/2) or 27 MHz (FREQ_MODE 1)
    input  wire rst_n,       // active-low external reset
    output wire clk_x4,      // 0° HCLK
    output wire clk_x4_90,   // +90° lag HCLK
    output wire clk_x1,      // 1:4 controller clock (from CLKDIV)
    output wire pll_lock,
    output reg  phy_rst,     // IOLOGIC async reset (clkin domain, released while RESET_O=1)
    output wire sys_rst      // clk_x1 synchronous reset for controller & user logic
);
    localparam USE_PLLA   = (PLL_TYPE == "PLLA");
    localparam FCLKIN_STR = (FREQ_MODE == 1) ? "27" : "50";
    localparam integer FCLKIN_MHZ = (FREQ_MODE == 1) ? 27 : 50;
    localparam MDIV_V     = (FREQ_MODE == 1) ? 33 : 24;
    localparam ODIV_V     = (FREQ_MODE == 1) ? 3 :
                            (FREQ_MODE == 2) ? 4 : 3;
    // Hardware-verified CLKOUT1 PE presets (live-verified 0-error across 512 MB):
    //   - 60K (PLLA): FREQ_MODE=0 (400M) PE=(2,2); FREQ_MODE=1 (297M) PE=(0,6); FREQ_MODE=2 (300M) PE=(3,0)
    //   - 138K (PLL @ PLL_B[2]): FREQ_MODE=0 (400M) PE=(0,6); FREQ_MODE=1 (297M) PE=(0,6); FREQ_MODE=2 (300M) PE=(1,0)
    localparam PE1_COARSE = (FREQ_MODE == 1) ? 0 :
                            (USE_PLLA ? ((ODIV_V == 4) ? 3 : 2)
                                      : ((ODIV_V == 4) ? 1 : 0));
    localparam PE1_FINE   = (FREQ_MODE == 1) ? 6 :
                            (USE_PLLA ? ((ODIV_V == 4) ? 0 : 2)
                                      : ((ODIV_V == 4) ? 0 : 6));

    localparam [2:0]
        RST_POR   = 3'd0,
        RST_LOCK1 = 3'd1,
        RST_HOLD  = 3'd2,
        RST_REL   = 3'd3,
        RST_RUN   = 3'd4;

    reg [2:0]  rst_st   = RST_POR;
    reg [15:0] rst_cnt  = 16'd0;
    reg        pll_rst  = 1'b1;
    reg        pll_rsto = 1'b0;
    (* syn_srlstyle = "registers" *) reg [1:0] lock_sync = 2'b00;

    initial phy_rst = 1'b1;

    always @(posedge clkin) begin
        if (!rst_n) begin
            rst_st    <= RST_POR;
            rst_cnt   <= 16'd0;
            pll_rst   <= 1'b1;
            pll_rsto  <= 1'b0;
            phy_rst   <= 1'b1;
            lock_sync <= 2'b00;
        end else begin
            lock_sync <= {lock_sync[0], pll_lock};
            case (rst_st)
                RST_POR: begin
                    pll_rst  <= 1'b1;
                    pll_rsto <= 1'b0;
                    phy_rst  <= 1'b1;
                    if (SIM_FAST ? (rst_cnt == 16'd16) : (&rst_cnt)) begin
                        rst_cnt <= 16'd0;
                        pll_rst <= 1'b0;
                        rst_st  <= RST_LOCK1;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                RST_LOCK1: begin
                    pll_rst  <= 1'b0;
                    pll_rsto <= 1'b0;
                    phy_rst  <= 1'b1;
                    if (lock_sync[1]) begin
                        rst_cnt  <= 16'd0;
                        pll_rsto <= 1'b1;
                        rst_st   <= RST_HOLD;
                    end
                end
                RST_HOLD: begin
                    pll_rsto <= 1'b1;
                    phy_rst  <= 1'b1;
                    if (rst_cnt == 16'd15) begin
                        rst_cnt <= 16'd0;
                        phy_rst <= 1'b0;
                        rst_st  <= RST_REL;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                RST_REL: begin
                    pll_rsto <= 1'b1;
                    phy_rst  <= 1'b0;
                    if (rst_cnt == 16'd15) begin
                        rst_cnt  <= 16'd0;
                        pll_rsto <= 1'b0;
                        rst_st   <= RST_RUN;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                RST_RUN: begin
                    pll_rst  <= 1'b0;
                    pll_rsto <= 1'b0;
                    phy_rst  <= 1'b0;
                end
                default: rst_st <= RST_POR;
            endcase
        end
    end

    wire clkout2_u, clkout3_u, clkout4_u, clkout5_u, clkout6_u, clkfbout_u;

    generate
        if (USE_PLLA) begin : g_plla
            wire [7:0] mdrdo_u;
            PLLA #(
                .FCLKIN           (FCLKIN_STR),
                .IDIV_SEL         (1),
                .FBDIV_SEL        (1),
                .MDIV_SEL         (MDIV_V),
                .MDIV_FRAC_SEL    (0),
                .ODIV0_SEL        (ODIV_V),
                .ODIV0_FRAC_SEL   (0),
                .ODIV1_SEL        (ODIV_V),
                .ODIV2_SEL        (8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                .CLKOUT0_EN       ("TRUE"),
                .CLKOUT1_EN       ("TRUE"),
                .CLKOUT2_EN       ("FALSE"), .CLKOUT3_EN("FALSE"),
                .CLKOUT4_EN       ("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
                .CLKFB_SEL        ("INTERNAL"),
                .CLKOUT0_DT_DIR   (1'b1), .CLKOUT1_DT_DIR(1'b1), .CLKOUT2_DT_DIR(1'b1), .CLKOUT3_DT_DIR(1'b1),
                .CLKOUT0_DT_STEP  (0),    .CLKOUT1_DT_STEP(0),   .CLKOUT2_DT_STEP(0),   .CLKOUT3_DT_STEP(0),
                .CLK0_IN_SEL      (1'b0), .CLK0_OUT_SEL(1'b0),
                .CLK1_IN_SEL      (1'b0), .CLK1_OUT_SEL(1'b0),
                .CLK2_IN_SEL      (1'b0), .CLK2_OUT_SEL(1'b0),
                .CLK3_IN_SEL      (1'b0), .CLK3_OUT_SEL(1'b0),
                .CLK4_IN_SEL      (2'b00),.CLK4_OUT_SEL(1'b0),
                .CLK5_IN_SEL      (1'b0), .CLK5_OUT_SEL(1'b0),
                .CLK6_IN_SEL      (1'b0), .CLK6_OUT_SEL(1'b0),
                .DYN_DPA_EN       ("FALSE"),
                .CLKOUT0_PE_COARSE(0),          .CLKOUT0_PE_FINE(0),
                .CLKOUT1_PE_COARSE(PE1_COARSE), .CLKOUT1_PE_FINE(PE1_FINE),
                .CLKOUT2_PE_COARSE(0), .CLKOUT2_PE_FINE(0),
                .CLKOUT3_PE_COARSE(0), .CLKOUT3_PE_FINE(0),
                .CLKOUT4_PE_COARSE(0), .CLKOUT4_PE_FINE(0),
                .CLKOUT5_PE_COARSE(0), .CLKOUT5_PE_FINE(0),
                .CLKOUT6_PE_COARSE(0), .CLKOUT6_PE_FINE(0),
                .DYN_PE0_SEL      ("FALSE"), .DYN_PE1_SEL("FALSE"), .DYN_PE2_SEL("FALSE"),
                .DYN_PE3_SEL      ("FALSE"), .DYN_PE4_SEL("FALSE"), .DYN_PE5_SEL("FALSE"), .DYN_PE6_SEL("FALSE"),
                .DE0_EN           ("FALSE"), .DE1_EN("FALSE"), .DE2_EN("FALSE"),
                .DE3_EN           ("FALSE"), .DE4_EN("FALSE"), .DE5_EN("FALSE"), .DE6_EN("FALSE"),
                .RESET_I_EN       ("FALSE"), .RESET_O_EN("TRUE"),
                .ICP_SEL          (6'bXXXXXX),
                .LPF_RES          (3'bXXX),
                .LPF_CAP          (2'b00),
                .SSC_EN           ("FALSE")
            ) u_plla (
                .LOCK        (pll_lock),
                .CLKOUT0     (clk_x4),
                .CLKOUT1     (clk_x4_90),
                .CLKOUT2     (clkout2_u), .CLKOUT3(clkout3_u), .CLKOUT4(clkout4_u),
                .CLKOUT5     (clkout5_u), .CLKOUT6(clkout6_u), .CLKFBOUT(clkfbout_u),
                .MDRDO       (mdrdo_u),
                .CLKIN       (clkin),
                .CLKFB       (1'b0),
                .RESET       (pll_rst),
                .PLLPWD      (1'b0),
                .RESET_I     (1'b0),
                .RESET_O     (pll_rsto),
                .PSSEL       (3'b0), .PSDIR(1'b0), .PSPULSE(1'b0),
                .SSCPOL      (1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0),
                .MDCLK       (1'b0), .MDOPC(2'b0), .MDAINC(1'b0), .MDWDI(8'b0)
            );
        end else begin : g_pll
            wire       pll_raw_lock;
            wire       pll_init_rst;
            wire [5:0] pll_icpsel;
            wire [2:0] pll_lpfres;

            gw5a_pll_init #(
                .CLKIN_MHZ (FCLKIN_MHZ),
                .MULTI_FAC (MDIV_V),
                .SIM_FAST  (SIM_FAST)
            ) u_pll_init (
                .init_clk    (clkin),
                .rst         (pll_rst),
                .pll_lock_in (pll_raw_lock),
                .pll_rst_out (pll_init_rst),
                .icpsel      (pll_icpsel),
                .lpfres      (pll_lpfres),
                .lock_out    (pll_lock)
            );

            PLL #(
                .FCLKIN           (FCLKIN_STR),
                .IDIV_SEL         (1),
                .FBDIV_SEL        (1),
                .MDIV_SEL         (MDIV_V),
                .MDIV_FRAC_SEL    (0),
                .ODIV0_SEL        (ODIV_V),
                .ODIV0_FRAC_SEL   (0),
                .ODIV1_SEL        (ODIV_V),
                .ODIV2_SEL        (8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                .CLKOUT0_EN       ("TRUE"),
                .CLKOUT1_EN       ("TRUE"),
                .CLKOUT2_EN       ("FALSE"), .CLKOUT3_EN("FALSE"),
                .CLKOUT4_EN       ("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
                .CLKFB_SEL        ("INTERNAL"),
                .CLKOUT0_DT_DIR   (1'b1), .CLKOUT1_DT_DIR(1'b1), .CLKOUT2_DT_DIR(1'b1), .CLKOUT3_DT_DIR(1'b1),
                .CLKOUT0_DT_STEP  (0),    .CLKOUT1_DT_STEP(0),   .CLKOUT2_DT_STEP(0),   .CLKOUT3_DT_STEP(0),
                .CLK0_IN_SEL      (1'b0), .CLK0_OUT_SEL(1'b0),
                .CLK1_IN_SEL      (1'b0), .CLK1_OUT_SEL(1'b0),
                .CLK2_IN_SEL      (1'b0), .CLK2_OUT_SEL(1'b0),
                .CLK3_IN_SEL      (1'b0), .CLK3_OUT_SEL(1'b0),
                .CLK4_IN_SEL      (2'b00),.CLK4_OUT_SEL(1'b0),
                .CLK5_IN_SEL      (1'b0), .CLK5_OUT_SEL(1'b0),
                .CLK6_IN_SEL      (1'b0), .CLK6_OUT_SEL(1'b0),
                .DYN_DPA_EN       ("FALSE"),
                .CLKOUT0_PE_COARSE(0),          .CLKOUT0_PE_FINE(0),
                .CLKOUT1_PE_COARSE(PE1_COARSE), .CLKOUT1_PE_FINE(PE1_FINE),
                .CLKOUT2_PE_COARSE(0), .CLKOUT2_PE_FINE(0),
                .CLKOUT3_PE_COARSE(0), .CLKOUT3_PE_FINE(0),
                .CLKOUT4_PE_COARSE(0), .CLKOUT4_PE_FINE(0),
                .CLKOUT5_PE_COARSE(0), .CLKOUT5_PE_FINE(0),
                .CLKOUT6_PE_COARSE(0), .CLKOUT6_PE_FINE(0),
                .DYN_PE0_SEL      ("FALSE"), .DYN_PE1_SEL("FALSE"), .DYN_PE2_SEL("FALSE"),
                .DYN_PE3_SEL      ("FALSE"), .DYN_PE4_SEL("FALSE"), .DYN_PE5_SEL("FALSE"), .DYN_PE6_SEL("FALSE"),
                .DE0_EN           ("FALSE"), .DE1_EN("FALSE"), .DE2_EN("FALSE"),
                .DE3_EN           ("FALSE"), .DE4_EN("FALSE"), .DE5_EN("FALSE"), .DE6_EN("FALSE"),
                .RESET_I_EN       ("FALSE"), .RESET_O_EN("TRUE"),
                .ICP_SEL          (6'bXXXXXX),
                .LPF_RES          (3'bXXX),
                .LPF_CAP          (2'b00),
                .SSC_EN           ("FALSE"),
                .DYN_IDIV_SEL     ("FALSE"), .DYN_FBDIV_SEL("FALSE"), .DYN_MDIV_SEL("FALSE"),
                .DYN_ODIV0_SEL    ("FALSE"), .DYN_ODIV1_SEL("FALSE"), .DYN_ODIV2_SEL("FALSE"),
                .DYN_ODIV3_SEL    ("FALSE"), .DYN_ODIV4_SEL("FALSE"), .DYN_ODIV5_SEL("FALSE"), .DYN_ODIV6_SEL("FALSE"),
                .DYN_DT0_SEL      ("FALSE"), .DYN_DT1_SEL("FALSE"),   .DYN_DT2_SEL("FALSE"),   .DYN_DT3_SEL("FALSE"),
                .DYN_ICP_SEL      ("TRUE"),  .DYN_LPF_SEL("TRUE")
            ) u_pll (
                .LOCK        (pll_raw_lock),
                .CLKOUT0     (clk_x4),
                .CLKOUT1     (clk_x4_90),
                .CLKOUT2     (clkout2_u), .CLKOUT3(clkout3_u), .CLKOUT4(clkout4_u),
                .CLKOUT5     (clkout5_u), .CLKOUT6(clkout6_u), .CLKFBOUT(clkfbout_u),
                .CLKIN       (clkin),
                .CLKFB       (1'b0),
                .RESET       (pll_init_rst),
                .PLLPWD      (1'b0),
                .RESET_I     (1'b0),
                .RESET_O     (pll_rsto),
                .FBDSEL      (6'b0), .IDSEL(6'b0), .MDSEL(7'b0), .MDSEL_FRAC(3'b0),
                .ODSEL0      (7'b0), .ODSEL0_FRAC(3'b0), .ODSEL1(7'b0), .ODSEL2(7'b0),
                .ODSEL3      (7'b0), .ODSEL4(7'b0), .ODSEL5(7'b0), .ODSEL6(7'b0),
                .DT0         (4'b0), .DT1(4'b0), .DT2(4'b0), .DT3(4'b0),
                .ICPSEL      (pll_icpsel), .LPFRES(pll_lpfres), .LPFCAP(2'b0),
                .PSSEL       (3'b0), .PSDIR(1'b0), .PSPULSE(1'b0),
                .ENCLK0      (1'b1), .ENCLK1(1'b1), .ENCLK2(1'b1), .ENCLK3(1'b1),
                .ENCLK4      (1'b1), .ENCLK5(1'b1), .ENCLK6(1'b1),
                .SSCPOL      (1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0)
            );
        end
    endgenerate

    CLKDIV #(.DIV_MODE("4")) u_clkdiv (
        .CLKOUT (clk_x1),
        .HCLKIN (clk_x4),
        .RESETN (~phy_rst),
        .CALIB  (1'b0)
    );

    wire run_ready = (rst_st == RST_RUN) && pll_lock;
    (* syn_srlstyle = "registers" *) reg [2:0] sys_rst_sh = 3'b111;
    always @(posedge clk_x1 or negedge run_ready) begin
        if (!run_ready) sys_rst_sh <= 3'b111;
        else            sys_rst_sh <= {sys_rst_sh[1:0], 1'b0};
    end
    assign sys_rst = sys_rst_sh[2];
endmodule
