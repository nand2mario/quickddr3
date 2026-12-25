// =============================================================================
// GW2A (Arora) DDR3 Clock & Dual-HCLK Reset Sequencer (rPLL + DHCEN + CLKDIV)
// =============================================================================
// Generates phase-locked 0° (clk_x4), +90° lag (clk_x4_90), and 1:4 (clk_x1)
// clocks from Tang Primer 20K's 27 MHz crystal with zero pll_stop leaked to
// user logic!
//
// Frequency Presets (from 27 MHz clkin, GW2A-18C VCO 400..1200 MHz):
//   FREQ_MODE = 0 (default): 27 / 3 * 44 = 396.0 MHz CK / 99.0 MHz clk_x1 (DDR3-800)
//   FREQ_MODE = 1          : 27 / 1 * 11 = 297.0 MHz CK / 74.25 MHz clk_x1 (720p HDMI)
//   FREQ_MODE = 2          : 27 / 1 * 12 = 324.0 MHz CK / 81.0 MHz clk_x1 (conservative)
//
// Phase Alignment:
//   - rPLL.CLKOUT  = 0° (CK / CMD / DQS TX, CLKDIV)
//   - rPLL.CLKOUTP = write-centered DQ/DM TX & DQ RX clock (with u_rpll at PLL_L[0]):
//       * FREQ_MODE=0 (396 MHz): PSDA_SEL="0000" is empirically dead-center of
//         the 5-step (112.5° / ~790 ps) zero-error write eye.
//       * FREQ_MODE=1 (297 MHz, 720p HDMI) & SIM_FAST=1: PSDA_SEL="0100" (+90°)
//         centers the write & read eye (calib_info=33334242).
//   - Two DHCEN primitives (CE=1 stops HCLK cleanly on negedge CLKIN) pause both
//     clk_x4 and clk_x4_90 simultaneously while phy_rst deasserts OSER8/IDES8/CLKDIV.
//     hclk_stop is synchronized onto u_rpll.CLKOUTD (0°-aligned pll_clk0/4) so both
//     DHCENs always release on the exact same FCLK cycle!
// =============================================================================

`timescale 1ns/1ps

module ddr3_pll_gw2a #(
    parameter FREQ_MODE = 0, // 0: 27->396/99, 1: 27->297/74.25, 2: 27->324/81
    parameter DEVICE    = "GW2A-18C",
    parameter SIM_FAST  = 0
)(
    input  wire clkin,       // 27 MHz crystal
    input  wire rst_n,       // active-low external reset
    output wire clk_x4,      // 0° HCLK (gated by DHCEN0)
    output wire clk_x4_90,   // +90° lag HCLK (gated by DHCEN1)
    output wire clk_x1,      // 1:4 controller clock (from CLKDIV)
    output wire pll_lock,
    output reg  phy_rst,     // IOLOGIC async reset (released while DHCEN stops HCLKs)
    output wire sys_rst      // clk_x1 synchronous reset for controller & user logic
);
    localparam integer IDIV_V  = (FREQ_MODE == 1) ? 0  :
                                 (FREQ_MODE == 2) ? 0  : 2;  // /1 or /3
    localparam integer FBDIV_V = (FREQ_MODE == 1) ? 10 :
                                 (FREQ_MODE == 2) ? 11 : 43; // x11, x12, x44
    localparam integer ODIV_V  = 2;                          // VCO = 594 / 648 / 792 MHz
    localparam PSDA_STR        = (SIM_FAST || (FREQ_MODE == 1)) ? "0100" : "0000";

    localparam [2:0]
        RST_POR   = 3'd0,
        RST_LOCK  = 3'd1,
        RST_HOLD  = 3'd2,
        RST_REL   = 3'd3,
        RST_RUN   = 3'd4;

    reg [2:0]  rst_st    = RST_POR;
    reg [15:0] rst_cnt   = 16'd0;
    reg        pll_rst   = 1'b1;
    reg        hclk_stop = 1'b1; // DHCEN.CE=1 stops HCLK cleanly on negedge!
    (* syn_srlstyle = "registers" *) reg [1:0] lock_sync = 2'b00;

    initial phy_rst = 1'b1;

    always @(posedge clkin) begin
        if (!rst_n) begin
            rst_st    <= RST_POR;
            rst_cnt   <= 16'd0;
            pll_rst   <= 1'b1;
            hclk_stop <= 1'b1;
            phy_rst   <= 1'b1;
            lock_sync <= 2'b00;
        end else begin
            lock_sync <= {lock_sync[0], pll_lock};
            case (rst_st)
                RST_POR: begin
                    pll_rst   <= 1'b1;
                    hclk_stop <= 1'b1;
                    phy_rst   <= 1'b1;
                    if (SIM_FAST ? (rst_cnt == 16'd16) : (&rst_cnt)) begin
                        rst_cnt <= 16'd0;
                        pll_rst <= 1'b0;
                        rst_st  <= RST_LOCK;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                RST_LOCK: begin
                    pll_rst   <= 1'b0;
                    hclk_stop <= 1'b1;
                    phy_rst   <= 1'b1;
                    if (lock_sync[1]) begin
                        rst_cnt <= 16'd0;
                        rst_st  <= RST_HOLD;
                    end
                end
                RST_HOLD: begin
                    // Keep HCLKs stopped (DHCEN.CE=1) while flushing 4-FF DHCEN pipeline
                    hclk_stop <= 1'b1;
                    phy_rst   <= 1'b1;
                    if (rst_cnt == 16'd15) begin
                        rst_cnt <= 16'd0;
                        phy_rst <= 1'b0;
                        rst_st  <= RST_REL;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                RST_REL: begin
                    // phy_rst released while both HCLKs are halted -> 0-skew exit!
                    hclk_stop <= 1'b1;
                    phy_rst   <= 1'b0;
                    if (rst_cnt == 16'd15) begin
                        rst_cnt   <= 16'd0;
                        hclk_stop <= 1'b0; // Enable both HCLKs simultaneously!
                        rst_st    <= RST_RUN;
                    end else begin
                        rst_cnt <= rst_cnt + 16'd1;
                    end
                end
                default: begin
                    pll_rst   <= 1'b0;
                    hclk_stop <= 1'b0;
                    phy_rst   <= 1'b0;
                    if (!lock_sync[1]) begin
                        rst_cnt   <= 16'd0;
                        hclk_stop <= 1'b1;
                        phy_rst   <= 1'b1;
                        rst_st    <= RST_LOCK;
                    end
                end
            endcase
        end
    end

    wire pll_clk0, pll_clk90, pll_clk_div4;
    rPLL #(
        .FCLKIN           ("27"),
        .DYN_IDIV_SEL     ("false"),
        .IDIV_SEL         (IDIV_V),
        .DYN_FBDIV_SEL    ("false"),
        .FBDIV_SEL        (FBDIV_V),
        .DYN_ODIV_SEL     ("false"),
        .ODIV_SEL         (ODIV_V),
        .PSDA_SEL         (PSDA_STR),
        .DYN_DA_EN        ("false"),
        .DUTYDA_SEL       ("1000"),
        .CLKOUT_FT_DIR    (1'b1),
        .CLKOUTP_FT_DIR   (1'b1),
        .CLKOUT_DLY_STEP  (0),
        .CLKOUTP_DLY_STEP (0),
        .CLKFB_SEL        ("internal"),
        .CLKOUT_BYPASS    ("false"),
        .CLKOUTP_BYPASS   ("false"),
        .CLKOUTD_BYPASS   ("false"),
        .DYN_SDIV_SEL     (4),
        .CLKOUTD_SRC      ("CLKOUT"),
        .CLKOUTD3_SRC     ("CLKOUT"),
        .DEVICE           (DEVICE)
    ) u_rpll (
        .CLKOUT   (pll_clk0),
        .CLKOUTP  (pll_clk90),
        .CLKOUTD  (pll_clk_div4),
        .CLKOUTD3 (),
        .LOCK     (pll_lock),
        .CLKIN    (clkin),
        .CLKFB    (1'b0),
        .RESET    (pll_rst),
        .RESET_P  (1'b0),
        .FBDSEL   (6'd0),
        .IDSEL    (6'd0),
        .ODSEL    (6'd0),
        .PSDA     (4'd0),
        .DUTYDA   (4'd0),
        .FDLY     (4'd0)
    );

    // Synchronize hclk_stop onto rPLL.CLKOUTD (0°-aligned pll_clk0/4) so its
    // 1->0 release edge launches deterministically relative to pll_clk0 and
    // pll_clk90, eliminating the async-27MHz dual-DHCEN 1-FCLK release race.
    (* syn_preserve = 1, syn_srlstyle = "registers" *) reg [1:0] hclk_stop_sync = 2'b11;
    always @(posedge pll_clk_div4 or posedge pll_rst) begin
        if (pll_rst) hclk_stop_sync <= 2'b11;
        else         hclk_stop_sync <= {hclk_stop_sync[0], hclk_stop};
    end

    // Glitch-free dual-HCLK pause/release during phy_rst deassertion
    DHCEN u_dhcen0 (.CLKIN(pll_clk0),  .CE(hclk_stop_sync[1]), .CLKOUT(clk_x4));
    DHCEN u_dhcen1 (.CLKIN(pll_clk90), .CE(hclk_stop_sync[1]), .CLKOUT(clk_x4_90));

    CLKDIV #(
        .DIV_MODE ("4"),
        .GSREN    ("false")
    ) u_clkdiv (
        .HCLKIN (clk_x4),
        .RESETN (~phy_rst),
        .CALIB  (1'b0),
        .CLKOUT (clk_x1)
    );

    // Synchronous sys_rst in clk_x1 domain (released 4 clk_x1 cycles after RST_RUN)
    wire rst_run = (rst_st == RST_RUN);
    (* syn_srlstyle = "registers" *) reg [3:0] sys_rst_sh = 4'b1111;
    always @(posedge clk_x1 or negedge rst_run) begin
        if (!rst_run)
            sys_rst_sh <= 4'b1111;
        else
            sys_rst_sh <= {sys_rst_sh[2:0], 1'b0};
    end
    assign sys_rst = sys_rst_sh[3];
endmodule
