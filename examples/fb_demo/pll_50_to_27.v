// =============================================================================
// Open-Source GW5A 50 MHz -> 27 MHz Reference PLL (PLLA for 60K, PLL for 138K)
// =============================================================================
// Replaces proprietary IP-generated pll_27 wrappers for Tang Console 60K & 138K
// 720p HDMI framebuffer demos (27 MHz -> 297 MHz DDR3 / 74.25 MHz pixel clock).
// =============================================================================

`timescale 1ns/1ps

module pll_50_to_27 #(
    parameter PLL_TYPE = "PLLA" // "PLLA" (GW5AT-60B) or "PLL" (GW5AST-138B)
)(
    input  wire clkin,   // 50 MHz oscillator
    input  wire rst_n,   // active-low reset (used by 138K gw5a_pll_init)
    output wire clkout0, // 27 MHz output
    output wire lock
);
    wire c1, c2, c3, c4, c5, c6, fb;

    generate
        if (PLL_TYPE == "PLLA") begin : g_plla
            // 50 MHz * 27 / 50 = 27.0 MHz (VCO = 1350 MHz)
            wire [7:0] mdrdo_u;
            PLLA #(
                .FCLKIN("50"), .IDIV_SEL(1), .FBDIV_SEL(1), .MDIV_SEL(27), .MDIV_FRAC_SEL(0),
                .ODIV0_SEL(50), .ODIV0_FRAC_SEL(0),
                .ODIV1_SEL(8), .ODIV2_SEL(8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                .CLKOUT0_EN("TRUE"),
                .CLKOUT1_EN("FALSE"), .CLKOUT2_EN("FALSE"), .CLKOUT3_EN("FALSE"),
                .CLKOUT4_EN("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
                .CLKFB_SEL("INTERNAL"),
                .CLKOUT0_DT_DIR(1'b1), .CLKOUT1_DT_DIR(1'b1), .CLKOUT2_DT_DIR(1'b1), .CLKOUT3_DT_DIR(1'b1),
                .CLKOUT0_DT_STEP(0), .CLKOUT1_DT_STEP(0), .CLKOUT2_DT_STEP(0), .CLKOUT3_DT_STEP(0),
                .CLK0_IN_SEL(1'b0), .CLK0_OUT_SEL(1'b0), .CLK1_IN_SEL(1'b0), .CLK1_OUT_SEL(1'b0),
                .CLK2_IN_SEL(1'b0), .CLK2_OUT_SEL(1'b0), .CLK3_IN_SEL(1'b0), .CLK3_OUT_SEL(1'b0),
                .CLK4_IN_SEL(2'b00),.CLK4_OUT_SEL(1'b0), .CLK5_IN_SEL(1'b0), .CLK5_OUT_SEL(1'b0), .CLK6_IN_SEL(1'b0), .CLK6_OUT_SEL(1'b0),
                .DYN_DPA_EN("FALSE"),
                .CLKOUT0_PE_COARSE(0), .CLKOUT0_PE_FINE(0), .CLKOUT1_PE_COARSE(0), .CLKOUT1_PE_FINE(0),
                .CLKOUT2_PE_COARSE(0), .CLKOUT2_PE_FINE(0), .CLKOUT3_PE_COARSE(0), .CLKOUT3_PE_FINE(0),
                .CLKOUT4_PE_COARSE(0), .CLKOUT4_PE_FINE(0), .CLKOUT5_PE_COARSE(0), .CLKOUT5_PE_FINE(0), .CLKOUT6_PE_COARSE(0), .CLKOUT6_PE_FINE(0),
                .DYN_PE0_SEL("FALSE"), .DYN_PE1_SEL("FALSE"), .DYN_PE2_SEL("FALSE"), .DYN_PE3_SEL("FALSE"),
                .DYN_PE4_SEL("FALSE"), .DYN_PE5_SEL("FALSE"), .DYN_PE6_SEL("FALSE"),
                .DE0_EN("FALSE"), .DE1_EN("FALSE"), .DE2_EN("FALSE"), .DE3_EN("FALSE"), .DE4_EN("FALSE"), .DE5_EN("FALSE"), .DE6_EN("FALSE"),
                .RESET_I_EN("FALSE"), .RESET_O_EN("FALSE"),
                .ICP_SEL(6'bXXXXXX), .LPF_RES(3'bXXX), .LPF_CAP(2'b00), .SSC_EN("FALSE")
            ) u_plla (
                .LOCK(lock), .CLKOUT0(clkout0),
                .CLKOUT1(c1), .CLKOUT2(c2), .CLKOUT3(c3), .CLKOUT4(c4), .CLKOUT5(c5), .CLKOUT6(c6),
                .CLKFBOUT(fb), .MDRDO(mdrdo_u),
                .CLKIN(clkin), .CLKFB(1'b0), .RESET(1'b0), .PLLPWD(1'b0), .RESET_I(1'b0), .RESET_O(1'b0),
                .PSSEL(3'b0), .PSDIR(1'b0), .PSPULSE(1'b0), .SSCPOL(1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0),
                .MDCLK(1'b0), .MDOPC(2'b0), .MDAINC(1'b0), .MDWDI(8'b0)
            );
        end else begin : g_pll
            // 50 MHz / 2 * 27 / 25 = 27.0 MHz (VCO = 675 MHz) with gw5a_pll_init
            wire       raw_lock, init_rst;
            wire [5:0] icpsel;
            wire [2:0] lpfres;

            gw5a_pll_init #(
                .CLKIN_MHZ (50),
                .MULTI_FAC (27),
                .SIM_FAST  (0)
            ) u_init (
                .init_clk    (clkin),
                .rst         (!rst_n),
                .pll_lock_in (raw_lock),
                .pll_rst_out (init_rst),
                .icpsel      (icpsel),
                .lpfres      (lpfres),
                .lock_out    (lock)
            );

            PLL #(
                .FCLKIN("50"), .IDIV_SEL(2), .FBDIV_SEL(1), .MDIV_SEL(27), .MDIV_FRAC_SEL(0),
                .ODIV0_SEL(25), .ODIV0_FRAC_SEL(0),
                .ODIV1_SEL(8), .ODIV2_SEL(8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                .CLKOUT0_EN("TRUE"),
                .CLKOUT1_EN("FALSE"), .CLKOUT2_EN("FALSE"), .CLKOUT3_EN("FALSE"),
                .CLKOUT4_EN("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
                .CLKFB_SEL("INTERNAL"),
                .CLKOUT0_DT_DIR(1'b1), .CLKOUT1_DT_DIR(1'b1), .CLKOUT2_DT_DIR(1'b1), .CLKOUT3_DT_DIR(1'b1),
                .CLKOUT0_DT_STEP(0), .CLKOUT1_DT_STEP(0), .CLKOUT2_DT_STEP(0), .CLKOUT3_DT_STEP(0),
                .CLK0_IN_SEL(1'b0), .CLK0_OUT_SEL(1'b0), .CLK1_IN_SEL(1'b0), .CLK1_OUT_SEL(1'b0),
                .CLK2_IN_SEL(1'b0), .CLK2_OUT_SEL(1'b0), .CLK3_IN_SEL(1'b0), .CLK3_OUT_SEL(1'b0),
                .CLK4_IN_SEL(2'b00),.CLK4_OUT_SEL(1'b0), .CLK5_IN_SEL(1'b0), .CLK5_OUT_SEL(1'b0), .CLK6_IN_SEL(1'b0), .CLK6_OUT_SEL(1'b0),
                .DYN_DPA_EN("FALSE"),
                .CLKOUT0_PE_COARSE(0), .CLKOUT0_PE_FINE(0), .CLKOUT1_PE_COARSE(0), .CLKOUT1_PE_FINE(0),
                .CLKOUT2_PE_COARSE(0), .CLKOUT2_PE_FINE(0), .CLKOUT3_PE_COARSE(0), .CLKOUT3_PE_FINE(0),
                .CLKOUT4_PE_COARSE(0), .CLKOUT4_PE_FINE(0), .CLKOUT5_PE_COARSE(0), .CLKOUT5_PE_FINE(0), .CLKOUT6_PE_COARSE(0), .CLKOUT6_PE_FINE(0),
                .DYN_PE0_SEL("FALSE"), .DYN_PE1_SEL("FALSE"), .DYN_PE2_SEL("FALSE"), .DYN_PE3_SEL("FALSE"),
                .DYN_PE4_SEL("FALSE"), .DYN_PE5_SEL("FALSE"), .DYN_PE6_SEL("FALSE"),
                .DE0_EN("FALSE"), .DE1_EN("FALSE"), .DE2_EN("FALSE"), .DE3_EN("FALSE"), .DE4_EN("FALSE"), .DE5_EN("FALSE"), .DE6_EN("FALSE"),
                .RESET_I_EN("FALSE"), .RESET_O_EN("FALSE"),
                .ICP_SEL(6'bXXXXXX), .LPF_RES(3'bXXX), .LPF_CAP(2'b00), .SSC_EN("FALSE"),
                .DYN_IDIV_SEL("FALSE"), .DYN_FBDIV_SEL("FALSE"), .DYN_MDIV_SEL("FALSE"),
                .DYN_ODIV0_SEL("FALSE"), .DYN_ODIV1_SEL("FALSE"), .DYN_ODIV2_SEL("FALSE"), .DYN_ODIV3_SEL("FALSE"),
                .DYN_ODIV4_SEL("FALSE"), .DYN_ODIV5_SEL("FALSE"), .DYN_ODIV6_SEL("FALSE"),
                .DYN_DT0_SEL("FALSE"), .DYN_DT1_SEL("FALSE"), .DYN_DT2_SEL("FALSE"), .DYN_DT3_SEL("FALSE"),
                .DYN_ICP_SEL("TRUE"), .DYN_LPF_SEL("TRUE")
            ) u_pll (
                .LOCK(raw_lock), .CLKOUT0(clkout0),
                .CLKOUT1(c1), .CLKOUT2(c2), .CLKOUT3(c3), .CLKOUT4(c4), .CLKOUT5(c5), .CLKOUT6(c6),
                .CLKFBOUT(fb),
                .CLKIN(clkin), .CLKFB(1'b0), .RESET(init_rst), .PLLPWD(1'b0), .RESET_I(1'b0), .RESET_O(1'b0),
                .FBDSEL(6'b0), .IDSEL(6'b0), .MDSEL(7'b0), .MDSEL_FRAC(3'b0),
                .ODSEL0(7'b0), .ODSEL0_FRAC(3'b0), .ODSEL1(7'b0), .ODSEL2(7'b0),
                .ODSEL3(7'b0), .ODSEL4(7'b0), .ODSEL5(7'b0), .ODSEL6(7'b0),
                .DT0(4'b0), .DT1(4'b0), .DT2(4'b0), .DT3(4'b0),
                .ICPSEL(icpsel), .LPFRES(lpfres), .LPFCAP(2'b0),
                .PSSEL(3'b0), .PSDIR(1'b0), .PSPULSE(1'b0),
                .ENCLK0(1'b1), .ENCLK1(1'b1), .ENCLK2(1'b1), .ENCLK3(1'b1),
                .ENCLK4(1'b1), .ENCLK5(1'b1), .ENCLK6(1'b1),
                .SSCPOL(1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0)
            );
        end
    endgenerate
endmodule
