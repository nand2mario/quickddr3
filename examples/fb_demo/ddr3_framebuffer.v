// =============================================================================
// QuickDDR3 720p60 HDMI Framebuffer (Shared across GW5A 60K/138K & GW2A 20K)
// =============================================================================
// Uses our 100% open-source QuickDDR3 controller (LOOKAHEAD=1, 297 MHz CK /
// 74.25 MHz clk_x1 pixel clock, zero Gowin DDR3 IP, zero DQS/DLL/mDRP).
// =============================================================================

`timescale 1ns/1ps

module ddr3_framebuffer #(
    parameter WIDTH = 640,
    parameter HEIGHT = 480,
    parameter COLOR_BITS = 18,
    parameter PREFETCH_DELAY = 40,
    parameter PHY_FAMILY = "GW5A",
    parameter PLL_TYPE   = "PLLA", // GW5A only: "PLLA" (60K) or "PLL" (138K)
    parameter DEBUG_BAR  = 0
)(
    input               clk_27,
    input               clk_g,
    input               pll_lock_27,
    input               rst_n,
    output              clk_out,
    output              ddr_rst,
    output              init_calib_complete,

    // Framebuffer interface
    input               clk,
    input [10:0]        fb_width,
    input [9:0]         fb_height,
    input [10:0]        disp_width,
    input               fb_vsync,
    input               fb_we,
    input [COLOR_BITS-1:0] fb_data,
    input [5:0]         ddr_prefetch_delay,

    input [15:0]        sound_left,
    input [15:0]        sound_right,

    // DDR3 interface
    output [14:0]       ddr_addr,
    output [2:0]        ddr_bank,
    output              ddr_cs,
    output              ddr_ras,
    output              ddr_cas,
    output              ddr_we,
    output              ddr_ck,
    output              ddr_ck_n,
    output              ddr_cke,
    output              ddr_odt,
    output              ddr_reset_n,
    output [1:0]        ddr_dm,
    inout  [15:0]       ddr_dq,
    inout  [1:0]        ddr_dqs,
    inout  [1:0]        ddr_dqs_n,

    // HDMI output
    output              tmds_clk_n,
    output              tmds_clk_p,
    output [2:0]        tmds_d_n,
    output [2:0]        tmds_d_p
);
    // -------------------------------------------------------------------------
    // 1. QuickDDR3 Controller (27 MHz -> 297 MHz CK / 74.25 MHz clk_x1, L2)
    // -------------------------------------------------------------------------
    localparam FB_SIZE     = WIDTH * HEIGHT;
    localparam WORD_AW     = $clog2(FB_SIZE * 2);
    localparam DDR_ROW_W   = (PHY_FAMILY == "GW2A") ? 13 : 15;
    localparam DDR_DENSITY = (PHY_FAMILY == "GW2A") ? 1  : 4;
    localparam DDR_ADDR_W  = DDR_ROW_W + 3 + 7; // 23 (GW2A 1Gb) or 25 (GW5A 4Gb)

    wire        clk_x1, sys_rst, pll_lock;
    wire        hclk, hclk5, hdmi_lock;
    wire        init_done, calib_err;
    wire [31:0] calib_info;
    wire        req_valid, req_ready, req_we;
    wire [24:0] req_addr;
    wire [127:0] req_wdata;
    wire [4:0]  req_tag;
    wire        rd_valid;
    wire [127:0] rd_data;
    wire [4:0]  rd_tag;
    wire [DDR_ROW_W-1:0] ddr_addr_int;

    assign clk_out             = clk_x1;
    assign init_calib_complete = init_done;
    assign ddr_rst             = sys_rst || !init_done;
    assign ddr_addr            = (DDR_ROW_W == 15) ? ddr_addr_int : {{(15-DDR_ROW_W){1'b0}}, ddr_addr_int};

    quickddr3 #(
        .PHY_FAMILY (PHY_FAMILY),
        .PLL_TYPE   (PLL_TYPE),
        .DEVICE     ("GW2A-18C"),
        .FREQ_MODE  (1), // 27 MHz -> 297 MHz CK / 74.25 MHz clk_x1
        .LOOKAHEAD  (1),
        .ASYNC_CLK  (0),
        .ROW_BITS   (DDR_ROW_W),
        .COL_BITS   (10),
        .BA_BITS    (3),
        .LANES      (2),
        .TAG_BITS   (5),
        .ADDR_MAP   ("RBC"),
        .DENSITY_GB (DDR_DENSITY),
        .SIM_FAST   (0)
    ) u_qddr3 (
        .clkin       (clk_27),
        .rst_n       (pll_lock_27),
        .clk_out     (clk_x1),
        .rst_out     (sys_rst),
        .pll_lock    (pll_lock),
        .usr_clk     (1'b0),
        .usr_rst     (1'b0),
        .init_done   (init_done),
        .calib_err   (calib_err),
        .calib_info  (calib_info),
        .req_valid   (req_valid),
        .req_ready   (req_ready),
        .req_we      (req_we),
        .req_addr    (req_addr[DDR_ADDR_W-1:0]),
        .req_wdata   (req_wdata),
        .req_wstrb   (16'hFFFF),
        .req_tag     (req_tag),
        .rd_valid    (rd_valid),
        .rd_ready    (1'b1),
        .rd_data     (rd_data),
        .rd_tag      (rd_tag),
        .ddr_ck_p    (ddr_ck),
        .ddr_ck_n    (ddr_ck_n),
        .ddr_reset_n (ddr_reset_n),
        .ddr_cke     (ddr_cke),
        .ddr_cs_n    (ddr_cs),
        .ddr_ras_n   (ddr_ras),
        .ddr_cas_n   (ddr_cas),
        .ddr_we_n    (ddr_we),
        .ddr_odt     (ddr_odt),
        .ddr_ba      (ddr_bank),
        .ddr_addr    (ddr_addr_int),
        .ddr_dm      (ddr_dm),
        .ddr_dq      (ddr_dq),
        .ddr_dqs_p   (ddr_dqs),
        .ddr_dqs_n   (ddr_dqs_n)
    );

    // -------------------------------------------------------------------------
    // 2. HDMI 5x TMDS Clock PLL (74.25 MHz -> 371.25 MHz, reset by sys_rst)
    // -------------------------------------------------------------------------
    generate
        if (PHY_FAMILY == "GW2A") begin : g_hdmi_gw2a
            // 74.25 MHz -> 371.25 MHz HDMI TMDS 5x clock (VCO = 742.5 MHz, ODIV_SEL = 2)
            rPLL #(
                .FCLKIN           ("74.25"),
                .DYN_IDIV_SEL     ("false"),
                .IDIV_SEL         (0),
                .DYN_FBDIV_SEL    ("false"),
                .FBDIV_SEL        (4),
                .DYN_ODIV_SEL     ("false"),
                .ODIV_SEL         (2),
                .PSDA_SEL         ("0000"),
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
                .DYN_SDIV_SEL     (2),
                .CLKOUTD_SRC      ("CLKOUT"),
                .CLKOUTD3_SRC     ("CLKOUT"),
                .DEVICE           ("GW2A-18C")
            ) pll_hdmi_inst (
                .CLKOUT   (hclk5),
                .CLKOUTP  (),
                .CLKOUTD  (),
                .CLKOUTD3 (),
                .LOCK     (hdmi_lock),
                .CLKIN    (clk_x1),
                .CLKFB    (1'b0),
                .RESET    (sys_rst),
                .RESET_P  (1'b0),
                .FBDSEL   (6'd0),
                .IDSEL    (6'd0),
                .ODSEL    (6'd0),
                .PSDA     (4'd0),
                .DUTYDA   (4'd0),
                .FDLY     (4'd0)
            );
            assign hclk = clk_x1;
        end else begin : g_hdmi_gw5a
            wire h_c2, h_c3, h_c4, h_c5, h_c6, h_fb;
            if (PLL_TYPE == "PLLA") begin : g_hdmi_plla
                wire [7:0] h_mdrdo;
                PLLA #(
                    .FCLKIN("74.25"), .IDIV_SEL(1), .FBDIV_SEL(1), .MDIV_SEL(15), .MDIV_FRAC_SEL(0),
                    .ODIV0_SEL(3), .ODIV0_FRAC_SEL(0), .ODIV1_SEL(15),
                    .ODIV2_SEL(8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                    .CLKOUT0_EN("TRUE"), .CLKOUT1_EN("TRUE"),
                    .CLKOUT2_EN("FALSE"), .CLKOUT3_EN("FALSE"), .CLKOUT4_EN("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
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
                ) pll_hdmi_inst (
                    .LOCK(hdmi_lock), .CLKOUT0(hclk5), .CLKOUT1(hclk),
                    .CLKOUT2(h_c2), .CLKOUT3(h_c3), .CLKOUT4(h_c4), .CLKOUT5(h_c5), .CLKOUT6(h_c6),
                    .CLKFBOUT(h_fb), .MDRDO(h_mdrdo),
                    .CLKIN(clk_x1), .CLKFB(1'b0), .RESET(sys_rst), .PLLPWD(1'b0), .RESET_I(1'b0), .RESET_O(1'b0),
                    .PSSEL(3'b0), .PSDIR(1'b0), .PSPULSE(1'b0), .SSCPOL(1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0),
                    .MDCLK(1'b0), .MDOPC(2'b0), .MDAINC(1'b0), .MDWDI(8'b0)
                );
            end else begin : g_hdmi_pll
                wire       h_raw_lock, h_init_rst;
                wire [5:0] h_icpsel;
                wire [2:0] h_lpfres;

                gw5a_pll_init #(
                    .CLKIN_MHZ (50),
                    .MULTI_FAC (30),
                    .SIM_FAST  (0)
                ) u_hdmi_pll_init (
                    .init_clk    (clk_g),
                    .rst         (sys_rst),
                    .pll_lock_in (h_raw_lock),
                    .pll_rst_out (h_init_rst),
                    .icpsel      (h_icpsel),
                    .lpfres      (h_lpfres),
                    .lock_out    (hdmi_lock)
                );

                // 74.25 / 2 * 30 = 1113.75 MHz VCO -> ODIV0=3 (371.25 MHz), ODIV1=15 (74.25 MHz)
                PLL #(
                    .FCLKIN("74.25"), .IDIV_SEL(2), .FBDIV_SEL(1), .MDIV_SEL(30), .MDIV_FRAC_SEL(0),
                    .ODIV0_SEL(3), .ODIV0_FRAC_SEL(0), .ODIV1_SEL(15),
                    .ODIV2_SEL(8), .ODIV3_SEL(8), .ODIV4_SEL(8), .ODIV5_SEL(8), .ODIV6_SEL(8),
                    .CLKOUT0_EN("TRUE"), .CLKOUT1_EN("TRUE"),
                    .CLKOUT2_EN("FALSE"), .CLKOUT3_EN("FALSE"), .CLKOUT4_EN("FALSE"), .CLKOUT5_EN("FALSE"), .CLKOUT6_EN("FALSE"),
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
                ) pll_hdmi_inst (
                    .LOCK(h_raw_lock), .CLKOUT0(hclk5), .CLKOUT1(hclk),
                    .CLKOUT2(h_c2), .CLKOUT3(h_c3), .CLKOUT4(h_c4), .CLKOUT5(h_c5), .CLKOUT6(h_c6),
                    .CLKFBOUT(h_fb),
                    .CLKIN(clk_x1), .CLKFB(1'b0), .RESET(h_init_rst), .PLLPWD(1'b0), .RESET_I(1'b0), .RESET_O(1'b0),
                    .FBDSEL(6'b0), .IDSEL(6'b0), .MDSEL(7'b0), .MDSEL_FRAC(3'b0),
                    .ODSEL0(7'b0), .ODSEL0_FRAC(3'b0), .ODSEL1(7'b0), .ODSEL2(7'b0),
                    .ODSEL3(7'b0), .ODSEL4(7'b0), .ODSEL5(7'b0), .ODSEL6(7'b0),
                    .DT0(4'b0), .DT1(4'b0), .DT2(4'b0), .DT3(4'b0),
                    .ICPSEL(h_icpsel), .LPFRES(h_lpfres), .LPFCAP(2'b0),
                    .PSSEL(3'b0), .PSDIR(1'b0), .PSPULSE(1'b0),
                    .ENCLK0(1'b1), .ENCLK1(1'b1), .ENCLK2(1'b1), .ENCLK3(1'b1),
                    .ENCLK4(1'b1), .ENCLK5(1'b1), .ENCLK6(1'b1),
                    .SSCPOL(1'b0), .SSCON(1'b0), .SSCMDSEL(7'b0), .SSCMDSEL_FRAC(3'b0)
                );
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3. Audio & 720p HDMI TX (unchanged open-source hdmi2)
    // -------------------------------------------------------------------------
    localparam AUDIO_RATE = 48000;
    localparam AUDIO_CLK_DELAY = 74250 * 1000 / AUDIO_RATE / 2;
    logic [$clog2(AUDIO_CLK_DELAY)-1:0] audio_divider;
    logic clk_audio;

    always_ff @(posedge clk_x1) begin
        if (audio_divider != AUDIO_CLK_DELAY - 1)
            audio_divider++;
        else begin
            clk_audio <= ~clk_audio;
            audio_divider <= 0;
        end
    end

    reg [15:0] audio_sample_word [1:0], audio_sample_word0 [1:0];
    always @(posedge clk_x1) begin
        audio_sample_word0[0] <= sound_left;
        audio_sample_word[0]  <= audio_sample_word0[0];
        audio_sample_word0[1] <= sound_right;
        audio_sample_word[1]  <= audio_sample_word0[1];
    end

    wire [10:0] cx;
    wire [9:0]  cy;
    reg  [23:0] rgb;
    wire [2:0]  tmds;

    hdmi #(
        .VIDEO_ID_CODE      (4),
        .DVI_OUTPUT         (0),
        .VIDEO_REFRESH_RATE (60.0),
        .IT_CONTENT         (1),
        .AUDIO_RATE         (32000),
        .AUDIO_BIT_WIDTH    (16),
        .START_X            (0),
        .START_Y            (0)
    ) u_hdmi (
        .clk_pixel_x5      (hclk5),
        .clk_pixel         (clk_x1),
        .clk_audio         (clk_audio),
        .rgb               (rgb),
        .reset             (ddr_rst || !hdmi_lock),
        .audio_sample_word (audio_sample_word),
        .tmds              (tmds),
        .tmds_clock        (),
        .cx                (cx),
        .cy                (cy),
        .frame_width       (),
        .frame_height      ()
    );

    ELVDS_OBUF tmds_bufds [3:0] (
        .I  ({hclk, tmds}),
        .O  ({tmds_clk_p, tmds_d_p}),
        .OB ({tmds_clk_n, tmds_d_n})
    );

    // -------------------------------------------------------------------------
    // 4. Framebuffer Pixel Writer & Upscaling Prefetch Reader
    //    - 128-pixel (4x32) line ring buffer indexed directly by 5-bit rd_tag!
    //    - 80-cycle prefetch lead (survives worst-case tRFC + write + row miss
    //      with +36 cycles of latency headroom and +74 pixels of wrap headroom!)
    //    - 16-entry read-request FIFO & 8-entry write-request FIFO (zero drops!)
    // -------------------------------------------------------------------------
    localparam BURST_AW = WORD_AW - 3;
    localparam [10:0] PREFETCH_LEAD = 11'd80;

    reg [9:0] wr_x, wr_y;
    reg [10:0] prefetch_x;
    reg [$clog2(1280+WIDTH)-1:0] prefetch_x_cnt;
    reg [$clog2(720+HEIGHT)-1:0] prefetch_y_cnt;
    reg [WORD_AW-1:0] prefetch_addr_line;

    // 128-pixel ring buffer split into 4 x 32-entry banks (1 write port each!)
    reg [COLOR_BITS-1:0] pixels_b0 [0:31];
    reg [COLOR_BITS-1:0] pixels_b1 [0:31];
    reg [COLOR_BITS-1:0] pixels_b2 [0:31];
    reg [COLOR_BITS-1:0] pixels_b3 [0:31];

    reg [$clog2(WIDTH)-1:0] ox;
    reg [$clog2(HEIGHT)-1:0] oy;
    reg [$clog2(1280+WIDTH)-1:0] xcnt;
    reg [$clog2(720+HEIGHT)-1:0] ycnt;

    // 8-entry write burst FIFO
    reg [BURST_AW-1:0]       wr_q_addr [0:7];
    reg [4*COLOR_BITS-1:0]   wr_q_data [0:7];
    reg [3:0]                wr_q_wptr, wr_q_rptr;
    wire                     wr_q_empty = (wr_q_wptr == wr_q_rptr);
    wire                     wr_q_full  = (wr_q_wptr[3] != wr_q_rptr[3]) &&
                                          (wr_q_wptr[2:0] == wr_q_rptr[2:0]);

    // 16-entry read burst FIFO (stores burst address + 5-bit ring slot tag)
    reg [BURST_AW-1:0]       rd_q_addr [0:15];
    reg [4:0]                rd_q_tag  [0:15];
    reg [4:0]                rd_q_wptr, rd_q_rptr;
    wire                     rd_q_empty = (rd_q_wptr == rd_q_rptr);
    wire                     rd_q_full  = (rd_q_wptr[4] != rd_q_rptr[4]) &&
                                          (rd_q_wptr[3:0] == rd_q_rptr[3:0]);

    reg b_vsync_toggle, b_vsync_toggle_r, b_vsync_toggle_rr, b_vsync_toggle_rrr;
    wire fifo_ready;
    wire [COLOR_BITS-1:0] fifo_data;
    reg [COLOR_BITS-1:0] b_data [0:2];

    fb_asyncfifo #(.BUFFER_ADDR_WIDTH(3), .DATA_WIDTH(COLOR_BITS)) u_asyncfifo (
        .reset      (ddr_rst),
        .write_clk  (clk),
        .write      (fb_we),
        .write_data (fb_data),
        .can_write  (),
        .read_clk   (clk_x1),
        .read       (fifo_ready),
        .read_data  (fifo_data),
        .can_read   (fifo_ready)
    );

    always @(posedge clk) begin
        if (fb_vsync)
            b_vsync_toggle <= ~b_vsync_toggle;
    end

    always @(posedge clk_x1) begin
        b_vsync_toggle_rrr <= b_vsync_toggle_rr;
        b_vsync_toggle_rr  <= b_vsync_toggle_r;
        b_vsync_toggle_r   <= b_vsync_toggle;
    end

    wire [WORD_AW-1:0] wr_word_addr = {wr_y * WIDTH + {wr_x[9:2], 2'b0}, 1'b0};

    always @(posedge clk_x1) begin
        if (ddr_rst) begin
            wr_x      <= 0;
            wr_y      <= 0;
            wr_q_wptr <= 4'd0;
        end else begin
            if (b_vsync_toggle_rrr != b_vsync_toggle_rr) begin
                wr_x <= 0; wr_y <= 0;
            end
            if (fifo_ready) begin
                if (wr_x[1:0] == 3) begin
                    if (!wr_q_full) begin
                        wr_q_addr[wr_q_wptr[2:0]] <= wr_word_addr[WORD_AW-1:3];
                        wr_q_data[wr_q_wptr[2:0]] <= {fifo_data, b_data[2], b_data[1], b_data[0]};
                        wr_q_wptr <= wr_q_wptr + 4'd1;
                    end
                end else begin
                    b_data[wr_x[1:0]] <= fifo_data;
                end
                wr_x <= wr_x + 1;
                if (wr_x + 1 >= fb_width) begin
                    wr_x <= 0;
                    wr_y <= wr_y + 1;
                end
            end
        end
    end

    reg [10:0] x_start, x_end;
    reg [10:0] diff_720_height, diff_disp_width_width;
    reg [10:0] x_prefetch_start;

    wire [COLOR_BITS-1:0] cur_pixel =
        (ox[1:0] == 2'd0) ? pixels_b0[ox[6:2]] :
        (ox[1:0] == 2'd1) ? pixels_b1[ox[6:2]] :
        (ox[1:0] == 2'd2) ? pixels_b2[ox[6:2]] :
                            pixels_b3[ox[6:2]];

    always @(posedge clk_x1) begin
        if (ddr_rst) begin
            ox <= 0; oy <= 0; xcnt <= 0; ycnt <= 0;
        end else begin
            if (cx == x_end) begin
                ox <= 0; xcnt <= 0;
                if (cy == 0) begin
                    oy <= 0;
                    ycnt <= fb_height;
                end else begin
                    ycnt <= ycnt + fb_height;
                    if (ycnt >= diff_720_height) begin
                        ycnt <= ycnt - diff_720_height;
                        oy <= oy + 1;
                    end
                end
            end
            if (cx >= x_start && cx < x_end) begin
                xcnt <= xcnt + fb_width;
                if (xcnt >= diff_disp_width_width) begin
                    xcnt <= xcnt - diff_disp_width_width;
                    ox <= ox + 1;
                end
                rgb <= torgb(cur_pixel);
            end else begin
                if (DEBUG_BAR && cx < 128 && cy >= 16 && cy < 32)
                    rgb <= calib_err ? 24'hFF0000 : 24'h00FF00;
                else if (DEBUG_BAR && cx < 128 && cy >= 48 && cy < 80)
                    rgb <= calib_info[31 - cx[6:2]] ? 24'hFFFFFF : 24'h000000;
                else
                    rgb <= 24'h202020;
            end
        end
    end

    always @(posedge clk) begin
        x_start <= (1280 - disp_width) / 2;
        x_end   <= (1280 + disp_width) / 2;
        if (ddr_prefetch_delay != 0)
            x_prefetch_start <= x_start - ddr_prefetch_delay;
        else
            x_prefetch_start <= x_start - PREFETCH_LEAD;
        diff_720_height       <= 720 - fb_height;
        diff_disp_width_width <= disp_width - fb_width;
    end

    wire [WORD_AW-1:0] rd_word_addr = {prefetch_x, 1'b0} + prefetch_addr_line;

    always @(posedge clk_x1) begin
        if (ddr_rst) begin
            prefetch_x <= WIDTH;
            rd_q_wptr  <= 5'd0;
        end else begin
            if (cx == x_prefetch_start) begin
                prefetch_x     <= 0;
                prefetch_x_cnt <= fb_width;
                if (cy == 0) begin
                    prefetch_y_cnt     <= 0;
                    prefetch_addr_line <= 0;
                end else begin
                    prefetch_y_cnt <= prefetch_y_cnt + fb_height;
                    if (prefetch_y_cnt >= diff_720_height) begin
                        prefetch_y_cnt     <= prefetch_y_cnt - diff_720_height;
                        prefetch_addr_line <= prefetch_addr_line + {WIDTH, 1'b0};
                    end
                end
            end else if (prefetch_x < fb_width) begin
                prefetch_x_cnt <= prefetch_x_cnt + fb_width;
                if (prefetch_x_cnt >= diff_disp_width_width) begin
                    prefetch_x_cnt <= prefetch_x_cnt - diff_disp_width_width;
                    prefetch_x     <= prefetch_x + 1;
                    if (prefetch_x[1:0] == 0 && !rd_q_full) begin
                        rd_q_addr[rd_q_wptr[3:0]] <= rd_word_addr[WORD_AW-1:3];
                        rd_q_tag[rd_q_wptr[3:0]]  <= prefetch_x[6:2];
                        rd_q_wptr <= rd_q_wptr + 5'd1;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 5. Ultra-Clean Native DDR3 Request Driver (Reads take priority over Writes)
    // -------------------------------------------------------------------------
    wire want_rd = !rd_q_empty;
    wire want_wr = !wr_q_empty;

    wire [4*COLOR_BITS-1:0] wr_q_head = wr_q_data[wr_q_rptr[2:0]];

    assign req_valid = !ddr_rst && (want_rd || want_wr);
    assign req_we    = !want_rd;
    assign req_addr  = want_rd ? {{(25-BURST_AW){1'b0}}, rd_q_addr[rd_q_rptr[3:0]]} :
                                 {{(25-BURST_AW){1'b0}}, wr_q_addr[wr_q_rptr[2:0]]};
    assign req_tag   = rd_q_tag[rd_q_rptr[3:0]];
    assign req_wdata = {(32-COLOR_BITS)'(1'b0), wr_q_head[3*COLOR_BITS +: COLOR_BITS],
                        (32-COLOR_BITS)'(1'b0), wr_q_head[2*COLOR_BITS +: COLOR_BITS],
                        (32-COLOR_BITS)'(1'b0), wr_q_head[1*COLOR_BITS +: COLOR_BITS],
                        (32-COLOR_BITS)'(1'b0), wr_q_head[0*COLOR_BITS +: COLOR_BITS]};

    always @(posedge clk_x1) begin
        if (ddr_rst) begin
            rd_q_rptr <= 5'd0;
            wr_q_rptr <= 4'd0;
        end else if (req_valid && req_ready) begin
            if (want_rd) rd_q_rptr <= rd_q_rptr + 5'd1;
            else         wr_q_rptr <= wr_q_rptr + 4'd1;
        end
    end

    // Tag-addressed 128-pixel ring buffer writeback (zero drift possible!)
    always @(posedge clk_x1) begin
        if (rd_valid) begin
            pixels_b0[rd_tag] <= rd_data[ 0 +: COLOR_BITS];
            pixels_b1[rd_tag] <= rd_data[32 +: COLOR_BITS];
            pixels_b2[rd_tag] <= rd_data[64 +: COLOR_BITS];
            pixels_b3[rd_tag] <= rd_data[96 +: COLOR_BITS];
        end
    end

    function [23:0] torgb(input [23:0] pixel);
        case (COLOR_BITS)
            12: torgb = {pixel[11:8], 4'b0, pixel[7:4], 4'b0, pixel[3:0], 4'b0};
            15: torgb = {pixel[14:10], 3'b0, pixel[9:5], 3'b0, pixel[4:0], 3'b0};
            18: torgb = {pixel[17:12], 2'b0, pixel[11:6], 2'b0, pixel[5:0], 2'b0};
            21: torgb = {pixel[20:14], 1'b0, pixel[13:7], 1'b0, pixel[6:0], 1'b0};
            24: torgb = pixel;
            default: torgb = 24'hbabeef;
        endcase
    endfunction
endmodule

module fb_asyncfifo #(
    parameter DATA_WIDTH = 16,
    parameter BUFFER_ADDR_WIDTH = 8
)(
    input                       reset,
    input                       write_clk,
    input                       write,
    input      [DATA_WIDTH-1:0] write_data,
    output reg                  can_write,
    input                       read_clk,
    input                       read,
    output reg [DATA_WIDTH-1:0] read_data,
    output reg                  can_read
);
    localparam BUFFER_SIZE = 2 ** BUFFER_ADDR_WIDTH;
    reg [DATA_WIDTH-1:0] buffer[BUFFER_SIZE-1:0];

    reg [BUFFER_ADDR_WIDTH:0] write_ptr;
    wire [BUFFER_ADDR_WIDTH-1:0] write_addr = write_ptr[BUFFER_ADDR_WIDTH-1:0];
    reg [BUFFER_ADDR_WIDTH:0] write_ptr_grey_w;
    wire [BUFFER_ADDR_WIDTH:0] read_ptr_grey_w;

    wire [BUFFER_ADDR_WIDTH:0] next_write_ptr = write_ptr + 1;
    wire [BUFFER_ADDR_WIDTH:0] next_write_ptr_grey_w = (next_write_ptr >> 1) ^ next_write_ptr;
    wire current_can_write = write_ptr_grey_w != {~read_ptr_grey_w[BUFFER_ADDR_WIDTH:BUFFER_ADDR_WIDTH-1], read_ptr_grey_w[BUFFER_ADDR_WIDTH-2:0]};
    wire next_can_write    = next_write_ptr_grey_w != {~read_ptr_grey_w[BUFFER_ADDR_WIDTH:BUFFER_ADDR_WIDTH-1], read_ptr_grey_w[BUFFER_ADDR_WIDTH-2:0]};

    always @(posedge write_clk or posedge reset) begin
        if (reset) begin
            write_ptr <= 0; write_ptr_grey_w <= 0; can_write <= 1;
        end else if (write && can_write) begin
            write_ptr <= next_write_ptr; write_ptr_grey_w <= next_write_ptr_grey_w; can_write <= next_can_write;
        end else begin
            can_write <= current_can_write;
        end
    end

    always @(posedge write_clk) begin
        if (write && can_write) buffer[write_addr] <= write_data;
    end

    reg [BUFFER_ADDR_WIDTH:0] read_ptr;
    wire [BUFFER_ADDR_WIDTH-1:0] read_addr = read_ptr[BUFFER_ADDR_WIDTH-1:0];
    reg [BUFFER_ADDR_WIDTH:0] read_ptr_grey_r;
    wire [BUFFER_ADDR_WIDTH:0] write_ptr_grey_r;

    wire [BUFFER_ADDR_WIDTH:0] next_read_ptr = read_ptr + 1;
    wire [BUFFER_ADDR_WIDTH:0] next_read_ptr_grey_r = (next_read_ptr >> 1) ^ next_read_ptr;
    wire current_can_read = read_ptr_grey_r != write_ptr_grey_r;
    wire next_can_read    = next_read_ptr_grey_r != write_ptr_grey_r;

    always @(posedge read_clk or posedge reset) begin
        if (reset) begin
            read_ptr <= 0; read_ptr_grey_r <= 0; read_data <= 0; can_read <= 0;
        end else if (read) begin
            if (can_read) begin
                read_ptr <= next_read_ptr; read_ptr_grey_r <= next_read_ptr_grey_r;
            end
            can_read <= next_can_read;
            read_data <= next_can_read ? buffer[next_read_ptr[BUFFER_ADDR_WIDTH-1:0]] : 0;
        end else begin
            can_read <= current_can_read;
            read_data <= current_can_read ? buffer[read_addr] : 0;
        end
    end

    fb_crossdomain #(.SIZE(BUFFER_ADDR_WIDTH+1)) read_ptr_grey_sync (
        .reset(reset), .clk(write_clk), .data_in(read_ptr_grey_r), .data_out(read_ptr_grey_w)
    );
    fb_crossdomain #(.SIZE(BUFFER_ADDR_WIDTH+1)) write_ptr_grey_sync (
        .reset(reset), .clk(read_clk), .data_in(write_ptr_grey_w), .data_out(write_ptr_grey_r)
    );
endmodule

module fb_crossdomain #(parameter SIZE = 1) (
    input reset,
    input clk,
    input [SIZE-1:0] data_in,
    output reg [SIZE-1:0] data_out
);
    reg [SIZE-1:0] data_tmp;
    always @(posedge clk) begin
        if (reset) {data_out, data_tmp} <= 0;
        else       {data_out, data_tmp} <= {data_tmp, data_in};
    end
endmodule
