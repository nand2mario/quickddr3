// =============================================================================
// QuickDDR3 720p60 HDMI Framebuffer Demo (Shared across 20K, 60K, 138K)
// =============================================================================
// Renders a smooth 640x480 RGB666 animated scene into DDR3 (297 MHz / 74.25 MHz)
// and displays it upscaled to 720p60 HDMI via QuickDDR3 (zero Gowin DDR3 IP).
//
// Scenes (auto-switches every ~10 s, or press KEY to toggle immediately):
//   Scene 0: Smooth 4-wave Demoscene Neon Plasma + 2 Glossy 3D Orbs
//   Scene 1: Outrun Synthwave Sunset + Scrolling Perspective Grid
// =============================================================================

`timescale 1ns/1ps

module fb_demo_top #(
    parameter PHY_FAMILY = "GW5A",
    parameter PLL_TYPE   = "PLLA",
    parameter DEBUG_BAR  = 0
)(
    input               clk_g,
    input               key,
    output  [7:0]       leds,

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
    // Reset & 27 MHz reference PLL
    // -------------------------------------------------------------------------
    reg        rst_n   = 1'b0;
    reg [15:0] rst_cnt = 16'hFFFF;
    always @(posedge clk_g) begin
        if (rst_cnt != 16'd0) rst_cnt <= rst_cnt - 16'd1;
        else                  rst_n   <= 1'b1;
    end

    wire clk_27, pll_lock_27;
    wire clk_x1, ddr_rst, init_calib_complete;

    generate
        if (PHY_FAMILY == "GW2A") begin : g_p27_gw2a
            // Tang Primer 20K already has a 27 MHz crystal directly on clk_g
            assign clk_27      = clk_g;
            assign pll_lock_27 = rst_n;
        end else begin : g_p27_gw5a
            pll_50_to_27 #(
                .PLL_TYPE (PLL_TYPE)
            ) u_pll_27 (
                .clkin   (clk_g),
                .rst_n   (rst_n),
                .clkout0 (clk_27),
                .lock    (pll_lock_27)
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Quarter-wave 64-entry -> full 256-entry unsigned sine LUT [0..255]
    // -------------------------------------------------------------------------
    function [7:0] qsin;
        input [5:0] idx;
        begin
            case (idx)
                6'd0:  qsin = 8'd0;   6'd1:  qsin = 8'd3;   6'd2:  qsin = 8'd6;   6'd3:  qsin = 8'd9;
                6'd4:  qsin = 8'd12;  6'd5:  qsin = 8'd16;  6'd6:  qsin = 8'd19;  6'd7:  qsin = 8'd22;
                6'd8:  qsin = 8'd25;  6'd9:  qsin = 8'd28;  6'd10: qsin = 8'd31;  6'd11: qsin = 8'd34;
                6'd12: qsin = 8'd37;  6'd13: qsin = 8'd40;  6'd14: qsin = 8'd43;  6'd15: qsin = 8'd46;
                6'd16: qsin = 8'd49;  6'd17: qsin = 8'd52;  6'd18: qsin = 8'd55;  6'd19: qsin = 8'd57;
                6'd20: qsin = 8'd60;  6'd21: qsin = 8'd63;  6'd22: qsin = 8'd66;  6'd23: qsin = 8'd68;
                6'd24: qsin = 8'd71;  6'd25: qsin = 8'd73;  6'd26: qsin = 8'd76;  6'd27: qsin = 8'd78;
                6'd28: qsin = 8'd81;  6'd29: qsin = 8'd83;  6'd30: qsin = 8'd85;  6'd31: qsin = 8'd88;
                6'd32: qsin = 8'd90;  6'd33: qsin = 8'd92;  6'd34: qsin = 8'd94;  6'd35: qsin = 8'd96;
                6'd36: qsin = 8'd98;  6'd37: qsin = 8'd100; 6'd38: qsin = 8'd102; 6'd39: qsin = 8'd104;
                6'd40: qsin = 8'd106; 6'd41: qsin = 8'd107; 6'd42: qsin = 8'd109; 6'd43: qsin = 8'd111;
                6'd44: qsin = 8'd112; 6'd45: qsin = 8'd113; 6'd46: qsin = 8'd115; 6'd47: qsin = 8'd116;
                6'd48: qsin = 8'd117; 6'd49: qsin = 8'd118; 6'd50: qsin = 8'd119; 6'd51: qsin = 8'd120;
                6'd52: qsin = 8'd121; 6'd53: qsin = 8'd122; 6'd54: qsin = 8'd123; 6'd55: qsin = 8'd124;
                6'd56: qsin = 8'd124; 6'd57: qsin = 8'd125; 6'd58: qsin = 8'd125; 6'd59: qsin = 8'd126;
                6'd60: qsin = 8'd126; 6'd61: qsin = 8'd126; 6'd62: qsin = 8'd127; 6'd63: qsin = 8'd127;
            endcase
        end
    endfunction

    function [7:0] sin256;
        input [7:0] a;
        reg [5:0] q;
        reg [7:0] mag;
        begin
            q   = a[6] ? (6'd63 - a[5:0]) : a[5:0];
            mag = qsin(q);
            sin256 = a[7] ? (8'd128 - mag) : (8'd128 + mag);
        end
    endfunction

    function [8:0] inv_z_lut;
        input [7:0] gz;
        begin
            case (gz)
                8'd0: inv_z_lut = 9'd384; 8'd1: inv_z_lut = 9'd361; 8'd2: inv_z_lut = 9'd341; 8'd3: inv_z_lut = 9'd323; 8'd4: inv_z_lut = 9'd307; 8'd5: inv_z_lut = 9'd293;
                8'd6: inv_z_lut = 9'd279; 8'd7: inv_z_lut = 9'd267; 8'd8: inv_z_lut = 9'd256; 8'd9: inv_z_lut = 9'd246; 8'd10: inv_z_lut = 9'd236; 8'd11: inv_z_lut = 9'd228;
                8'd12: inv_z_lut = 9'd219; 8'd13: inv_z_lut = 9'd212; 8'd14: inv_z_lut = 9'd205; 8'd15: inv_z_lut = 9'd198; 8'd16: inv_z_lut = 9'd192; 8'd17: inv_z_lut = 9'd186;
                8'd18: inv_z_lut = 9'd181; 8'd19: inv_z_lut = 9'd176; 8'd20: inv_z_lut = 9'd171; 8'd21: inv_z_lut = 9'd166; 8'd22: inv_z_lut = 9'd162; 8'd23: inv_z_lut = 9'd158;
                8'd24: inv_z_lut = 9'd154; 8'd25: inv_z_lut = 9'd150; 8'd26: inv_z_lut = 9'd146; 8'd27: inv_z_lut = 9'd143; 8'd28: inv_z_lut = 9'd140; 8'd29: inv_z_lut = 9'd137;
                8'd30: inv_z_lut = 9'd134; 8'd31: inv_z_lut = 9'd131; 8'd32: inv_z_lut = 9'd128; 8'd33: inv_z_lut = 9'd125; 8'd34: inv_z_lut = 9'd123; 8'd35: inv_z_lut = 9'd120;
                8'd36: inv_z_lut = 9'd118; 8'd37: inv_z_lut = 9'd116; 8'd38: inv_z_lut = 9'd114; 8'd39: inv_z_lut = 9'd112; 8'd40: inv_z_lut = 9'd110; 8'd41: inv_z_lut = 9'd108;
                8'd42: inv_z_lut = 9'd106; 8'd43: inv_z_lut = 9'd104; 8'd44: inv_z_lut = 9'd102; 8'd45: inv_z_lut = 9'd101; 8'd46: inv_z_lut = 9'd99; 8'd47: inv_z_lut = 9'd98;
                8'd48: inv_z_lut = 9'd96; 8'd49: inv_z_lut = 9'd95; 8'd50: inv_z_lut = 9'd93; 8'd51: inv_z_lut = 9'd92; 8'd52: inv_z_lut = 9'd90; 8'd53: inv_z_lut = 9'd89;
                8'd54: inv_z_lut = 9'd88; 8'd55: inv_z_lut = 9'd87; 8'd56: inv_z_lut = 9'd85; 8'd57: inv_z_lut = 9'd84; 8'd58: inv_z_lut = 9'd83; 8'd59: inv_z_lut = 9'd82;
                8'd60: inv_z_lut = 9'd81; 8'd61: inv_z_lut = 9'd80; 8'd62: inv_z_lut = 9'd79; 8'd63: inv_z_lut = 9'd78; 8'd64: inv_z_lut = 9'd77; 8'd65: inv_z_lut = 9'd76;
                8'd66: inv_z_lut = 9'd75; 8'd67: inv_z_lut = 9'd74; 8'd68: inv_z_lut = 9'd73; 8'd69: inv_z_lut = 9'd72; 8'd70: inv_z_lut = 9'd71; 8'd71: inv_z_lut = 9'd71;
                8'd72: inv_z_lut = 9'd70; 8'd73: inv_z_lut = 9'd69; 8'd74: inv_z_lut = 9'd68; 8'd75: inv_z_lut = 9'd68; 8'd76: inv_z_lut = 9'd67; 8'd77: inv_z_lut = 9'd66;
                8'd78: inv_z_lut = 9'd65; 8'd79: inv_z_lut = 9'd65; 8'd80: inv_z_lut = 9'd64; 8'd81: inv_z_lut = 9'd63; 8'd82: inv_z_lut = 9'd63; 8'd83: inv_z_lut = 9'd62;
                8'd84: inv_z_lut = 9'd61; 8'd85: inv_z_lut = 9'd61; 8'd86: inv_z_lut = 9'd60; 8'd87: inv_z_lut = 9'd60; 8'd88: inv_z_lut = 9'd59; 8'd89: inv_z_lut = 9'd59;
                8'd90: inv_z_lut = 9'd58; 8'd91: inv_z_lut = 9'd57; 8'd92: inv_z_lut = 9'd57; 8'd93: inv_z_lut = 9'd56; 8'd94: inv_z_lut = 9'd56; 8'd95: inv_z_lut = 9'd55;
                8'd96: inv_z_lut = 9'd55; 8'd97: inv_z_lut = 9'd54; 8'd98: inv_z_lut = 9'd54; 8'd99: inv_z_lut = 9'd53; 8'd100: inv_z_lut = 9'd53; 8'd101: inv_z_lut = 9'd53;
                8'd102: inv_z_lut = 9'd52; 8'd103: inv_z_lut = 9'd52; 8'd104: inv_z_lut = 9'd51; 8'd105: inv_z_lut = 9'd51; 8'd106: inv_z_lut = 9'd50; 8'd107: inv_z_lut = 9'd50;
                8'd108: inv_z_lut = 9'd50; 8'd109: inv_z_lut = 9'd49; 8'd110: inv_z_lut = 9'd49; 8'd111: inv_z_lut = 9'd48; 8'd112: inv_z_lut = 9'd48; 8'd113: inv_z_lut = 9'd48;
                8'd114: inv_z_lut = 9'd47; 8'd115: inv_z_lut = 9'd47; 8'd116: inv_z_lut = 9'd47; 8'd117: inv_z_lut = 9'd46; 8'd118: inv_z_lut = 9'd46; 8'd119: inv_z_lut = 9'd46;
                8'd120: inv_z_lut = 9'd45; 8'd121: inv_z_lut = 9'd45; 8'd122: inv_z_lut = 9'd45; 8'd123: inv_z_lut = 9'd44; 8'd124: inv_z_lut = 9'd44; 8'd125: inv_z_lut = 9'd44;
                8'd126: inv_z_lut = 9'd43; 8'd127: inv_z_lut = 9'd43; 8'd128: inv_z_lut = 9'd43; 8'd129: inv_z_lut = 9'd42; 8'd130: inv_z_lut = 9'd42; 8'd131: inv_z_lut = 9'd42;
                8'd132: inv_z_lut = 9'd42; 8'd133: inv_z_lut = 9'd41; 8'd134: inv_z_lut = 9'd41; 8'd135: inv_z_lut = 9'd41; 8'd136: inv_z_lut = 9'd40; 8'd137: inv_z_lut = 9'd40;
                8'd138: inv_z_lut = 9'd40; 8'd139: inv_z_lut = 9'd40; 8'd140: inv_z_lut = 9'd39; 8'd141: inv_z_lut = 9'd39; 8'd142: inv_z_lut = 9'd39; 8'd143: inv_z_lut = 9'd39;
                8'd144: inv_z_lut = 9'd38; 8'd145: inv_z_lut = 9'd38; 8'd146: inv_z_lut = 9'd38; 8'd147: inv_z_lut = 9'd38; 8'd148: inv_z_lut = 9'd37; 8'd149: inv_z_lut = 9'd37;
                8'd150: inv_z_lut = 9'd37; 8'd151: inv_z_lut = 9'd37; 8'd152: inv_z_lut = 9'd37; 8'd153: inv_z_lut = 9'd36; 8'd154: inv_z_lut = 9'd36; 8'd155: inv_z_lut = 9'd36;
                8'd156: inv_z_lut = 9'd36; 8'd157: inv_z_lut = 9'd36; 8'd158: inv_z_lut = 9'd35; 8'd159: inv_z_lut = 9'd35; 8'd160: inv_z_lut = 9'd35; 8'd161: inv_z_lut = 9'd35;
                8'd162: inv_z_lut = 9'd35; 8'd163: inv_z_lut = 9'd34; 8'd164: inv_z_lut = 9'd34; 8'd165: inv_z_lut = 9'd34; 8'd166: inv_z_lut = 9'd34; 8'd167: inv_z_lut = 9'd34;
                8'd168: inv_z_lut = 9'd33; 8'd169: inv_z_lut = 9'd33; 8'd170: inv_z_lut = 9'd33; 8'd171: inv_z_lut = 9'd33; 8'd172: inv_z_lut = 9'd33; 8'd173: inv_z_lut = 9'd33;
                8'd174: inv_z_lut = 9'd32; 8'd175: inv_z_lut = 9'd32; 8'd176: inv_z_lut = 9'd32; 8'd177: inv_z_lut = 9'd32; 8'd178: inv_z_lut = 9'd32; 8'd179: inv_z_lut = 9'd32;
                8'd180: inv_z_lut = 9'd31; 8'd181: inv_z_lut = 9'd31; 8'd182: inv_z_lut = 9'd31; 8'd183: inv_z_lut = 9'd31; 8'd184: inv_z_lut = 9'd31; 8'd185: inv_z_lut = 9'd31;
                8'd186: inv_z_lut = 9'd30; 8'd187: inv_z_lut = 9'd30; 8'd188: inv_z_lut = 9'd30; 8'd189: inv_z_lut = 9'd30; 8'd190: inv_z_lut = 9'd30; 8'd191: inv_z_lut = 9'd30;
                8'd192: inv_z_lut = 9'd30; 8'd193: inv_z_lut = 9'd29; 8'd194: inv_z_lut = 9'd29; 8'd195: inv_z_lut = 9'd29; 8'd196: inv_z_lut = 9'd29; 8'd197: inv_z_lut = 9'd29;
                8'd198: inv_z_lut = 9'd29; 8'd199: inv_z_lut = 9'd29; 8'd200: inv_z_lut = 9'd28; 8'd201: inv_z_lut = 9'd28; 8'd202: inv_z_lut = 9'd28; 8'd203: inv_z_lut = 9'd28;
                8'd204: inv_z_lut = 9'd28; 8'd205: inv_z_lut = 9'd28; 8'd206: inv_z_lut = 9'd28; 8'd207: inv_z_lut = 9'd28; 8'd208: inv_z_lut = 9'd27; 8'd209: inv_z_lut = 9'd27;
                8'd210: inv_z_lut = 9'd27; 8'd211: inv_z_lut = 9'd27; 8'd212: inv_z_lut = 9'd27; 8'd213: inv_z_lut = 9'd27; 8'd214: inv_z_lut = 9'd27; 8'd215: inv_z_lut = 9'd27;
                8'd216: inv_z_lut = 9'd26; 8'd217: inv_z_lut = 9'd26; 8'd218: inv_z_lut = 9'd26; 8'd219: inv_z_lut = 9'd26; 8'd220: inv_z_lut = 9'd26; 8'd221: inv_z_lut = 9'd26;
                default: inv_z_lut = 9'd26;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // Framebuffer Pixel Generator (50 MHz, 1 pixel / 3 cycles = ~54 fps)
    // -------------------------------------------------------------------------
    reg        fb_vsync;
    reg        s3_vsync;
    reg        fb_we;
    reg [17:0] fb_data;

    reg [1:0]  pix_div;
    reg [9:0]  px, py;
    reg [9:0]  frame_t;

    // Scene toggle: auto-switches every ~10 seconds (540 frames @ 54 fps) + KEY immediate toggle
    reg        scene_sel = 1'b1;
    reg [9:0]  scene_cnt = 10'd0;
    reg [2:0]  key_sync  = 3'b111;
    reg [19:0] key_deb   = 20'd0;
    localparam [1:0] PIX_DIV_MAX   = (PHY_FAMILY == "GW2A") ? 2'd1  : 2'd2;   // 27/2=44fps vs 50/3=54fps
    localparam [9:0] SCENE_FRAMES  = (PHY_FAMILY == "GW2A") ? 10'd439 : 10'd539; // ~10s per scene
    wire       frame_end = (pix_div == PIX_DIV_MAX) && (px == 10'd639) && (py == 10'd479);

    always @(posedge clk_g) begin
        key_sync <= {key_sync[1:0], key};
        if (key_deb != 20'd0)
            key_deb <= key_deb - 20'd1;

        if (ddr_rst) begin
            scene_cnt <= 10'd0;
        end else if (key_deb == 20'd0 && key_sync[2] && !key_sync[1]) begin
            scene_sel <= ~scene_sel;
            scene_cnt <= 10'd0;
            key_deb   <= 20'hFFFFF;
        end else if (frame_end) begin
            if (scene_cnt == SCENE_FRAMES) begin
                scene_sel <= ~scene_sel;
                scene_cnt <= 10'd0;
            end else begin
                scene_cnt <= scene_cnt + 10'd1;
            end
        end
    end

    // Orbiting centers for 2 glossy 3D spheres (updated once per frame)
    wire [7:0] s1x_s = sin256(frame_t[7:0]);
    wire [7:0] s1y_s = sin256({frame_t[6:0], 1'b0} + 8'd40);
    wire [7:0] s2x_s = sin256(frame_t[7:0] + 8'd110);
    wire [7:0] s2y_s = sin256(frame_t[7:0] + 8'd180);

    reg [9:0] orb1_x, orb1_y, orb2_x, orb2_y;

    // Pipeline stage 1: coordinates, waves, sphere deltas, smooth inv_z
    reg        s1_vld, s1_vsync;
    reg [9:0]  s1_x, s1_y;
    reg [7:0]  s1_w1, s1_w2, s1_w3, s1_w4;
    reg signed [10:0] s1_dx1, s1_dy1, s1_dx2, s1_dy2;
    reg [8:0]  s1_inv_z, s1_inv_z_prev;

    // Pipeline stage 2: plasma RGB + sphere distance squared + synthwave terms
    reg        s2_vld, s2_vsync;
    reg [9:0]  s2_x, s2_y;
    reg [7:0]  s2_pval;
    reg [20:0] s2_d1_sq, s2_d2_sq;
    reg [20:0] s2_h1_sq, s2_h2_sq; // specular highlight offset distance squared
    reg [8:0]  s2_inv_z, s2_inv_z_prev;
    reg [18:0] s2_persp;

    // Helper: fast octagon distance approximation for ripple center
    wire signed [10:0] rx_d = $signed({1'b0, px}) - $signed({1'b0, orb1_x});
    wire signed [10:0] ry_d = $signed({1'b0, py}) - $signed({1'b0, orb1_y});
    wire [9:0] r_ax = rx_d[10] ? (-rx_d[9:0]) : rx_d[9:0];
    wire [9:0] r_ay = ry_d[10] ? (-ry_d[9:0]) : ry_d[9:0];
    wire [9:0] r_max = (r_ax > r_ay) ? r_ax : r_ay;
    wire [9:0] r_min = (r_ax > r_ay) ? r_ay : r_ax;
    wire [10:0] r_dist = {1'b0, r_max} + {2'b0, r_min[9:1]};

    always @(posedge clk_g) begin
        if (ddr_rst) begin
            pix_div  <= 2'd0;
            px       <= 10'd0;
            py       <= 10'd0;
            frame_t  <= 10'd0;
            orb1_x   <= 10'd220;
            orb1_y   <= 10'd200;
            orb2_x   <= 10'd420;
            orb2_y   <= 10'd280;
            s1_vld   <= 1'b0;
            s1_vsync <= 1'b0;
            s2_vld   <= 1'b0;
            s2_vsync <= 1'b0;
            s3_vsync <= 1'b0;
            fb_we    <= 1'b0;
            fb_vsync <= 1'b0;
            fb_data  <= 18'd0;
        end else begin
            // Stage 0: pixel sweep (1 pixel every 2 cycles @ 27 MHz = 44 fps, or 3 cycles @ 50 MHz = 54 fps)
            s1_vld   <= 1'b0;
            s1_vsync <= 1'b0;
            if (pix_div == PIX_DIV_MAX) begin
                pix_div  <= 2'd0;
                s1_vld   <= 1'b1;
                s1_x     <= px;
                s1_y     <= py;
                s1_w1    <= sin256(px[8:1] + {frame_t[6:0], 1'b0});
                s1_w2    <= sin256(py[8:1] - frame_t[7:0]);
                s1_w3    <= sin256((px[9:2] + py[9:2]) + frame_t[7:0]);
                s1_w4    <= sin256(r_dist[8:1] - {frame_t[5:0], 2'b00});
                s1_dx1   <= $signed({1'b0, px}) - $signed({1'b0, orb1_x});
                s1_dy1   <= $signed({1'b0, py}) - $signed({1'b0, orb1_y});
                s1_dx2   <= $signed({1'b0, px}) - $signed({1'b0, orb2_x});
                s1_dy2   <= $signed({1'b0, py}) - $signed({1'b0, orb2_y});
                s1_inv_z      <= (py >= 10'd260) ? inv_z_lut(py - 10'd260) : 9'd384;
                s1_inv_z_prev <= (py >  10'd260) ? inv_z_lut(py - 10'd261) : 9'd384;

                if (px == 10'd639) begin
                    px <= 10'd0;
                    if (py == 10'd479) begin
                        py       <= 10'd0;
                        s1_vsync <= 1'b1;
                        frame_t  <= frame_t + 10'd1;
                        orb1_x   <= 10'd140 + {1'b0, s1x_s, 1'b0} - {2'b0, s1x_s[7:1]}; // ~140..520
                        orb1_y   <= 10'd110 + {2'b0, s1y_s};                            // 110..365
                        orb2_x   <= 10'd140 + {1'b0, s2x_s, 1'b0} - {2'b0, s2x_s[7:1]};
                        orb2_y   <= 10'd110 + {2'b0, s2y_s};
                    end else begin
                        py <= py + 10'd1;
                    end
                end else begin
                    px <= px + 10'd1;
                end
            end else begin
                pix_div <= pix_div + 2'd1;
            end

            // Stage 1 -> Stage 2: sum plasma waves & compute sphere distances
            s2_vld   <= s1_vld;
            s2_vsync <= s1_vsync;
            s2_x     <= s1_x;
            s2_y     <= s1_y;
            begin : b_s2
                reg [9:0] wsum;
                reg signed [10:0] hx1, hy1, hx2, hy2;
                wsum     = {2'b0, s1_w1} + {2'b0, s1_w2} + {2'b0, s1_w3} + {2'b0, s1_w4};
                s2_pval  <= wsum[9:2] + frame_t[7:0];
                s2_d1_sq <= s1_dx1 * s1_dx1 + s1_dy1 * s1_dy1;
                s2_d2_sq <= s1_dx2 * s1_dx2 + s1_dy2 * s1_dy2;
                hx1      = s1_dx1 + 11'sd18;
                hy1      = s1_dy1 + 11'sd18;
                hx2      = s1_dx2 + 11'sd15;
                hy2      = s1_dy2 + 11'sd15;
                s2_h1_sq      <= hx1 * hx1 + hy1 * hy1;
                s2_h2_sq      <= hx2 * hx2 + hy2 * hy2;
                s2_inv_z      <= s1_inv_z;
                s2_inv_z_prev <= s1_inv_z_prev;
                s2_persp      <= ((s1_x >= 10'd320) ? (s1_x - 10'd320) : (10'd320 - s1_x)) * s1_inv_z;
            end

            // Stage 2 -> Output pixel (RGB666)
            // Delay fb_vsync by 1 clk_g cycle so it fires in the idle gap (fb_we==0)
            // strictly after pixel (639,479) and strictly before (0,0) of the next frame.
            fb_we    <= s2_vld;
            s3_vsync <= s2_vsync;
            fb_vsync <= s3_vsync;
            if (s2_vld) begin : b_shade
                reg [7:0] pr, pg, pb;
                reg [5:0] rr, gg, bb;
                reg [7:0] spec;
                // Smooth liquid-neon cosine palette
                pr = sin256(s2_pval);
                pg = sin256(s2_pval + 8'd85);
                pb = sin256(s2_pval + 8'd170);

                // Boost contrast slightly into deep indigo / cyan / magenta / gold
                rr = pr[7:2];
                gg = pg[7:2];
                bb = pb[7:2];

                if (!scene_sel) begin
                    // Scene 0: Neon Plasma + 2 Glossy 3D Specular Orbs
                    // Subtle scanline-free vignette frame border (4px)
                    if (s2_x < 10'd4 || s2_x >= 10'd636 || s2_y < 10'd4 || s2_y >= 10'd476) begin
                        rr = 6'd63; gg = 6'd63; bb = 6'd63;
                    end else if (s2_d1_sq < 21'd2500) begin
                        // Orb 1 (radius 50): glossy cyan-white crystal sphere
                        if (s2_d1_sq > 21'd2200) begin
                            rr = 6'd40; gg = 6'd63; bb = 6'd63; // bright fresnel rim
                        end else if (s2_h1_sq < 21'd360) begin
                            rr = 6'd63; gg = 6'd63; bb = 6'd63; // crisp specular dot
                        end else if (s2_h1_sq < 21'd1200) begin
                            rr = 6'd30 + rr[5:2];
                            gg = 6'd56;
                            bb = 6'd63;
                        end else begin
                            rr = {2'b00, rr[5:2]};
                            gg = 6'd18 + {1'b0, gg[5:1]};
                            bb = 6'd36 + {2'b00, bb[5:2]};
                        end
                    end else if (s2_d2_sq < 21'd1764) begin
                        // Orb 2 (radius 42): glossy gold-magenta sphere
                        if (s2_d2_sq > 21'd1520) begin
                            rr = 6'd63; gg = 6'd52; bb = 6'd20; // golden rim
                        end else if (s2_h2_sq < 21'd260) begin
                            rr = 6'd63; gg = 6'd63; bb = 6'd60; // specular highlight
                        end else if (s2_h2_sq < 21'd900) begin
                            rr = 6'd63;
                            gg = 6'd42 + {2'b00, gg[5:2]};
                            bb = 6'd16 + {2'b00, bb[5:2]};
                        end else begin
                            rr = 6'd36 + {2'b00, rr[5:2]};
                            gg = 6'd10 + {2'b00, gg[5:2]};
                            bb = 6'd28 + {2'b00, bb[5:2]};
                        end
                    end
                    fb_data <= {rr, gg, bb};
                end else begin
                    // Scene 1: Outrun Synthwave Sunset + Smooth Scrolling Perspective Neon Grid
                    if (s2_y < 10'd260) begin : b_sky
                        reg signed [10:0] sdx, sdy;
                        reg [20:0] sun_d2;
                        reg [5:0]  sky_r, sky_g, sky_b;
                        reg [9:0]  mtn_h;
                        reg [15:0] star_h;
                        sdx    = $signed({1'b0, s2_x}) - 11'sd320;
                        sdy    = $signed({1'b0, s2_y}) - 11'sd185;
                        sun_d2 = sdx * sdx + sdy * sdy;
                        // Deep indigo-to-magenta sunset sky
                        sky_r  = s2_y[8:3];
                        sky_g  = (s2_y > 10'd160) ? ((s2_y - 10'd160) >> 3) : 6'd2;
                        sky_b  = 6'd16 + s2_y[7:3];
                        // Layered jagged mountain silhouettes flanking the sun
                        mtn_h  = (s2_x[7] ? (10'd127 - s2_x[6:0]) : s2_x[6:0]) >> 2;
                        if (s2_x > 10'd180 && s2_x < 10'd460)
                            mtn_h = mtn_h >> 1; // lower valley in front of sun
                        // Pseudo-random star hash
                        star_h = ({6'd0, s2_x} * 16'd251 + {6'd0, s2_y} * 16'd719) ^
                                 ({s2_x[5:0], s2_y[9:0]});

                        if (s2_y >= (10'd259 - mtn_h)) begin
                            // Dark violet mountain silhouette with bright magenta ridge highlight
                            if (s2_y == (10'd259 - mtn_h)) begin
                                rr = 6'd56; gg = 6'd14; bb = 6'd63;
                            end else begin
                                rr = 6'd6;  gg = 6'd2;  bb = 6'd14;
                            end
                        end else if (sun_d2 < 21'd8100 && !(s2_y > 10'd185 && s2_y[3:2] == 2'b11)) begin
                            // Striped retro synthwave sun (golden yellow top -> hot magenta bottom)
                            rr = 6'd63;
                            gg = (s2_y < 10'd240) ? (6'd63 - ((s2_y - 10'd95) >> 2)) : 6'd6;
                            bb = (s2_y > 10'd165) ? ((s2_y - 10'd165) >> 1) : 6'd4;
                        end else if (s2_y < 10'd175 && star_h[11:0] == 12'h5A3) begin
                            rr = 6'd60; gg = 6'd60; bb = 6'd63; // crisp scattered star
                        end else begin
                            rr = sky_r; gg = sky_g; bb = sky_b;
                        end
                    end else begin : b_grid
                        reg [9:0]  gz;
                        reg [9:0]  z_cur, z_prev;
                        reg [10:0] v_mod, v_thr;
                        reg        h_line, v_line;
                        gz     = s2_y - 10'd260; // 0..219
                        // Exact per-scanline zero-crossing horizontal lines (always 1-2px crisp!)
                        z_cur  = {1'b0, s2_inv_z}      + {3'b0, frame_t[6:0]};
                        z_prev = {1'b0, s2_inv_z_prev} + {3'b0, frame_t[6:0]};
                        h_line = (gz == 10'd0) || (gz == 10'd1) || (z_cur[9:4] != z_prev[9:4]);
                        // Exact constant-pixel-width perspective radiating vertical lines!
                        v_mod  = s2_persp[10:0];
                        v_thr  = {2'b0, s2_inv_z} + {3'b0, s2_inv_z[8:1]}; // ~1.5 px wide at all depths
                        v_line = (v_mod < v_thr) || (v_mod > (11'd2047 - {3'b0, s2_inv_z[8:1]}));
                        if (gz == 10'd0 || gz == 10'd1) begin
                            rr = 6'd63; gg = 6'd52; bb = 6'd63; // bright horizon glow line
                        end else if (h_line || v_line) begin
                            rr = 6'd63; gg = 6'd16; bb = 6'd63; // crisp neon magenta grid
                        end else if (gz < 10'd16) begin
                            rr = 6'd22 - gz[3:0]; gg = 6'd4; bb = 6'd30 - gz[3:0]; // subtle horizon glow
                        end else begin
                            rr = 6'd5;  gg = 6'd0;  bb = 6'd14 + gz[7:4]; // deep violet floor
                        end
                    end
                    fb_data <= {rr, gg, bb};
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // QuickDDR3 720p60 HDMI Framebuffer
    // -------------------------------------------------------------------------
    ddr3_framebuffer #(
        .WIDTH          (640),
        .HEIGHT         (480),
        .COLOR_BITS     (18),
        .PREFETCH_DELAY (44),
        .PHY_FAMILY     (PHY_FAMILY),
        .PLL_TYPE       (PLL_TYPE),
        .DEBUG_BAR      (DEBUG_BAR)
    ) fb (
        .clk_27              (clk_27),
        .pll_lock_27         (pll_lock_27),
        .clk_g               (clk_g),
        .clk_out             (clk_x1),
        .rst_n               (rst_n),
        .ddr_rst             (ddr_rst),
        .init_calib_complete (init_calib_complete),

        .clk                 (clk_g),
        .fb_width            (11'd640),
        .fb_height           (10'd480),
        .disp_width          (11'd960),
        .fb_vsync            (fb_vsync),
        .fb_we               (fb_we),
        .fb_data             (fb_data),
        .ddr_prefetch_delay  (6'd0),
        .sound_left          (16'd0),
        .sound_right         (16'd0),

        .ddr_addr            (ddr_addr),
        .ddr_bank            (ddr_bank),
        .ddr_cs              (ddr_cs),
        .ddr_ras             (ddr_ras),
        .ddr_cas             (ddr_cas),
        .ddr_we              (ddr_we),
        .ddr_ck              (ddr_ck),
        .ddr_ck_n            (ddr_ck_n),
        .ddr_cke             (ddr_cke),
        .ddr_odt             (ddr_odt),
        .ddr_reset_n         (ddr_reset_n),
        .ddr_dm              (ddr_dm),
        .ddr_dq              (ddr_dq),
        .ddr_dqs             (ddr_dqs),
        .ddr_dqs_n           (ddr_dqs_n),

        .tmds_clk_n          (tmds_clk_n),
        .tmds_clk_p          (tmds_clk_p),
        .tmds_d_n            (tmds_d_n),
        .tmds_d_p            (tmds_d_p)
    );

    assign leds = ~{5'b0, scene_sel, ~key, init_calib_complete};
endmodule
