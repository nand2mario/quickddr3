// =============================================================================
// Vendor-Independent DDR3 JEDEC Initialization & Per-Lane MPR Eye Calibration
// =============================================================================
// Runs on clk_x1 (1:4 controller clock):
//   1. Full JEDEC POR: 210 us RST#=0, 510 us CKE=0, tXPR, MR2->MR3->MR1->MR0
//      (CL=6, CWL=5, BL8, RZQ/6 RTT_NOM & DIC), ZQCL, tDLLK (512 tCK)
//   2. Enable MR3 MPR (predefined 01010101 pattern)
//   3. Initial lock: searches 16 coarse IODELAY points x 8 IDES8.CALIB bit
//      alignments to lock all lanes to a common rd_cyc observing clean 0xAA
//   4. Full 64-point IODELAY eye sweep (4 consecutive reads per tap) with
//      periodic-alias protection (issues 1 lock-step IDES8.CALIB pulse and
//      re-sweeps if tap 0 is inside 0xAA, guaranteeing an unclipped primary eye)
//   5. Locks each lane to its eye center, exits MPR, and asserts init_done=1
// =============================================================================

`timescale 1ns/1ps

module ddr3_calib #(
    parameter ROW_BITS      = 15,
    parameter BA_BITS       = 3,
    parameter LANES         = 2,
    parameter CK_MHZ        = 400,
    parameter DENSITY_GB    = 4,
    parameter IDLY_MAX_TAP  = 255,   // 255 for GW5A, 127 for GW2A
    parameter IDLY_WAIT_CYC = 65535, // HW settling wait in clk_x1 cycles (65535 GW5A, 4096 GW2A)
    parameter SIM_FAST      = 0
)(
    input  wire                  clk,
    input  wire                  rst,

    // PHY Command Interface (active while !init_done)
    output reg                   cmd_reset_n,
    output reg  [3:0]            cmd_cke,
    output reg  [3:0]            cmd_cs_n,
    output reg  [3:0]            cmd_ras_n,
    output reg  [3:0]            cmd_cas_n,
    output reg  [3:0]            cmd_we_n,
    output reg  [3:0]            cmd_odt,
    output reg  [BA_BITS*4-1:0]  cmd_ba,
    output reg  [ROW_BITS*4-1:0] cmd_addr,

    // PHY RX Calibration Controls (owned permanently by ddr3_calib)
    output reg  [LANES*8-1:0]    idly_dq_step,
    output reg  [LANES-1:0]      idly_dq_ld,
    output reg  [LANES-1:0]      rx_calib_pulse, // 1-cycle pulse to IDES8.CALIB

    // PHY Read Data Input
    input  wire [LANES*64-1:0]   rd_dq,

    // Calibration Outputs to Core & Status
    output reg                   init_done,
    output reg                   calib_err,
    output reg  [3:0]            rd_latency,   // locked read latency in clk_x1 cycles
    output wire [31:0]           calib_info    // {l1_ctr, l0_ctr, l1_wid, l0_wid}
);
    localparam DQ_W = LANES * 8;

    // Timing counts in clk_x1 (= CK_MHZ / 4 MHz)
    localparam integer X1_PER_US   = (CK_MHZ + 3) / 4; // 100 @ 400M, 75 @ 297M
    localparam integer T_RST_LOW   = SIM_FAST ? 32 : (210 * X1_PER_US);
    localparam integer T_CKE_LOW   = SIM_FAST ? 32 : (510 * X1_PER_US);
    localparam integer T_XPR_CYC   = (DENSITY_GB >= 8) ? 40 : 32; // >= tRFC + 10ns
    localparam integer T_DLLK_CYC  = 136; // >= 512 tCK = 128 clk_x1 cycles
    localparam [16:0]  T_IDLY_WAIT = SIM_FAST ?
                                     ((IDLY_MAX_TAP <= 127) ? 17'd300 : 17'd8) :
                                     IDLY_WAIT_CYC[16:0];

    // MR0..MR3 values (CL=6, CWL=5, BL8 fixed, DLL reset, WR=6, RTT_NOM=RZQ/6)
    // Sliced from 15-bit constants so ROW_BITS=13 (1Gb) never creates zero-width replication.
    localparam [14:0] MR2_FULL  = 15'h0000;
    localparam [14:0] MR3_FULL  = 15'h0000;
    localparam [14:0] MR3_MPRF  = 15'h0004;
    localparam [14:0] MR1_FULL  = 15'h0004; // RTT_NOM=RZQ/6
    localparam [14:0] MR0_FULL  = 15'h0520; // BL8, CL=6, DLL_RST=1, WR=6
    localparam [14:0] ZQCL_FULL = 15'h0400; // A10=1

    localparam [ROW_BITS-1:0] MR2_VAL = MR2_FULL[ROW_BITS-1:0];
    localparam [ROW_BITS-1:0] MR3_OFF = MR3_FULL[ROW_BITS-1:0];
    localparam [ROW_BITS-1:0] MR3_MPR = MR3_MPRF[ROW_BITS-1:0];
    localparam [ROW_BITS-1:0] MR1_VAL = MR1_FULL[ROW_BITS-1:0];
    localparam [ROW_BITS-1:0] MR0_VAL = MR0_FULL[ROW_BITS-1:0];
    localparam [ROW_BITS-1:0] ZQCL_A  = ZQCL_FULL[ROW_BITS-1:0];

    // -------------------------------------------------------------------------
    // Per-lane MPR 0xAA evaluator (even beats 0,2,4,6 == 0x00; odd 1,3,5,7 == 0xFF)
    // -------------------------------------------------------------------------
    wire [LANES-1:0] lane_mpr_aa;
    genvar gl;
    generate
        for (gl = 0; gl < LANES; gl = gl + 1) begin : g_mpr_chk
            assign lane_mpr_aa[gl] =
                (rd_dq[(0*DQ_W + gl*8) +: 8] == 8'h00) &&
                (rd_dq[(1*DQ_W + gl*8) +: 8] == 8'hFF) &&
                (rd_dq[(2*DQ_W + gl*8) +: 8] == 8'h00) &&
                (rd_dq[(3*DQ_W + gl*8) +: 8] == 8'hFF) &&
                (rd_dq[(4*DQ_W + gl*8) +: 8] == 8'h00) &&
                (rd_dq[(5*DQ_W + gl*8) +: 8] == 8'hFF) &&
                (rd_dq[(6*DQ_W + gl*8) +: 8] == 8'h00) &&
                (rd_dq[(7*DQ_W + gl*8) +: 8] == 8'hFF);
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Calibration FSM
    // -------------------------------------------------------------------------
    localparam [3:0]
        S_POR_RST   = 4'd0,
        S_POR_CKE   = 4'd1,
        S_INIT_MRS  = 4'd2,
        S_FIND_INIT = 4'd3,
        S_SWEEP_SET = 4'd4,
        S_SWEEP_RD  = 4'd5,
        S_SWEEP_NXT = 4'd6,
        S_LOCK_MPR  = 4'd7,
        S_DONE      = 4'd8;

    reg [3:0]  st;
    reg [16:0] wait_cnt;
    reg [3:0]  sub_step;
    reg [3:0]  rd_cyc;

    reg             found_all;
    reg             reswept;
    reg             need_cyc;
    reg [3:0]       locked_cyc;
    reg [LANES-1:0] lane_ineye;
    reg [LANES-1:0] lane_tap0_aa;
    reg [LANES-1:0] rep_aa_ok;

    // Compact 1D packed vectors (6-bit sweep indices 0..63; avoids RAMREG inference)
    reg [LANES*6-1:0] lane_start_v;
    reg [LANES*6-1:0] lane_bstart_v;
    reg [LANES*6-1:0] lane_bend_v;

    reg [2:0]  find_slip;
    reg [3:0]  find_tap_sel;
    reg [5:0]  tap_idx;    // 0..63 -> physical tap = tap_idx * (2 for GW2A, 4 for GW5A)
    reg [1:0]  rep_cnt;    // 4 consecutive MPR reads per tap

    wire [7:0] find_tap_val = (IDLY_MAX_TAP <= 127) ? {1'b0, find_tap_sel, 3'b000} :
                                                      {find_tap_sel, 4'b0000};
    wire [7:0] cur_tap      = (IDLY_MAX_TAP <= 127) ? {1'b0, tap_idx, 1'b0} :
                                                      {tap_idx, 2'b00};

    // Combinational eye center & width from 6-bit (bstart, bend) indices
    wire [LANES*8-1:0] lane_ctr_tap;
    wire [LANES*8-1:0] lane_wid_tap;
    genvar gc;
    generate
        for (gc = 0; gc < LANES; gc = gc + 1) begin : g_eye_calc
            wire [5:0] bs   = lane_bstart_v[gc*6 +: 6];
            wire [5:0] be   = lane_bend_v[gc*6 +: 6];
            wire [6:0] sum7 = {1'b0, bs} + {1'b0, be};
            wire [5:0] wid6 = be - bs;
            assign lane_ctr_tap[gc*8 +: 8] = (IDLY_MAX_TAP <= 127) ? {1'b0, sum7} : {sum7, 1'b0};
            assign lane_wid_tap[gc*8 +: 8] = (IDLY_MAX_TAP <= 127) ? {1'b0, wid6, 1'b0} : {wid6, 2'b00};
        end
    endgenerate

    // Pack calib_info for diagnostics: {l1_ctr, l0_ctr, l1_wid, l0_wid}
    wire [7:0] l0_ctr = lane_ctr_tap[7:0];
    wire [7:0] l0_wid = lane_wid_tap[7:0];
    wire [7:0] l1_ctr = (LANES > 1) ? lane_ctr_tap[15:8] : 8'd0;
    wire [7:0] l1_wid = (LANES > 1) ? lane_wid_tap[15:8] : 8'd0;
    assign calib_info = {l1_ctr, l0_ctr, l1_wid, l0_wid};

    integer l;
    reg     any_err;

    always @(posedge clk) begin
        if (rst) begin
            st             <= S_POR_RST;
            wait_cnt       <= 17'd0;
            sub_step       <= 4'd0;
            rd_cyc         <= 4'd0;
            cmd_reset_n    <= 1'b1; // 1 -> 0 edge on first active cycle for Micron ddr3.sv
            cmd_cke        <= 4'b0000;
            cmd_cs_n       <= 4'b1111;
            cmd_ras_n      <= 4'b1111;
            cmd_cas_n      <= 4'b1111;
            cmd_we_n       <= 4'b1111;
            cmd_odt        <= 4'b0000;
            cmd_ba         <= {(BA_BITS*4){1'b0}};
            cmd_addr       <= {(ROW_BITS*4){1'b0}};
            idly_dq_step   <= {(LANES*8){1'b0}};
            idly_dq_ld     <= {LANES{1'b0}};
            rx_calib_pulse <= {LANES{1'b0}};
            init_done      <= 1'b0;
            calib_err      <= 1'b0;
            rd_latency     <= 4'd9;
            found_all      <= 1'b0;
            reswept        <= 1'b0;
            need_cyc       <= 1'b0;
            locked_cyc     <= 4'd8;
            lane_ineye     <= {LANES{1'b0}};
            lane_tap0_aa   <= {LANES{1'b0}};
            rep_aa_ok      <= {LANES{1'b0}};
            find_slip      <= 3'd0;
            find_tap_sel   <= 4'd0;
            tap_idx        <= 6'd0;
            rep_cnt        <= 2'd0;
            lane_start_v   <= {(LANES*6){1'b0}};
            lane_bstart_v  <= {(LANES*6){1'b0}};
            lane_bend_v    <= {(LANES*6){1'b0}};
        end else begin
            // Default: NOP, no IODELAY / CALIB strobe
            cmd_cs_n       <= 4'b1111;
            cmd_ras_n      <= 4'b1111;
            cmd_cas_n      <= 4'b1111;
            cmd_we_n       <= 4'b1111;
            cmd_odt        <= 4'b0000;
            idly_dq_ld     <= {LANES{1'b0}};
            rx_calib_pulse <= {LANES{1'b0}};

            case (st)
                // 1. Hold RESET# LOW >= 200 us with CKE LOW
                S_POR_RST: begin
                    cmd_reset_n <= 1'b0;
                    cmd_cke     <= 4'b0000;
                    if (wait_cnt == T_RST_LOW[16:0]) begin
                        cmd_reset_n <= 1'b1;
                        wait_cnt    <= 17'd0;
                        st          <= S_POR_CKE;
                    end else begin
                        wait_cnt <= wait_cnt + 17'd1;
                    end
                end

                // 2. Hold RESET# HIGH, CKE LOW >= 500 us
                S_POR_CKE: begin
                    cmd_reset_n <= 1'b1;
                    cmd_cke     <= 4'b0000;
                    if (wait_cnt == T_CKE_LOW[16:0]) begin
                        cmd_cke  <= 4'b1111;
                        wait_cnt <= T_XPR_CYC[16:0];
                        sub_step <= 4'd0;
                        st       <= S_INIT_MRS;
                    end else begin
                        wait_cnt <= wait_cnt + 17'd1;
                    end
                end

                // 3. MRS (MR2, MR3, MR1, MR0) -> ZQCL -> tDLLK -> MR3 MPR enable
                S_INIT_MRS: begin
                    cmd_cke <= 4'b1111;
                    if (wait_cnt != 17'd0) begin
                        wait_cnt <= wait_cnt - 17'd1;
                    end else begin
                        case (sub_step)
                            4'd0: begin // MR2 (CWL=5)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd2};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR2_VAL};
                                wait_cnt <= 17'd4;
                                sub_step <= 4'd1;
                            end
                            4'd1: begin // MR3 (MPR=0)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd3};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR3_OFF};
                                wait_cnt <= 17'd4;
                                sub_step <= 4'd2;
                            end
                            4'd2: begin // MR1 (DLL enable, RTT_NOM=RZQ/6)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd1};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR1_VAL};
                                wait_cnt <= 17'd4;
                                sub_step <= 4'd3;
                            end
                            4'd3: begin // MR0 (CL=6, BL8, DLL_RST=1, WR=6)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd0};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR0_VAL};
                                wait_cnt <= 17'd4;
                                sub_step <= 4'd4;
                            end
                            4'd4: begin // ZQCL (A10=1)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1111; cmd_cas_n <= 4'b1111; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {(BA_BITS*4){1'b0}};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, ZQCL_A};
                                wait_cnt <= T_DLLK_CYC[16:0];
                                sub_step <= 4'd5;
                            end
                            4'd5: begin // MR3 (Enable MPR predefined 01010101)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd3};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR3_MPR};
                                wait_cnt <= 17'd4;
                                sub_step <= 4'd6;
                            end
                            default: begin
                                find_slip    <= 3'd0;
                                find_tap_sel <= 4'd0;
                                sub_step     <= 4'd0;
                                st           <= S_FIND_INIT;
                            end
                        endcase
                    end
                end

                // 4. Find initial lock-step (rd_cyc, IDES8.CALIB) observing MPR 0xAA on all lanes
                S_FIND_INIT: begin
                    case (sub_step)
                        4'd0: begin
                            for (l = 0; l < LANES; l = l + 1)
                                idly_dq_step[l*8 +: 8] <= find_tap_val;
                            idly_dq_ld <= {LANES{1'b1}};
                            wait_cnt   <= T_IDLY_WAIT;
                            sub_step   <= 4'd1;
                        end
                        4'd1: begin
                            if (wait_cnt != 17'd0) begin
                                wait_cnt <= wait_cnt - 17'd1;
                            end else begin
                                // Issue MPR READ (Bank 0, Col 0)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1111; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1111;
                                cmd_ba   <= {(BA_BITS*4){1'b0}};
                                cmd_addr <= {(ROW_BITS*4){1'b0}};
                                rd_cyc   <= 4'd0;
                                sub_step <= 4'd2;
                            end
                        end
                        4'd2: begin
                            if (rd_cyc >= 4'd5 && rd_cyc <= 4'd14) begin
                                if (!found_all && (&lane_mpr_aa)) begin
                                    found_all  <= 1'b1;
                                    locked_cyc <= rd_cyc;
                                end
                            end
                            if (rd_cyc == 4'd15) begin
                                sub_step <= 4'd3;
                            end else begin
                                rd_cyc <= rd_cyc + 4'd1;
                            end
                        end
                        default: begin
                            if (found_all) begin
                                lane_bstart_v <= {(LANES*6){1'b0}};
                                lane_bend_v   <= {(LANES*6){1'b0}};
                                lane_ineye    <= {LANES{1'b0}};
                                lane_tap0_aa  <= {LANES{1'b0}};
                                need_cyc      <= 1'b0;
                                tap_idx       <= 6'd0;
                                sub_step      <= 4'd0;
                                st            <= S_SWEEP_SET;
                            end else if (find_slip == 3'd7) begin
                                find_slip <= 3'd0;
                                if (find_tap_sel == 4'd15) begin
                                    st       <= S_LOCK_MPR;
                                    sub_step <= 4'd0;
                                end else begin
                                    rx_calib_pulse <= {LANES{1'b1}}; // wrap IDES8.CALIB 7 -> 0
                                    find_tap_sel   <= find_tap_sel + 4'd1;
                                    sub_step       <= 4'd0;
                                end
                            end else begin
                                rx_calib_pulse <= {LANES{1'b1}};
                                find_slip      <= find_slip + 3'd1;
                                sub_step       <= 4'd0;
                            end
                        end
                    endcase
                end

                // 5. Load current tap (tap_idx = 0..63) across all lanes
                S_SWEEP_SET: begin
                    if (sub_step == 4'd0) begin
                        for (l = 0; l < LANES; l = l + 1)
                            idly_dq_step[l*8 +: 8] <= cur_tap;
                        idly_dq_ld <= {LANES{1'b1}};
                        wait_cnt   <= T_IDLY_WAIT;
                        sub_step   <= 4'd1;
                    end else if (wait_cnt != 17'd0) begin
                        wait_cnt <= wait_cnt - 17'd1;
                    end else begin
                        rep_cnt   <= 2'd0;
                        rep_aa_ok <= {LANES{1'b1}};
                        sub_step  <= 4'd0;
                        st        <= S_SWEEP_RD;
                    end
                end

                // 6. Issue 4 consecutive MPR reads at cur_tap and check all lanes
                S_SWEEP_RD: begin
                    if (sub_step == 4'd0) begin
                        cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1111; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1111;
                        cmd_ba   <= {(BA_BITS*4){1'b0}};
                        cmd_addr <= {(ROW_BITS*4){1'b0}};
                        rd_cyc   <= 4'd0;
                        sub_step <= 4'd1;
                    end else begin
                        if (need_cyc) begin
                            // Re-detect common rd_cyc after lock-step IDES8.CALIB resweep pulse
                            if (rd_cyc >= 4'd5 && rd_cyc <= 4'd14 && (&lane_mpr_aa)) begin
                                locked_cyc <= rd_cyc;
                                need_cyc   <= 1'b0;
                            end
                        end else if (rd_cyc == locked_cyc) begin
                            for (l = 0; l < LANES; l = l + 1) begin
                                // Positive if/else so 1'bx in simulation cleanly clears rep_aa_ok
                                if (lane_mpr_aa[l]) begin
                                end else begin
                                    rep_aa_ok[l] <= 1'b0;
                                end
                            end
                        end
                        if (rd_cyc == 4'd15) begin
                            if (need_cyc)
                                rep_aa_ok <= {LANES{1'b0}};
                            if (rep_cnt == 2'd3) begin
                                st       <= S_SWEEP_NXT;
                                sub_step <= 4'd0;
                            end else begin
                                rep_cnt  <= rep_cnt + 2'd1;
                                sub_step <= 4'd0;
                            end
                        end else begin
                            rd_cyc <= rd_cyc + 4'd1;
                        end
                    end
                end

                // 7. Update contiguous eye window (6-bit tap_idx); re-sweep if tap 0 was inside 0xAA
                S_SWEEP_NXT: begin
                    for (l = 0; l < LANES; l = l + 1) begin
                        if (tap_idx == 6'd0 && rep_aa_ok[l])
                            lane_tap0_aa[l] <= 1'b1;

                        if (rep_aa_ok[l]) begin
                            if (!lane_ineye[l]) begin
                                lane_ineye[l]          <= 1'b1;
                                lane_start_v[l*6 +: 6] <= tap_idx;
                            end else begin
                                if ((tap_idx - lane_start_v[l*6 +: 6]) >=
                                    (lane_bend_v[l*6 +: 6] - lane_bstart_v[l*6 +: 6])) begin
                                    lane_bstart_v[l*6 +: 6] <= lane_start_v[l*6 +: 6];
                                    lane_bend_v[l*6 +: 6]   <= tap_idx;
                                end
                            end
                        end else begin
                            lane_ineye[l] <= 1'b0;
                        end
                    end

                    if (tap_idx == 6'd63) begin
                        if ((|lane_tap0_aa) && !reswept) begin
                            rx_calib_pulse <= {LANES{1'b1}};
                            need_cyc       <= 1'b1;
                            reswept        <= 1'b1;
                            lane_bstart_v  <= {(LANES*6){1'b0}};
                            lane_bend_v    <= {(LANES*6){1'b0}};
                            lane_ineye     <= {LANES{1'b0}};
                            lane_tap0_aa   <= {LANES{1'b0}};
                            tap_idx        <= 6'd0;
                            sub_step       <= 4'd0;
                            st             <= S_SWEEP_SET;
                        end else begin
                            sub_step <= 4'd0;
                            st       <= S_LOCK_MPR;
                        end
                    end else begin
                        tap_idx  <= tap_idx + 6'd1;
                        sub_step <= 4'd0;
                        st       <= S_SWEEP_SET;
                    end
                end

                // 8. Lock eye centers, exit MPR, assert init_done
                S_LOCK_MPR: begin
                    case (sub_step)
                        4'd0: begin
                            any_err = !found_all;
                            for (l = 0; l < LANES; l = l + 1) begin
                                if ((lane_bend_v[l*6 +: 6] - lane_bstart_v[l*6 +: 6]) < 6'd2)
                                    any_err = 1'b1;
                            end
                            idly_dq_step <= lane_ctr_tap;
                            rd_latency   <= locked_cyc;
                            calib_err    <= any_err;
                            idly_dq_ld   <= {LANES{1'b1}};
                            wait_cnt     <= T_IDLY_WAIT;
                            sub_step     <= 4'd1;
                        end
                        4'd1: begin
                            if (wait_cnt != 17'd0) begin
                                wait_cnt <= wait_cnt - 17'd1;
                            end else begin
                                // MR3: Disable MPR (A2=0)
                                cmd_cs_n <= 4'b1110; cmd_ras_n <= 4'b1110; cmd_cas_n <= 4'b1110; cmd_we_n <= 4'b1110;
                                cmd_ba   <= {{(BA_BITS*3){1'b0}}, 3'd3};
                                cmd_addr <= {{(ROW_BITS*3){1'b0}}, MR3_OFF};
                                wait_cnt <= 17'd4; // tMOD
                                sub_step <= 4'd2;
                            end
                        end
                        default: begin
                            if (wait_cnt != 17'd0) begin
                                wait_cnt <= wait_cnt - 17'd1;
                            end else begin
                                init_done <= 1'b1;
                                st        <= S_DONE;
                            end
                        end
                    endcase
                end

                S_DONE: begin
                    init_done <= 1'b1;
                end

                default: st <= S_POR_RST;
            endcase
        end
    end
endmodule
