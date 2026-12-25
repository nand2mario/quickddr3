// =============================================================================
// Vendor-Independent 1:4 DDR3 Controller Core (Level 1 & Level 2 Parameterized)
// =============================================================================
// Features:
//   - Unified valid/ready request channel (req_valid/ready, req_we, req_addr,
//     req_wdata, active-HIGH req_wstrb, req_tag)
//   - Always-accept, strictly in-order read response (rd_valid, rd_data, rd_tag)
//   - 8-bank open-page tracker with compact per-bank JEDEC timers (56 FFs total)
//   - Seamless 2-stage BL8 write stitching (100% back-to-back streaming BW!)
//   - Back-to-back BL8 read pipeline
//   - Automatic tREFI credit-based refresh (PREA -> tRP -> REF -> tRFC)
//   - Parameterized scheduler:
//       LOOKAHEAD = 0 (Level 1, default): 2-entry skid queue, smallest LUTs
//       LOOKAHEAD = 1 (Level 2): 4-entry in-order queue with opportunistic
//         PRE/ACT lookahead on non-conflicting upcoming banks
// =============================================================================

`timescale 1ns/1ps

module ddr3_ctrl_core #(
    parameter LOOKAHEAD   = 0,     // 0 = Level 1 (default), 1 = Level 2 (in-order bank lookahead)
    parameter ROW_BITS    = 15,
    parameter COL_BITS    = 10,
    parameter BA_BITS     = 3,
    parameter LANES       = 2,
    parameter TAG_BITS    = 4,
    parameter ADDR_MAP    = "RBC", // "RBC" = {row, bank, col[9:3]} or "BRC" = {bank, row, col[9:3]}
    parameter CK_MHZ      = 400,   // 297..400 MHz
    parameter DENSITY_GB  = 4,     // 1, 2, 4, or 8 Gb (sets tRFC)
    parameter DATA_W      = LANES * 64,
    parameter STRB_W      = LANES * 8,
    parameter ADDR_W      = ROW_BITS + BA_BITS + (COL_BITS - 3)
)(
    input  wire                  clk,
    input  wire                  rst,

    // Calibration handoff
    input  wire                  init_done,
    input  wire [3:0]            rd_latency,

    // Native User Request Channel
    input  wire                  req_valid,
    output wire                  req_ready,
    input  wire                  req_we,
    input  wire [ADDR_W-1:0]     req_addr,
    input  wire [DATA_W-1:0]     req_wdata,
    input  wire [STRB_W-1:0]     req_wstrb,
    input  wire [TAG_BITS-1:0]   req_tag,

    // Native User Read Response Channel
    output wire                  rd_valid,
    output wire [DATA_W-1:0]     rd_data,
    output wire [TAG_BITS-1:0]   rd_tag,

    // PHY Command & Write Interface (active once init_done==1)
    output reg  [3:0]            cmd_cs_n,
    output reg  [3:0]            cmd_ras_n,
    output reg  [3:0]            cmd_cas_n,
    output reg  [3:0]            cmd_we_n,
    output reg  [3:0]            cmd_odt,
    output reg  [BA_BITS*4-1:0]  cmd_ba,
    output reg  [ROW_BITS*4-1:0] cmd_addr,

    output reg  [DATA_W-1:0]     wr_dq,
    output reg  [STRB_W-1:0]     wr_dm,
    output reg  [3:0]            wr_dq_oen,
    output reg  [7:0]            wr_dqs_pat,
    output reg  [3:0]            wr_dqs_oen,

    // PHY Registered Read Data Input
    input  wire [DATA_W-1:0]     rd_dq
);
    localparam NBANKS         = (1 << BA_BITS);
    localparam COL_BURST_BITS = COL_BITS - 3;
    localparam DQ_W           = LANES * 8;

    // -------------------------------------------------------------------------
    // Auto-computed JEDEC Timing Constants in clk_x1 cycles (= 4 tCK)
    // Load values are (cycles - 1) so cnt==0 means legal on cycle T + cycles.
    // -------------------------------------------------------------------------
    // tCK_ps approx = 1_000_000 / CK_MHZ; 1 clk_x1 = 4 * tCK
    localparam integer T_RCD_CYC = 2;  // 8 tCK = 20 ns @ 400M (>= 13.75 ns)
    localparam integer T_RP_CYC  = 2;  // 8 tCK = 20 ns @ 400M (>= 13.75 ns)
    localparam integer T_RAS_CYC = (CK_MHZ > 340) ? 4 : 3; // >= 35 ns (40 ns @ 400M, 40.4 ns @ 297M)
    localparam integer T_WR_PRE  = 4;  // CWL(5)+4+tWR(6)=15 tCK -> 4 clk_x1 (16 tCK)
    localparam integer T_RTP_PRE = 2;  // >= max(4 tCK, 7.5 ns) -> 8 tCK
    localparam integer T_WTR_CYC = 4;  // CWL(5)+4+tWTR(4)=13 tCK -> 4 clk_x1 (16 tCK)
    localparam integer T_RTW_CYC = 3;  // CL(6)+4+2-CWL(5)=7 tCK -> 3 clk_x1 (12 tCK, safe bus turnaround)

    localparam integer TRFC_NS   = (DENSITY_GB >= 8) ? 350 :
                                   (DENSITY_GB >= 4) ? 260 :
                                   (DENSITY_GB >= 2) ? 160 : 110;
    // ceil(TRFC_NS * CK_MHZ / 4000) + 1 margin
    localparam integer T_RFC_CYC = ((TRFC_NS * CK_MHZ + 3999) / 4000) + 1;
    // floor(7600 ns * CK_MHZ / 4000) (7.6 us <= 7.8 us tREFI)
    localparam integer T_REFI_CYC = (7600 * CK_MHZ) / 4000;

    localparam [1:0] L_RAS    = T_RAS_CYC - 1; // 3 @ 400M, 2 @ 297M (fits in 2 bits)
    localparam [1:0] L_WR_PRE = T_WR_PRE  - 1; // 3 (max value of 2-bit bank_pre_cnt_v)
    localparam [1:0] L_RTP    = T_RTP_PRE - 1; // 1
    localparam [1:0] L_RP     = T_RP_CYC  - 1;
    localparam [1:0] L_RCD    = T_RCD_CYC - 1;
    localparam [2:0] L_WTR    = T_WTR_CYC - 1;
    localparam [1:0] L_RTW    = T_RTW_CYC - 1;
    localparam [5:0] L_RFC    = T_RFC_CYC - 1;

    // Helper functions to unpack bank / row / col_burst
    function automatic [BA_BITS-1:0] get_bank(input [ADDR_W-1:0] a);
        if (ADDR_MAP == "BRC")
            get_bank = a[ADDR_W-1 -: BA_BITS];
        else
            get_bank = a[COL_BURST_BITS +: BA_BITS];
    endfunction

    function automatic [ROW_BITS-1:0] get_row(input [ADDR_W-1:0] a);
        if (ADDR_MAP == "BRC")
            get_row = a[COL_BURST_BITS +: ROW_BITS];
        else
            get_row = a[ADDR_W-1 -: ROW_BITS];
    endfunction

    function automatic [COL_BURST_BITS-1:0] get_col(input [ADDR_W-1:0] a);
        get_col = a[COL_BURST_BITS-1:0];
    endfunction

    // -------------------------------------------------------------------------
    // 1. Registered In-Order Request Queue (q[0] = head)
    //    - LOOKAHEAD = 0 (Level 1): 2-entry skid queue (registered req_ready,
    //      100% streaming BW, zero combinational path to/from user logic!)
    //    - LOOKAHEAD = 1 (Level 2): QUEUE_DEPTH-entry (2 or 4) queue with
    //      opportunistic PRE/ACT lookahead on q[1].
    //    - Pre-registered per-slot (f_open, f_hit) invariants:
    //        f_open[i] == bank_open[q_bank[i]]
    //        f_hit[i]  == bank_open[q_bank[i]] && (bank_row[q_bank[i]] == q_row[i])
    //      This completely removes the 8:1x15b bank_row mux + 15b comparator
    //      from the scheduler critical path (~16 -> ~7 logic levels!).
    // -------------------------------------------------------------------------
    localparam Q_MAX = (LOOKAHEAD != 0) ? 4 : 2;
    localparam PTR_W = (Q_MAX <= 2) ? 1 : 2;

    reg [Q_MAX-1:0]    f_vld;
    reg [Q_MAX-1:0]    f_open;
    reg [Q_MAX-1:0]    f_hit;
    reg                f_we    [0:Q_MAX-1];
    reg [ADDR_W-1:0]   f_addr  [0:Q_MAX-1];
    reg [TAG_BITS-1:0] f_tag   [0:Q_MAX-1];
    reg [2:0]          f_cnt;

    reg [PTR_W-1:0]    wd_rd_ptr, wd_wr_ptr;
    reg [DATA_W-1:0]   f_wdata [0:Q_MAX-1];
    reg [STRB_W-1:0]   f_wstrb [0:Q_MAX-1];

    // Purely registered req_ready (zero combinational path from scheduler!)
    assign req_ready = init_done && !f_vld[Q_MAX-1];
    wire   q_push    = req_valid && req_ready;

    wire [BA_BITS-1:0]        q_bank  [0:Q_MAX-1];
    wire [ROW_BITS-1:0]       q_row   [0:Q_MAX-1];
    wire [COL_BURST_BITS-1:0] q_col   [0:Q_MAX-1];
    wire [DATA_W-1:0]         q_wdata_head = f_wdata[wd_rd_ptr];
    wire [STRB_W-1:0]         q_wstrb_head = f_wstrb[wd_rd_ptr];

    genvar gu;
    generate
        for (gu = 0; gu < Q_MAX; gu = gu + 1) begin : g_unpack
            assign q_bank[gu] = get_bank(f_addr[gu]);
            assign q_row[gu]  = get_row(f_addr[gu]);
            assign q_col[gu]  = get_col(f_addr[gu]);
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2. 8-Bank Open-Page Tracker & Per-Bank JEDEC Timers
    // -------------------------------------------------------------------------
    // Packed 1D vectors prevent Gowin Synthesis from extracting slow RAMREG blocks!
    reg [NBANKS-1:0]          bank_open;
    reg [NBANKS*ROW_BITS-1:0] bank_row_flat;
    reg [NBANKS*2-1:0]        bank_pre_cnt_v; // tRAS / tWR / tRTP per bank (max 3 -> 2 bits)
    reg [NBANKS*2-1:0]        bank_act_cnt_v; // tRP per bank
    reg [NBANKS*2-1:0]        bank_rw_cnt_v;  // tRCD per bank
    // Pre-decoded 1-bit ready flags (updated alongside counters -> eliminates comparators from critical path!)
    reg [NBANKS-1:0]          bank_pre_ok;
    reg [NBANKS-1:0]          bank_act_ok;
    reg [NBANKS-1:0]          bank_rw_ok;

    reg [2:0]          t_wr_to_rd;
    reg [1:0]          t_rd_to_wr;
    reg [5:0]          t_rfc;
    reg                wr_to_rd_ok;
    reg                rd_to_wr_ok;
    reg                rfc_ok;
    reg [3:0]          faw_sr;       // 4-cycle history for 5-cycle tFAW window

    // Refresh timer & credit counter
    reg [10:0]         refi_cnt;
    reg [2:0]          ref_pending;  // 0..7 credits

    wire [2:0] faw_cnt = {2'b00, faw_sr[0]} + {2'b00, faw_sr[1]} +
                         {2'b00, faw_sr[2]} + {2'b00, faw_sr[3]};
    wire faw_ok = (faw_cnt < 3'd4);

    // Are all open banks ready for PREA / all banks ready for REF?
    wire any_bank_open    = |bank_open;
    wire all_banks_pre_ok = &(~bank_open | bank_pre_ok);
    wire all_banks_act_ok = &bank_act_ok;

    // -------------------------------------------------------------------------
    // 3. One-Hot Scheduler Decision Logic (ZERO bank_row_flat on critical path!)
    // -------------------------------------------------------------------------
    wire [BA_BITS-1:0]        h_bank  = q_bank[0];
    wire [ROW_BITS-1:0]       h_row   = q_row[0];
    wire [COL_BURST_BITS-1:0] h_col   = q_col[0];

    wire [BA_BITS-1:0]        la_bank = q_bank[1];
    wire [ROW_BITS-1:0]       la_row  = q_row[1];

    wire h_open      = f_open[0];
    wire h_hit       = f_hit[0];
    wire h_miss      = f_open[0] && !f_hit[0];
    wire h_needs_act = f_vld[0] && !f_hit[0];

    wire h_can_rd    = f_vld[0] &&  h_hit && !f_we[0] && bank_rw_ok[h_bank] && wr_to_rd_ok;
    wire h_can_wr    = f_vld[0] &&  h_hit &&  f_we[0] && bank_rw_ok[h_bank] && rd_to_wr_ok;
    wire h_can_act   = f_vld[0] && !h_open            && bank_act_ok[h_bank] && rfc_ok && faw_ok;
    wire h_can_pre   = f_vld[0] &&  h_miss            && bank_pre_ok[h_bank];
    wire h_any_op    = h_can_rd | h_can_wr | h_can_act | h_can_pre;

    wire ref_urgent  = (ref_pending >= 3'd4);
    wire ref_opport  = (ref_pending >= 3'd1) && !f_vld[0];
    wire want_ref    = init_done && (ref_urgent || ref_opport);

    // Strictly mutually-exclusive one-hot command strobes
    wire do_prea     = want_ref &&  any_bank_open && all_banks_pre_ok;
    wire do_ref      = want_ref && !any_bank_open && all_banks_act_ok && rfc_ok;

    wire do_rd       = init_done && !want_ref && h_can_rd;
    wire do_wr       = init_done && !want_ref && h_can_wr;
    wire do_act_h    = init_done && !want_ref && h_can_act;
    wire do_pre_h    = init_done && !want_ref && h_can_pre;

    // Level 2 lookahead on q[1] (hides both PRE and ACT on next non-conflicting bank!)
    wire la_conflict  = (la_bank == h_bank);
    wire la_act_guard = !(h_needs_act && (faw_cnt >= 3'd3));
    wire la_can_pre   = (LOOKAHEAD != 0) && f_vld[1] &&  f_open[1] && !f_hit[1] && bank_pre_ok[la_bank] && !la_conflict;
    wire la_can_act   = (LOOKAHEAD != 0) && f_vld[1] && !f_open[1]              && bank_act_ok[la_bank] && rfc_ok && faw_ok && !la_conflict && la_act_guard;

    wire la_en        = (LOOKAHEAD != 0) && init_done && !want_ref && f_vld[0] && !h_any_op;
    // la_can_pre requires f_open[1]==1 while la_can_act requires f_open[1]==0 -> already mutually exclusive!
    wire do_pre_la    = la_en && la_can_pre;
    wire do_act_la    = la_en && la_can_act;

    wire do_act       = do_act_h || do_act_la;
    wire do_pre       = do_pre_h || do_pre_la;
    wire head_pop     = do_rd || do_wr;

    wire [BA_BITS-1:0]  act_bank = do_act_la ? la_bank : h_bank;
    wire [ROW_BITS-1:0] act_row  = do_act_la ? la_row  : h_row;
    wire [BA_BITS-1:0]  pre_bank = do_pre_la ? la_bank : h_bank;

    // Per-bank one-hot command decode (avoids 3-bit sched_op re-decoding!)
    wire [NBANKS-1:0] bank_act_hit;
    wire [NBANKS-1:0] bank_pre_hit;
    wire [NBANKS-1:0] bank_rd_hit;
    wire [NBANKS-1:0] bank_wr_hit;
    genvar gb_dec;
    generate
        for (gb_dec = 0; gb_dec < NBANKS; gb_dec = gb_dec + 1) begin : g_bank_dec
            assign bank_act_hit[gb_dec] = (do_act_h && (h_bank == gb_dec[BA_BITS-1:0])) ||
                                          (do_act_la && (la_bank == gb_dec[BA_BITS-1:0]));
            assign bank_pre_hit[gb_dec] = (do_pre_h && (h_bank == gb_dec[BA_BITS-1:0])) ||
                                          (do_pre_la && (la_bank == gb_dec[BA_BITS-1:0]));
            assign bank_rd_hit[gb_dec]  = do_rd && (h_bank == gb_dec[BA_BITS-1:0]);
            assign bank_wr_hit[gb_dec]  = do_wr && (h_bank == gb_dec[BA_BITS-1:0]);
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3b. Parallel Pre-Evaluation of (f_open, f_hit) for Next Cycle
    //     All bank/row equality compares run in parallel BEFORE do_act/do_pre!
    // -------------------------------------------------------------------------
    wire [BA_BITS-1:0]  req_bank = get_bank(req_addr);
    wire [ROW_BITS-1:0] req_row  = get_row(req_addr);

    wire [ROW_BITS-1:0] req_cur_row  = bank_row_flat[req_bank*ROW_BITS +: ROW_BITS];
    wire                req_open_cur = bank_open[req_bank];
    wire                req_hit_cur  = req_open_cur && (req_cur_row == req_row);

    wire req_beq_h  = (req_bank == h_bank);
    wire req_beq_la = (LOOKAHEAD != 0) ? (req_bank == la_bank) : 1'b0;
    wire req_eq_h   = (req_row == h_row);
    wire req_eq_la  = (LOOKAHEAD != 0) ? (req_row == la_row) : 1'b0;

    wire req_pre_hit  = (do_pre_h && req_beq_h) || (do_pre_la && req_beq_la);
    wire req_act_h    = do_act_h  && req_beq_h;
    wire req_act_la   = do_act_la && req_beq_la;

    wire req_open_nxt = (do_prea || req_pre_hit) ? 1'b0 :
                        (req_act_h || req_act_la) ? 1'b1 :
                        req_open_cur;
    wire req_hit_nxt  = (do_prea || req_pre_hit) ? 1'b0 :
                        req_act_h  ? req_eq_h  :
                        req_act_la ? req_eq_la :
                        req_hit_cur;

    wire [Q_MAX-1:0] slot_beq_h;
    wire [Q_MAX-1:0] slot_beq_la;
    wire [Q_MAX-1:0] slot_eq_h;
    wire [Q_MAX-1:0] slot_eq_la;
    wire [Q_MAX-1:0] slot_open_nxt;
    wire [Q_MAX-1:0] slot_hit_nxt;
    genvar ge;
    generate
        for (ge = 0; ge < Q_MAX; ge = ge + 1) begin : g_slot_nxt
            assign slot_beq_h[ge]    = (ge == 0) ? 1'b1 : (q_bank[ge] == h_bank);
            assign slot_beq_la[ge]   = (LOOKAHEAD != 0) ? ((ge == 1) ? 1'b1 : (ge == 0) ? 1'b0 : (q_bank[ge] == la_bank)) : 1'b0;
            assign slot_eq_h[ge]     = (ge == 0) ? 1'b1 : (q_row[ge] == h_row);
            assign slot_eq_la[ge]    = (LOOKAHEAD != 0) ? ((ge == 1) ? 1'b1 : (q_row[ge] == la_row)) : 1'b0;

            wire s_pre_hit = (do_pre_h && slot_beq_h[ge]) || (do_pre_la && slot_beq_la[ge]);
            wire s_act_h   = do_act_h  && slot_beq_h[ge];
            wire s_act_la  = do_act_la && slot_beq_la[ge];

            assign slot_open_nxt[ge] = (do_prea || s_pre_hit) ? 1'b0 :
                                       (s_act_h || s_act_la)  ? 1'b1 :
                                       f_open[ge];
            assign slot_hit_nxt[ge]  = (do_prea || s_pre_hit) ? 1'b0 :
                                       s_act_h  ? slot_eq_h[ge]  :
                                       s_act_la ? slot_eq_la[ge] :
                                       f_hit[ge];
        end
    endgenerate

    // Pure datapath write payload buffer (no reset needed -> avoids reset LUTs & allows clean RAM16/FF mapping)
    always @(posedge clk) begin
        if (q_push) begin
            f_wdata[wd_wr_ptr] <= req_wdata;
            f_wstrb[wd_wr_ptr] <= req_wstrb;
        end
    end

    // Queue Metadata Sequential Update
    integer qi;
    always @(posedge clk) begin
        if (rst || !init_done) begin
            f_vld     <= {Q_MAX{1'b0}};
            f_open    <= {Q_MAX{1'b0}};
            f_hit     <= {Q_MAX{1'b0}};
            f_cnt     <= 3'd0;
            wd_rd_ptr <= {PTR_W{1'b0}};
            wd_wr_ptr <= {PTR_W{1'b0}};
            for (qi = 0; qi < Q_MAX; qi = qi + 1) begin
                f_we[qi]   <= 1'b0;
                f_addr[qi] <= {ADDR_W{1'b0}};
                f_tag[qi]  <= {TAG_BITS{1'b0}};
            end
        end else begin
            if (q_push) begin
                wd_wr_ptr <= wd_wr_ptr + {{(PTR_W-1){1'b0}}, 1'b1};
            end
            if (head_pop) begin
                wd_rd_ptr <= wd_rd_ptr + {{(PTR_W-1){1'b0}}, 1'b1};
            end
            case ({q_push, head_pop})
                2'b00: begin
                    // No shift: update f_open/f_hit for any ACT/PRE/PREA command
                    f_open <= slot_open_nxt;
                    f_hit  <= slot_hit_nxt;
                end
                2'b10: begin
                    // Push into f_cnt while updating existing slots for any ACT/PRE/PREA
                    f_open        <= slot_open_nxt;
                    f_hit         <= slot_hit_nxt;
                    f_vld[f_cnt]  <= 1'b1;
                    f_open[f_cnt] <= req_open_nxt;
                    f_hit[f_cnt]  <= req_hit_nxt;
                    f_we[f_cnt]   <= req_we;
                    f_addr[f_cnt] <= req_addr;
                    f_tag[f_cnt]  <= req_tag;
                    f_cnt         <= f_cnt + 3'd1;
                end
                2'b01: begin
                    // Pop (RD/WR): bank_open/bank_row are guaranteed unchanged!
                    for (qi = 0; qi < Q_MAX - 1; qi = qi + 1) begin
                        f_vld[qi]  <= f_vld[qi+1];
                        f_open[qi] <= f_open[qi+1];
                        f_hit[qi]  <= f_hit[qi+1];
                        f_we[qi]   <= f_we[qi+1];
                        f_addr[qi] <= f_addr[qi+1];
                        f_tag[qi]  <= f_tag[qi+1];
                    end
                    f_vld[Q_MAX-1]  <= 1'b0;
                    f_open[Q_MAX-1] <= 1'b0;
                    f_hit[Q_MAX-1]  <= 1'b0;
                    f_cnt           <= f_cnt - 3'd1;
                end
                2'b11: begin
                    // Push + Pop (RD/WR): bank_open/bank_row are guaranteed unchanged!
                    for (qi = 0; qi < Q_MAX - 1; qi = qi + 1) begin
                        if (qi == (f_cnt - 3'd1)) begin
                            f_vld[qi]  <= 1'b1;
                            f_open[qi] <= req_open_cur;
                            f_hit[qi]  <= req_hit_cur;
                            f_we[qi]   <= req_we;
                            f_addr[qi] <= req_addr;
                            f_tag[qi]  <= req_tag;
                        end else begin
                            f_vld[qi]  <= f_vld[qi+1];
                            f_open[qi] <= f_open[qi+1];
                            f_hit[qi]  <= f_hit[qi+1];
                            f_we[qi]   <= f_we[qi+1];
                            f_addr[qi] <= f_addr[qi+1];
                            f_tag[qi]  <= f_tag[qi+1];
                        end
                    end
                    f_vld[Q_MAX-1]  <= 1'b0;
                    f_open[Q_MAX-1] <= 1'b0;
                    f_hit[Q_MAX-1]  <= 1'b0;
                    f_cnt           <= f_cnt;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 4. Write Data Stitching Pipeline (2-stage, 100% back-to-back streaming!)
    // -------------------------------------------------------------------------
    reg                  wr_d1, wr_d2;
    reg [DATA_W-1:0]     wdata_d1;
    reg [STRB_W-1:0]     wmask_d1;
    reg [2*DQ_W-1:0]     wdata_d2_hi;
    reg [2*LANES-1:0]    wmask_d2_hi;

    // -------------------------------------------------------------------------
    // 5. Read Latency & Tag Shift Register
    // -------------------------------------------------------------------------
    reg [15:0]         rd_vld_sr;
    reg [TAG_BITS-1:0] rd_tag_sr [0:15];

    assign rd_valid = init_done && rd_vld_sr[rd_latency];
    assign rd_tag   = rd_tag_sr[rd_latency];
    assign rd_data  = rd_dq;

    // -------------------------------------------------------------------------
    // 6. Sequential State Update (Timers, Commands, Write Pipeline, Read SR)
    // -------------------------------------------------------------------------
    wire [ROW_BITS-1:0] col_addr_word = {{(ROW_BITS-COL_BITS){1'b0}}, h_col, 3'b000};
    wire [ROW_BITS-1:0] prea_addr     = {{(ROW_BITS-11){1'b0}}, 11'h400}; // A10=1
    wire                any_cmd       = do_rd | do_wr | do_act | do_pre | do_prea | do_ref;

    // Pure datapath registers (no synchronous reset needed — guarded by control flags
    // wr_d1/wr_d2/wr_dq_oen/rd_vld_sr/bank_open; eliminates ~130-160 reset LUTs!)
    integer di;
    always @(posedge clk) begin
        // Open-page row storage (guarded by bank_open[si])
        for (di = 0; di < NBANKS; di = di + 1) begin
            if (bank_act_hit[di])
                bank_row_flat[di*ROW_BITS +: ROW_BITS] <= act_row;
        end

        // Write datapath stitching (guarded by wr_d1/wr_d2 & wr_dq_oen)
        wdata_d1 <= q_wdata_head;
        wmask_d1 <= ~q_wstrb_head;
        if (wr_d1) begin
            wdata_d2_hi <= wdata_d1[DATA_W-1 : 6*DQ_W];
            wmask_d2_hi <= wmask_d1[STRB_W-1 : 6*LANES];
        end
        case ({wr_d1, wr_d2})
            2'b10:   wr_dq <= {wdata_d1[6*DQ_W-1:0],  {(2*DQ_W){1'b0}}};
            2'b11:   wr_dq <= {wdata_d1[6*DQ_W-1:0],  wdata_d2_hi};
            default: wr_dq <= {{(6*DQ_W){1'b0}},      wdata_d2_hi};
        endcase

        // Read tag shift register (guarded by rd_vld_sr)
        rd_tag_sr[0] <= f_tag[0];
        for (di = 1; di < 16; di = di + 1)
            rd_tag_sr[di] <= rd_tag_sr[di-1];
    end

    integer si;
    always @(posedge clk) begin
        if (rst || !init_done) begin
            bank_open      <= {NBANKS{1'b0}};
            bank_pre_cnt_v <= {(NBANKS*2){1'b0}};
            bank_act_cnt_v <= {(NBANKS*2){1'b0}};
            bank_rw_cnt_v  <= {(NBANKS*2){1'b0}};
            bank_pre_ok    <= {NBANKS{1'b1}};
            bank_act_ok    <= {NBANKS{1'b1}};
            bank_rw_ok     <= {NBANKS{1'b1}};
            t_wr_to_rd     <= 3'd0;
            t_rd_to_wr     <= 2'd0;
            t_rfc          <= 6'd0;
            wr_to_rd_ok    <= 1'b1;
            rd_to_wr_ok    <= 1'b1;
            rfc_ok         <= 1'b1;
            faw_sr         <= 4'd0;
            refi_cnt       <= 11'd0;
            ref_pending    <= 3'd0;

            cmd_cs_n       <= 4'b1111;
            cmd_ras_n      <= 4'b1111;
            cmd_cas_n      <= 4'b1111;
            cmd_we_n       <= 4'b1111;
            cmd_odt        <= 4'b0000;
            cmd_ba         <= {(BA_BITS*4){1'b0}};
            cmd_addr       <= {(ROW_BITS*4){1'b0}};

            wr_d1          <= 1'b0;
            wr_d2          <= 1'b0;
            wr_dm          <= {STRB_W{1'b1}};
            wr_dq_oen      <= 4'hF;
            wr_dqs_pat     <= 8'h00;
            wr_dqs_oen     <= 4'hF;

            rd_vld_sr      <= 16'd0;
        end else begin
            // 1. Per-bank open-page & JEDEC timer updates (parallel one-hot decode!)
            for (si = 0; si < NBANKS; si = si + 1) begin
                // tRAS / tWR / tRTP -> bank_pre_cnt_v & bank_pre_ok
                if (bank_act_hit[si]) begin
                    bank_pre_cnt_v[si*2 +: 2] <= L_RAS;
                    bank_pre_ok[si]           <= 1'b0;
                end else if (bank_wr_hit[si]) begin
                    bank_pre_cnt_v[si*2 +: 2] <= L_WR_PRE;
                    bank_pre_ok[si]           <= 1'b0;
                end else if (bank_rd_hit[si] && !bank_pre_cnt_v[si*2 + 1]) begin
                    bank_pre_cnt_v[si*2 +: 2] <= L_RTP;
                    bank_pre_ok[si]           <= 1'b0;
                end else if (bank_pre_cnt_v[si*2 +: 2] != 2'd0) begin
                    bank_pre_cnt_v[si*2 +: 2] <= bank_pre_cnt_v[si*2 +: 2] - 2'd1;
                    bank_pre_ok[si]           <= (bank_pre_cnt_v[si*2 +: 2] == 2'd1);
                end

                // tRP -> bank_act_cnt_v & bank_act_ok
                if (do_prea || bank_pre_hit[si]) begin
                    bank_act_cnt_v[si*2 +: 2] <= L_RP;
                    bank_act_ok[si]           <= 1'b0;
                end else if (bank_act_cnt_v[si*2 +: 2] != 2'd0) begin
                    bank_act_cnt_v[si*2 +: 2] <= bank_act_cnt_v[si*2 +: 2] - 2'd1;
                    bank_act_ok[si]           <= (bank_act_cnt_v[si*2 +: 2] == 2'd1);
                end

                // tRCD -> bank_rw_cnt_v & bank_rw_ok
                if (bank_act_hit[si]) begin
                    bank_rw_cnt_v[si*2 +: 2] <= L_RCD;
                    bank_rw_ok[si]           <= 1'b0;
                end else if (bank_rw_cnt_v[si*2 +: 2] != 2'd0) begin
                    bank_rw_cnt_v[si*2 +: 2] <= bank_rw_cnt_v[si*2 +: 2] - 2'd1;
                    bank_rw_ok[si]           <= (bank_rw_cnt_v[si*2 +: 2] == 2'd1);
                end

                // Open-page tracker
                if (do_prea || bank_pre_hit[si]) begin
                    bank_open[si] <= 1'b0;
                end else if (bank_act_hit[si]) begin
                    bank_open[si] <= 1'b1;
                end
            end

            // Global turnaround & refresh timers
            if (do_wr) begin
                t_wr_to_rd  <= L_WTR;
                wr_to_rd_ok <= 1'b0;
            end else if (t_wr_to_rd != 3'd0) begin
                t_wr_to_rd  <= t_wr_to_rd - 3'd1;
                wr_to_rd_ok <= (t_wr_to_rd == 3'd1);
            end

            if (do_rd) begin
                t_rd_to_wr  <= L_RTW;
                rd_to_wr_ok <= 1'b0;
            end else if (t_rd_to_wr != 2'd0) begin
                t_rd_to_wr  <= t_rd_to_wr - 2'd1;
                rd_to_wr_ok <= (t_rd_to_wr == 2'd1);
            end

            if (do_ref) begin
                t_rfc  <= L_RFC;
                rfc_ok <= 1'b0;
            end else if (t_rfc != 6'd0) begin
                t_rfc  <= t_rfc - 6'd1;
                rfc_ok <= (t_rfc == 6'd1);
            end

            faw_sr <= {faw_sr[2:0], do_act};

            // 2. Refresh tREFI counter & pending credit
            if (refi_cnt == T_REFI_CYC[10:0]) begin
                refi_cnt <= 11'd0;
                if (!do_ref) begin
                    if (ref_pending != 3'd7) ref_pending <= ref_pending + 3'd1;
                end
            end else begin
                refi_cnt <= refi_cnt + 11'd1;
                if (do_ref && ref_pending != 3'd0)
                    ref_pending <= ref_pending - 3'd1;
            end

            // 3. DDR3 Command Bus (directly from one-hot strobes!)
            cmd_cs_n  <= {3'b111, !any_cmd};
            cmd_ras_n <= {3'b111, !(do_act | do_pre | do_prea | do_ref)};
            cmd_cas_n <= {3'b111, !(do_rd  | do_wr  | do_ref)};
            cmd_we_n  <= {3'b111, !(do_wr  | do_pre | do_prea)};
            cmd_odt   <= (do_wr || wr_d1) ? 4'b1111 : 4'b0000;

            if (do_rd || do_wr) begin
                cmd_ba   <= {{(BA_BITS*3){1'b0}}, h_bank};
                cmd_addr <= {{(ROW_BITS*3){1'b0}}, col_addr_word};
            end else if (do_act) begin
                cmd_ba   <= {{(BA_BITS*3){1'b0}}, act_bank};
                cmd_addr <= {{(ROW_BITS*3){1'b0}}, act_row};
            end else if (do_pre) begin
                cmd_ba   <= {{(BA_BITS*3){1'b0}}, pre_bank};
                cmd_addr <= {(ROW_BITS*4){1'b0}};
            end else if (do_prea) begin
                cmd_ba   <= {(BA_BITS*4){1'b0}};
                cmd_addr <= {{(ROW_BITS*3){1'b0}}, prea_addr};
            end else if (do_ref) begin
                cmd_ba   <= {(BA_BITS*4){1'b0}};
                cmd_addr <= {(ROW_BITS*4){1'b0}};
            end

            // 4. Write Control, DM & DQS Stitching (CWL=5)
            wr_d1 <= do_wr;
            wr_d2 <= wr_d1;

            case ({wr_d1, wr_d2})
                2'b10: begin // Start of write burst: early DQ/DM enable + 1 tCK DQS preamble + beats 0..5
                    wr_dm      <= {wmask_d1[6*LANES-1:0],  {(2*LANES){1'b0}}};
                    wr_dq_oen  <= 4'b0000;
                    wr_dqs_pat <= 8'b1010_1000;
                    wr_dqs_oen <= 4'b0001;
                end
                2'b11: begin // Back-to-back continuous write: prev beats 6..7 + new beats 0..5!
                    wr_dm      <= {wmask_d1[6*LANES-1:0],  wmask_d2_hi};
                    wr_dq_oen  <= 4'b0000;
                    wr_dqs_pat <= 8'b1010_1010;
                    wr_dqs_oen <= 4'b0000;
                end
                2'b01: begin // End of write burst: beats 6..7 + postamble (keep enabled if new WR starts next!)
                    wr_dm      <= {{(6*LANES){1'b1}},      wmask_d2_hi};
                    wr_dq_oen  <= do_wr ? 4'b0000 : 4'b1110;
                    wr_dqs_pat <= 8'b0000_0010;
                    wr_dqs_oen <= do_wr ? 4'b0000 : 4'b1100;
                end
                default: begin // Idle: Hi-Z (pre-enable DQ/DQS on do_wr cycle for clean tWPRE settle)
                    wr_dm      <= {STRB_W{1'b1}};
                    wr_dq_oen  <= do_wr ? 4'b0011 : 4'hF;
                    wr_dqs_pat <= 8'h00;
                    wr_dqs_oen <= do_wr ? 4'b0011 : 4'hF;
                end
            endcase

            // 5. Read Valid Pipeline Shift Register
            rd_vld_sr <= {rd_vld_sr[14:0], do_rd};
        end
    end
endmodule
