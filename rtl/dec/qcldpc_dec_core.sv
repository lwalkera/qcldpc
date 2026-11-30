// Layered normalised min-sum QC-LDPC decoder core, bit-exact with
// FixedDecoder (src/decoder.cpp): schedule order, flags + check early
// termination, parity-chain post-processing, input LUT. See
// docs/architecture.md section 4 and rtl/README.md.
//
// Overlapped pipeline (architecture section 4.4): a read engine (phase 1) and a
// write engine (phase 2) run concurrently, linked by two group slots (Q values
// + new C2V record). Reads stream group after group across layer boundaries;
// the write engine follows. A slot is released 5 edges before its write group
// ends, which keeps reads in lockstep with writes: every group's read-to-write
// latency stays about 7 clocks plus any write stall, within
// MAX_HAZARD_FREE_LATENCY, so every APP read sees the write that sequential
// layered decoding implies. A simulation-only monitor checks this.
// Bit-exact with the sequential model because:
//  * the C2V record is committed when the write engine starts a group, so
//    read-ahead that is discarded never commits;
//  * the write engine starts a layer only after early termination has
//    processed the previous one (convergence stop, check passes);
//  * check passes are read-only and see the APP state after the previous
//    layer: the next layer may be read meanwhile, but its writes wait.
//
// Frame: LOAD (read patterns -> LLR LUT -> APP RAM) -> layers with early
// termination and read-only check passes -> chain fix if not converged ->
// OUTPUT (hard decisions of the info bits, then one status beat with tlast).
// The next frame's LOAD runs during OUTPUT: the output pass reads the APP RAM
// column by column and the loader writes each info column after it has been
// read, so a page's load and the previous page's output take one pass. With
// page-sized stream buffers in front and behind (qcldpc_dec_top), the only
// time per page outside decoding is that pass, about NB * G clocks.
// Status beat: [15:0] layers processed, [16] converged, [17] rescued by the
// chain fix, [31:24] check passes (saturating at 255).
module qcldpc_dec_core
  import qc_code_pkg::*;
#(
  parameter int    NH          = 64,
  parameter int    DATA_W      = 64,
  parameter int    CH_W        = 5,
  parameter int    APP_W       = 9,
  parameter int    C2V_W       = 7,
  parameter int    NORM_NUM    = 3,
  parameter int    NORM_SHIFT  = 2,
  parameter string SCHED_FILE  = "sched_nh64.mem",
  parameter string GSTART_FILE = "group_start_nh64.mem",
  parameter string LOFF_FILE   = "layer_offset.mem",
  parameter string CMASK_FILE  = "col_layer_mask.mem",
  localparam int   G           = Z / NH,
  localparam int   WA          = $clog2(NB * G),
  localparam int   WNH         = (NH > 1) ? $clog2(NH) : 1,
  localparam int   IDX_W       = $clog2(MAX_DEG),
  localparam int   REC_W       = 2 * (C2V_W - 1) + IDX_W + 1
) (
  input  logic              clk,
  input  logic              rst_n,
  input  logic              enable,            // gates acceptance of a new frame
  // configuration
  input  logic              cfg_soft,          // read mode of the frame whose first beat is on s_t*
                                               // (0: 1-bit hard, 1: 3-bit soft), sampled with that beat
  input  logic [2*CH_W-1:0] cfg_lut_hard,      // entry p at [p*CH_W +: CH_W], two's complement
  input  logic [8*CH_W-1:0] cfg_lut_soft,      // used while a frame of that mode loads
  input  logic [7:0]        cfg_iter_hard,
  input  logic [7:0]        cfg_iter_soft,
  input  logic [6:0]        cfg_et_k,
  input  logic              cfg_et_en,
  input  logic              cfg_cf_en,
  // read patterns in
  input  logic [DATA_W-1:0] s_tdata,
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,
  // decoded info + status beat out
  output logic [DATA_W-1:0] m_tdata,
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast,
  // status
  output logic              busy,
  output logic [1:0]        phase,             // 0 idle, 1 load only, 2 decode (incl. chain fix),
                                               // 3 output (and the next frame's load, overlapped)
  output logic              frame_start,       // pulse: first beat of a frame accepted
  output logic              dec_start,         // pulse: decoding of a loaded frame starts
  output logic              frame_done,        // pulse: status beat accepted
  output logic              res_converged,
  output logic              res_rescued,
  output logic [15:0]       res_layers,
  output logic [15:0]       res_checks,
  output logic              err_tlast_early,
  output logic              err_tlast_missing,
  // trace taps, in the order of the model's observer events
  output logic                tr_app_we,
  output logic [WA-1:0]       tr_app_addr,
  output logic [NH*APP_W-1:0] tr_app_data,
  output logic                tr_rec_we,
  output logic [NH*REC_W-1:0] tr_rec_data,
  output logic                tr_layer_done,
  output logic                tr_layer_flag,
  output logic                tr_check,
  output logic [15:0]         tr_check_after,
  output logic [MB-1:0]       tr_check_mask,
  output logic [MB-1:0]       tr_check_pass,
  output logic                tr_dec_end,        // decoding (and chain fix) of a frame is over
  output logic                tr_post,
  output logic [WA-1:0]       tr_post_addr,
  output logic [WNH-1:0]      tr_post_bank
);
  // ================================================================ sizes
  localparam int WG        = (G > 1) ? $clog2(G) : 1;
  localparam int WSA       = $clog2(NUM_CIRC * G);
  localparam int WE        = $clog2(MAX_DEG + 1);
  localparam int MAG_W     = C2V_W - 1;
  localparam int APP_MAX   = (1 << (APP_W - 1)) - 1;
  localparam int CK        = 64;                    // LLRs per load chunk
  localparam int CPC       = Z / CK;                // chunks per block column
  localparam int NCHUNK    = NB * Z / CK;
  localparam int SH_LO     = INFO_BITS / CK;        // first shortened chunk
  localparam int SH_HI     = KB * Z / CK;           // first parity chunk
  localparam int BUF_W     = 3 * CK + DATA_W;       // load gearbox
  localparam int WBUF      = $clog2(BUF_W + 1);
  localparam int MAXBEATS  = (3 * N_TX) / DATA_W;
  localparam int WIB       = $clog2(MAXBEATS + 1);
  localparam int OUT_BEATS = INFO_BITS / DATA_W;
  localparam int OBPB      = Z / DATA_W;            // output beats per block column
  localparam int MAXFL     = 512;                   // chain-fix flip list
  localparam int WFL       = $clog2(MAXFL);      // at most 1 + 9 * (MB - 1) = 505 flips
  localparam int MAXUNSAT  = 16;
  localparam int MAXW      = MAXUNSAT + 3;          // working rows: unsat + kb toggles
  localparam int MAXCD     = MAXUNSAT + 1;          // candidates: none + one per row
  localparam int WR5       = 5;

  initial begin
    if (Z % NH != 0 || (NH & (NH - 1)) != 0) $fatal(1, "qcldpc_dec_core: NH must be a power of two dividing Z");
    if (Z % CK != 0 || INFO_BITS % CK != 0 || SHORTENED % CK != 0)
      $fatal(1, "qcldpc_dec_core: Z, INFO_BITS and SHORTENED must be multiples of 64");
    if (DATA_W != 32 && DATA_W != 64) $fatal(1, "qcldpc_dec_core: DATA_W must be 32 or 64");
    if (N_TX % DATA_W != 0 || INFO_BITS % DATA_W != 0) $fatal(1, "qcldpc_dec_core: DATA_W must divide N_TX and INFO_BITS");
  end

  // ================================================================ ROMs
  logic [W_SCHED-1:0] sched_rom  [NUM_CIRC];
  logic [WG-1:0]      gstart_rom [MB];
  logic [W_EOFF-1:0]  loff_rom   [MB + 1];
  logic [MB-1:0]      cmask_rom  [NB];
  initial begin
    $readmemh(SCHED_FILE, sched_rom);
    $readmemh(GSTART_FILE, gstart_rom);
    $readmemh(LOFF_FILE, loff_rom);
    $readmemh(CMASK_FILE, cmask_rom);
  end

  // ================================================================ RAMs
  logic [NH*APP_W-1:0]     app_mem [NB * G];        // all banks share an address
  // Compressed C2V records through a narrow port: REC_BEATS beats of REC_BW
  // bits per group (block RAM). A group's record is prefetched beat by beat
  // while the previous group is read, and committed beat by beat while its
  // own write-back runs; every group lasts at least REC_BEATS + 4 clocks.
  localparam int REC_BW    = 36;
  localparam int REC_BEATS = (NH * REC_W + REC_BW - 1) / REC_BW;
  localparam int REC_PW    = REC_BEATS * REC_BW;    // padded record width
  localparam int WRB       = $clog2(REC_BEATS + 1);
  localparam int WROW      = $clog2(MB * G);
  logic [REC_BW-1:0]       rec_mem [MB * G * REC_BEATS];
  logic [NH-1:0]           sgn_mem [NUM_CIRC * G];  // C2V sign per edge
  logic [NH*(APP_W+1)-1:0] q_mem   [2 * MAX_DEG];   // {hd, Q} per lane, two group slots

  logic                app_re, app_we;
  logic [WA-1:0]       app_raddr, app_waddr;
  logic [NH*APP_W-1:0] app_rdata, app_wdata;
  always_ff @(posedge clk) begin
    if (app_re) app_rdata <= app_mem[app_raddr];
    if (app_we) app_mem[app_waddr] <= app_wdata;
  end

  // ================================================================ helpers
  // Lane rotators: log2(NH) stages, each rotating by a constant 2^k lanes, so
  // synthesis builds NH*APP_W 2:1 muxes per stage (no generic shifter).
  localparam int NW = NH * APP_W;
  function automatic logic [NW-1:0] rot_banks_r(input logic [NW-1:0] w, input logic [WNH-1:0] r);
    logic [NW-1:0] x;            // lane t <- bank (r + t) mod NH
    x = w;
    for (int k = 0; k < WNH; k++)
      if (NH > 1 && r[k]) x = (x >> (APP_W << k)) | (x << (NW - (APP_W << k)));
    return x;
  endfunction
  function automatic logic [NW-1:0] rot_banks_l(input logic [NW-1:0] w, input logic [WNH-1:0] r);
    logic [NW-1:0] x;            // bank (r + t) mod NH <- lane t
    x = w;
    for (int k = 0; k < WNH; k++)
      if (NH > 1 && r[k]) x = (x << (APP_W << k)) | (x >> (NW - (APP_W << k)));
    return x;
  endfunction
  function automatic int popc(input logic [MB-1:0] v);
    logic [$clog2(MB + 1)-1:0] n;      // narrow count: synthesis keeps the adders small
    n = '0;
    for (int i = 0; i < MB; i++) n = n + $bits(n)'(v[i]);
    return int'(n);
  endfunction
  // column kb: rows 0, X_ROW, MB-1 with shifts P0_S_END, P0_S_MID, P0_S_END
  function automatic logic [W_LAYER-1:0] kb_layer(input logic [1:0] k);
    return (k == 2'd0) ? '0 : ((k == 2'd1) ? W_LAYER'(X_ROW) : W_LAYER'(MB - 1));
  endfunction
  function automatic logic [W_SHIFT-1:0] kb_shift(input logic [1:0] k);
    return (k == 2'd1) ? W_SHIFT'(P0_S_MID) : W_SHIFT'(P0_S_END);
  endfunction

  // ================================================================ state
  typedef enum logic [5:0] {
    S_IDLE, S_INIT, S_RUN, S_DEC_END,
    S_CF_GO, S_CF_WAIT, S_CF_SCAN, S_CF_SORT, S_CF_CAND, S_CF_BUILD, S_CF_TOG, S_CF_PSORT,
    S_CF_PCHK, S_CF_FGEN, S_CF_FRD, S_CF_FWR, S_CF_URD, S_CF_UWR, S_CF_NEXTC, S_CF_POST,
    S_OUT_START, S_OUT
  } state_t;
  state_t state;

  logic       rd_soft;                 // read mode of the frame being loaded
  logic [7:0] iter_limit;              // its iteration limit

  // ================================================================ loader
  // Runs whenever the decoder is not decoding: while idle, and while the
  // previous frame is output (the two passes share the APP RAM's two ports:
  // the output reads, the loader writes). Read patterns go through a gearbox
  // into one of two column assemblers (CK patterns per chunk, CPC chunks per
  // block column); the other assembler is written to the APP RAM through the
  // LUT, G words per column. A column holding info bits is written only after
  // the output pass has read it.
  logic [BUF_W-1:0]  gb;
  logic [WBUF-1:0]   gb_cnt;
  logic [$clog2(NCHUNK+1)-1:0] chunk;
  logic [$clog2(CPC+1)-1:0]    chunk_in_col;
  logic [1:0][Z-1:0][2:0] asm_pat;     // read patterns of one block column, two buffers
  logic [1:0][CPC-1:0]    asm_sh;      // chunk is shortened (loaded as +APP_MAX)
  logic              asm_full[2];
  logic              ab_fill, ab_wr;   // assembler being filled / written
  logic [WG:0]       ld_a;
  logic [$clog2(NB+1)-1:0] ld_col;     // column being written
  logic [WIB-1:0]    in_beats;
  logic              ld_busy;          // a frame is being received
  logic              ld_done;          // a frame is fully in the APP RAM, waiting to be decoded
  logic              out_pend;         // the output pass has not yet read every info column
  logic [$clog2(KB+1)-1:0] out_cols;   // info columns the output pass has finished reading

  wire            ld_en       = (state == S_IDLE) || (state == S_OUT);
  wire            rb3         = ld_busy ? rd_soft : cfg_soft;
  wire [WIB-1:0]  frame_beats = rb3 ? WIB'(MAXBEATS) : WIB'(N_TX / DATA_W);
  wire [WBUF-1:0] chunk_bits  = rb3 ? WBUF'(3 * CK) : WBUF'(CK);
  wire chunk_short = (chunk >= $bits(chunk)'(SH_LO)) && (chunk < $bits(chunk)'(SH_HI));
  wire can_emit    = ld_en && ld_busy && !asm_full[ab_fill] && (chunk < $bits(chunk)'(NCHUNK)) &&
                     (chunk_short || gb_cnt >= chunk_bits);
  wire [WBUF-1:0] gb_after = (can_emit && !chunk_short) ? gb_cnt - chunk_bits : gb_cnt;
  wire load_room = ({1'b0, gb_after} + (WBUF+1)'(DATA_W)) <= (WBUF+1)'(BUF_W);
  assign s_tready = ld_en && !ld_done &&
                    (ld_busy ? (in_beats != frame_beats && load_room) : enable);
  wire accept       = s_tvalid && s_tready;
  wire last_in_beat = ld_busy ? (in_beats == frame_beats - WIB'(1)) : (frame_beats == WIB'(1));
  assign err_tlast_early   = accept && s_tlast && !last_in_beat;
  assign err_tlast_missing = accept && !s_tlast && last_in_beat;
  assign frame_start       = accept && !ld_busy;
  // APP write of word (ld_col, ld_a): its assembler is full, and for an info
  // column the output pass has read it (a registered count, so its last read
  // was at least one clock earlier)
  wire ld_wr = ld_en && asm_full[ab_wr] &&
               (!out_pend || ld_col >= $bits(ld_col)'(KB) || $bits(ld_col)'(out_cols) > ld_col);

  localparam int LDW = $clog2(DATA_W);
  if (CK % G != 0 || Z % CK != 0 || CK % DATA_W != 0 || (1 << LDW) != DATA_W) begin : g_bad_ck
    initial $fatal(1, "qcldpc_dec_core: CK must divide Z and be a multiple of G = Z / NH and of DATA_W (a power of two)");
  end

  // LUT, applied as a column is written. Word ld_a takes patterns
  // ld_a + G*b; the chunk of each is fixed by b because CK is a multiple of G.
  logic [APP_W-1:0] ld_word [NH];
  logic [Z-1:0][2:0] ld_pats;          // the assembler being written
  logic [CPC-1:0]    ld_sh;
  assign ld_pats = ab_wr ? asm_pat[1] : asm_pat[0];   // explicit 2:1 selects (a variable index on a
  assign ld_sh   = ab_wr ? asm_sh[1]  : asm_sh[0];    // packed array synthesises as a shifter)
  always_comb begin
    for (int b = 0; b < NH; b++) begin
      logic [2:0]       pat;
      logic [CH_W-1:0]  lv;
      pat = '0;
      for (int a = 0; a < G; a++)
        if (ld_a == (WG+1)'(a)) pat = ld_pats[a + G * b];
      if (!rd_soft) pat = {2'b00, pat[0]};
      lv  = rd_soft ? cfg_lut_soft[CH_W * int'(pat) +: CH_W] : cfg_lut_hard[CH_W * int'(pat[0]) +: CH_W];
      ld_word[b] = ld_sh[(G * b) / CK] ? APP_W'(APP_MAX) : APP_W'($signed(lv));
    end
  end

  // ================================================================ decode state
  localparam int WN = 16;               // global layer index (iteration * MB + layer)
  logic [WN-1:0]      limit_layers;     // iter_limit * MB
  logic [15:0]        layers_done, checks;
  logic [MB-1:0]      ok, failed, clr_mask;
  logic               armed, wok, converged, rescued;
  logic               dec_stop;         // converged by ET: stop reading, flush read-ahead
  logic [WN-1:0]      et_n;             // layers fully processed by early termination
  logic [W_LAYER-1:0] sw_layer;         // check / sweep layer (chain fix)
  logic [WG:0]        grp_k;            // check / sweep group (chain fix)

  // ================================================================ read engine
  // Jobs: one group of one layer, mode RD (phase 1, into a slot) or SAT
  // (read-only row parity). Stage 0 issues schedule entries, stage 1 has the
  // schedule data and issues the APP / sign reads, stage 2 has the data.
  // Groups chain back to back: a new job is accepted in the cycle its
  // predecessor issues its last edge.
  typedef enum logic {M_RD, M_SAT} mode_t;
  logic               re_req, re_acc, re_ready;
  mode_t              re_req_mode;
  logic [W_LAYER-1:0] re_req_l;
  logic [WG-1:0]      re_req_g;
  logic               re_req_slot, re_req_fi, re_req_lastgrp, re_req_firstgrp;
  logic [WN-1:0]      re_req_n;

  logic               p_run;
  logic [W_EOFF-1:0]  p_lstart;
  logic [WE-1:0]      p_deg, p_e;
  logic [WG-1:0]      p_g;
  logic               p_slot, p_fi;
  mode_t              p_mode;
  // stage 1
  logic               v1, last1, slot1, fi1;
  mode_t              mode1;
  logic [WE-1:0]      e1;
  logic [WG-1:0]      g1;
  logic [W_EOFF-1:0]  lstart1;
  logic [W_SCHED-1:0] sd1;
  // stage 2
  logic               v2, last2, slot2, fi2;
  mode_t              mode2;
  logic [WE-1:0]      e2;
  logic [WNH-1:0]     rot2;
  logic [WSA-1:0]     saddr2;
  logic [NH-1:0]      sgn2;
  // group finish (cycle after the last stage-2 edge)
  logic               fin, fin_slot;
  mode_t              fin_mode;
  logic [NH-1:0]      par_acc, sat_par;
  logic               sat_done;

  assign re_ready = !p_run || (p_e == p_deg - WE'(1));
  assign re_acc   = re_req && re_ready && !dec_stop;

  wire [W_COL-1:0]   col1   = sd1[W_SHIFT +: W_COL];
  wire               unused_last = sd1[W_SCHED-1];   // layer ends come from layer_offset.mem
  wire [W_SHIFT-1:0] u1     = W_SHIFT'(g1) + sd1[W_SHIFT-1:0];   // (g + s) mod Z
  wire [W_SHIFT-1:0] u1_lo  = u1 & W_SHIFT'(G - 1);
  wire [WNH-1:0]     rot1   = WNH'(u1 >> WG);
  wire [WA-1:0]      addr1  = WA'(col1) * WA'(G) + WA'(u1_lo);
  wire [WSA-1:0]     saddr1 = (WSA'(lstart1) + WSA'(e1)) * WSA'(G) + WSA'(g1);

  // ================================================================ group slots
  logic               slot_busy  [2];   // claimed by a read job, until its write group finishes
  logic               slot_ready [2];   // read done, waiting for the write engine
  logic [W_LAYER-1:0] slot_l     [2];
  logic [WG-1:0]      slot_g     [2];
  logic [WN-1:0]      slot_n     [2];
  logic               slot_first [2], slot_last [2];
  logic [1:0][NH*REC_W-1:0] rec_wr;    // phase 2: new record per slot

  // ================================================================ record prefetch / commit
  typedef enum logic [1:0] {PF_EMPTY, PF_FILL, PF_READY, PF_TAKEN} pf_state_t;
  pf_state_t          pf_state;
  logic [REC_PW-1:0]  rec_pf;          // next read group's old record, shifted in beat by beat
  logic [NH*REC_W-1:0] rec_cur;        // old record of the group in phase 1 (lanes)
  logic [WRB-1:0]     pf_iss, pf_cap;  // beats issued / captured
  logic [WROW-1:0]    pf_row;
  logic               pf_rv;           // read data arrives this cycle
  logic               pf_fi;           // the prefetched group is in iteration 0: its record is zero
  logic [REC_BW-1:0]  rec_q;           // block RAM output register
  logic               wc_busy;         // commit in progress
  logic [WRB-1:0]     wc_beat;
  logic [WROW-1:0]    wc_row, wst_row;
  logic               wc_slot;

  // ================================================================ write engine
  logic               w_head;           // next slot to write
  logic               w_run;
  logic [W_EOFF-1:0]  w_lstart;
  logic [WE-1:0]      w_deg, w_e;
  logic [WG-1:0]      w_g;
  logic               w_slot, w_lastgrp;
  logic               wv1, wlast1, wslot1, wlg1;
  logic [WE-1:0]      we1;
  logic [WG-1:0]      wg1;
  logic [W_SCHED-1:0] wsd1;
  logic               wv2, wlast2, wslot2, wlg2;
  logic [WE-1:0]      we2;
  logic [WNH-1:0]     wrot2;
  logic [WA-1:0]      waddr2;
  logic [NH*(APP_W+1)-1:0] q2;
  logic [MB-1:0]      cmask2;
  logic [NH-1:0]      wpar;
  logic               wfin, wfin_last;
  wire                et_go = wfin && wfin_last;   // a layer's writes are complete: run early termination
  wire                wok_f = wok && !(|wpar);     // the layer's final verified flag

  wire w_ok_start = slot_ready[w_head] && !dec_stop &&
                    (!slot_first[w_head] || et_n >= slot_n[w_head]) &&
                    (!w_run || (w_e == w_deg - WE'(1)));
  wire w_start    = w_ok_start;

  localparam int REL_D = 5;
  wire [WE-1:0]      w_rel  = (w_deg > WE'(REL_D)) ? w_deg - WE'(REL_D) : '0;
  wire [W_COL-1:0]   wcol1  = wsd1[W_SHIFT +: W_COL];
  wire               unused_wlast = wsd1[W_SCHED-1];
  wire [W_SHIFT-1:0] wu1    = W_SHIFT'(wg1) + wsd1[W_SHIFT-1:0];
  wire [W_SHIFT-1:0] wu1_lo = wu1 & W_SHIFT'(G - 1);
  wire [WNH-1:0]     wrot1  = WNH'(wu1 >> WG);
  wire [WA-1:0]      waddr1 = WA'(wcol1) * WA'(G) + WA'(wu1_lo);

  // ================================================================ lanes
  logic [NH*REC_W-1:0] rec_new;
  logic [NH*APP_W-1:0] lane_l, lane_q, lane_a;
  logic [NH-1:0]       lane_hd, lane_snew, lane_flip, lane_neg;
  wire  in_rd2  = v2 && mode2 == M_RD;
  wire  in_sat2 = v2 && mode2 == M_SAT;
  wire  first_e2 = e2 == '0;
  assign lane_l = rot_banks_r(app_rdata, rot2);

  wire [NH*REC_W-1:0] rec_wr_sel = wslot2 ? rec_wr[1] : rec_wr[0];   // one slot select, then per-lane slices
  for (genvar t = 0; t < NH; t++) begin : g_lane
    wire [APP_W:0] qe = q2[t*(APP_W+1) +: (APP_W+1)];
    logic unused_par;
    qcldpc_dec_lane #(.APP_W(APP_W), .MAG_W(MAG_W), .IDX_W(IDX_W), .NORM_NUM(NORM_NUM), .NORM_SHIFT(NORM_SHIFT)) u_lane (
      .clk,
      .rd_start(first_e2), .rd_en(in_rd2), .rd_e(IDX_W'(e2)),
      .rd_l($signed(lane_l[t*APP_W +: APP_W])),
      .rd_rec(rec_cur[t*REC_W +: REC_W]),   // zero in iteration 0 (prefetch)
      .rd_sgn(fi2 ? 1'b0 : sgn2[t]),
      .rd_q(lane_q[t*APP_W +: APP_W]), .rd_hd(lane_hd[t]), .rd_snew(lane_snew[t]),
      .new_rec(rec_new[t*REC_W +: REC_W]), .row_par(unused_par),
      .wr_en(wv2), .wr_e(IDX_W'(we2)), .wr_rec(rec_wr_sel[t*REC_W +: REC_W]),
      .wr_q($signed(qe[APP_W-1:0])), .wr_hd(qe[APP_W]),
      .wr_a(lane_a[t*APP_W +: APP_W]), .wr_flip(lane_flip[t])
    );
    assign lane_neg[t] = lane_a[t*APP_W + APP_W - 1];
  end

  logic [NH*(APP_W+1)-1:0] q_word;
  always_comb begin
    for (int t = 0; t < NH; t++) q_word[t*(APP_W+1) +: (APP_W+1)] = {lane_hd[t], lane_q[t*APP_W +: APP_W]};
  end

  // ================================================================ read scheduler
  logic [WN-1:0]      rs_n;             // global index of the layer being read
  logic [W_LAYER-1:0] rs_l;
  logic [WG:0]        rs_k;
  logic               rs_slot, rs_on;
  wire rs_barrier_ok = (rs_k != '0) || (et_n + WN'(1) >= rs_n);
  wire rs_req = rs_on && !dec_stop && (rs_n < limit_layers) && rs_barrier_ok && !slot_busy[rs_slot] &&
                (pf_state == PF_READY);   // its old record is prefetched

  // ================================================================ early-termination controller
  typedef enum logic [3:0] {E_IDLE, E_CHK_SEL, E_CHK_GO, E_CHK_WAIT, E_CHK_DONE, E_ARM, E_FINISH} et_state_t;
  et_state_t          et_state;
  wire                et_busy = et_state != E_IDLE;
  logic [W_LAYER-1:0] et_l;             // layer being processed
  logic [W_LAYER-1:0] ck_layer;
  logic [WG:0]        ck_k;
  logic               ck_bad;

  // ================================================================ chain-fix state
  logic [W_LAYER-1:0] un_l [MAXUNSAT + 1];  // unsatisfied rows (layer, row offset)
  logic [W_SHIFT-1:0] un_i [MAXUNSAT + 1];
  logic [WR5-1:0]     n_un;
  logic [W_LAYER-1:0] wk_l [MAXW];      // working set for one candidate
  logic [W_SHIFT-1:0] wk_i [MAXW];
  logic [WR5-1:0]     n_wk;
  logic               cd_none [MAXCD];  // candidate: no kb flip
  logic [W_SHIFT-1:0] cd_u    [MAXCD];  // candidate: kb bit u
  logic [WR5-1:0]     n_cd, ci;
  logic [WR5-1:0]     si, sj, sb;       // selection sort
  logic [WR5-1:0]     ri;               // candidate generation: row
  logic [1:0]         rk;               // candidate generation / toggles: kb edge
  logic [NH-1:0]      scan;             // unsatisfied lanes of the swept group
  logic [W_COL-1:0]   fl_col [MAXFL];
  logic [W_SHIFT-1:0] fl_off [MAXFL];
  logic [APP_W-1:0]   fl_old [MAXFL];
  logic [WFL-1:0]     n_fl, fi;
  logic [WR5-1:0]     pm;               // flip generation: pair
  logic [W_LAYER:0]   fj;               // flip generation: chain position
  logic               cf_verify;        // sweep: verify (stop at first unsat) vs collect

  wire [W_SHIFT-1:0] fl_lo = fl_off[fi] & W_SHIFT'(G - 1);
  wire [WA-1:0]  fl_addr = WA'(fl_col[fi]) * WA'(G) + WA'(fl_lo);
  wire [WNH-1:0] fl_bank = WNH'(fl_off[fi] >> WG);
  wire           sweep_last = (grp_k == (WG+1)'(G - 1)) && (sw_layer == W_LAYER'(MB - 1));

  // ================================================================ read-engine request mux
  // priority: chain fix, early-termination check passes, read scheduler
  always_comb begin
    re_req          = 1'b0;
    re_req_mode     = M_SAT;
    re_req_l        = sw_layer;
    re_req_g        = WG'(grp_k);
    re_req_slot     = 1'b0;
    re_req_fi       = 1'b0;
    re_req_n        = '0;
    re_req_lastgrp  = 1'b0;
    re_req_firstgrp = 1'b0;
    if (state == S_CF_GO) begin
      re_req = 1'b1;
    end else if (et_state == E_CHK_GO) begin
      re_req   = 1'b1;
      re_req_l = ck_layer;
      re_req_g = WG'(ck_k);
    end else if (rs_req) begin
      re_req          = 1'b1;
      re_req_mode     = M_RD;
      re_req_l        = rs_l;
      re_req_g        = gstart_rom[rs_l] + WG'(rs_k);
      re_req_slot     = rs_slot;
      re_req_fi       = rs_n < WN'(MB);
      re_req_n        = rs_n;
      re_req_lastgrp  = rs_k == (WG+1)'(G - 1);
      re_req_firstgrp = rs_k == '0;
    end
  end
  wire rs_acc = re_acc && (state != S_CF_GO) && (et_state != E_CHK_GO);

  // ================================================================ output pass
  // Reads the G words of each info column (APP signs) into one of two column
  // buffers while the other is sent, DATA_W bits per beat; then one status beat.
  logic [$clog2(KB+1)-1:0]        or_col;        // read side: column, word
  logic [WG:0]                    or_a;
  logic                           or_buf;
  logic                           orv, orv_last, orv_buf;   // read data arriving this cycle
  logic [WG-1:0]                  orv_a;
  logic [1:0][Z-1:0]              obits;
  logic                           obuf_full [2];
  logic                           oe_buf;        // send side
  logic [$clog2(OBPB+1)-1:0]      ob;
  logic [$clog2(OUT_BEATS+1)-1:0] obeats;
  logic                           o_status;      // all info beats sent: status beat next
  // the send side's last beat of a buffer: the read side may refill it from this
  // cycle on (its first capture lands a clock later)
  wire  o_beat      = m_tvalid && m_tready && !o_status;
  wire  o_buf_last  = o_beat && (ob == $bits(ob)'(OBPB - 1) || obeats + 1'b1 == $bits(obeats)'(OUT_BEATS));
  wire  or_iss = (state == S_OUT) && (or_col < $bits(or_col)'(KB)) &&
                 (!obuf_full[or_buf] || (o_buf_last && oe_buf == or_buf));

  always_comb begin
    m_tvalid = 1'b0;
    m_tdata  = '0;
    m_tlast  = 1'b0;
    if (state == S_OUT && o_status) begin
      m_tvalid       = 1'b1;
      m_tdata[15:0]  = layers_done;
      m_tdata[16]    = converged;
      m_tdata[17]    = rescued;
      m_tdata[31:24] = (checks > 16'd255) ? 8'd255 : checks[7:0];
      m_tlast        = 1'b1;
    end else if (state == S_OUT && obuf_full[oe_buf]) begin
      m_tvalid = 1'b1;
      m_tdata  = obits[oe_buf][DATA_W * int'(ob) +: DATA_W];
    end
  end
  assign frame_done    = (state == S_OUT) && o_status && m_tready;
  assign dec_start     = state == S_INIT;
  assign busy          = (state != S_IDLE) || ld_busy || ld_done;
  assign res_converged = converged;
  assign res_rescued   = rescued;
  assign res_layers    = layers_done;
  assign res_checks    = checks;
  always_comb begin
    case (state)
      S_IDLE:                     phase = (ld_busy || ld_done) ? 2'd1 : 2'd0;
      S_OUT_START, S_OUT:         phase = 2'd3;
      default:                    phase = 2'd2;
    endcase
  end

  // APP write port
  always_comb begin
    logic [APP_W-1:0] v;
    app_we    = 1'b0;
    app_waddr = waddr2;
    app_wdata = rot_banks_l(lane_a, wrot2);
    v         = app_rdata[APP_W * int'(fl_bank) +: APP_W];
    if (ld_wr) begin
      app_we    = 1'b1;
      app_waddr = WA'(ld_col) * WA'(G) + WA'(ld_a);
      for (int b = 0; b < NH; b++) app_wdata[b*APP_W +: APP_W] = ld_word[b];
    end else if (wv2) begin
      app_we = 1'b1;
    end else if (state == S_CF_FWR || state == S_CF_UWR) begin
      app_we    = 1'b1;
      app_waddr = fl_addr;
      app_wdata = app_rdata;
      if (state == S_CF_FWR) v = (v == '0) ? '1 : APP_W'(-$signed(v));   // v -> -v, 0 -> -1
      else                   v = fl_old[fi];
      for (int b = 0; b < NH; b++)   // per-bank enable rather than a variable-offset insert
        if (fl_bank == WNH'(b)) app_wdata[b*APP_W +: APP_W] = v;
    end
  end

  // APP read port
  always_comb begin
    app_re    = 1'b0;
    app_raddr = addr1;
    if (v1) begin
      app_re = 1'b1;
    end else if (state == S_CF_FRD || state == S_CF_URD) begin
      app_re    = 1'b1;
      app_raddr = fl_addr;
    end else if (or_iss) begin
      app_re    = 1'b1;
      app_raddr = WA'(or_col) * WA'(G) + WA'(or_a);
    end
  end

  // trace taps
  assign tr_app_we    = wv2;
  assign tr_app_addr  = waddr2;
  assign tr_app_data  = app_wdata;
  assign tr_rec_we    = w_start;
  assign tr_rec_data  = w_head ? rec_wr[1] : rec_wr[0];
  assign tr_dec_end   = state == S_OUT_START;
  assign tr_post      = (state == S_CF_POST) && (fi < n_fl);
  assign tr_post_addr = fl_addr;
  assign tr_post_bank = fl_bank;

  // ================================================================ sequential: engines, scheduler, ET, load datapath
  wire run_init = state == S_INIT;
  always_ff @(posedge clk) begin
    tr_layer_done <= 1'b0;
    tr_check      <= 1'b0;
    sat_done      <= 1'b0;
    if (!rst_n || run_init) begin
      p_run    <= 1'b0;
      v1       <= 1'b0;
      v2       <= 1'b0;
      fin      <= 1'b0;
      w_run    <= 1'b0;
      wv1      <= 1'b0;
      wv2      <= 1'b0;
      wfin     <= 1'b0;
      w_head   <= 1'b0;
      rs_n     <= '0;
      rs_l     <= '0;
      rs_k     <= '0;
      rs_slot  <= 1'b0;
      rs_on    <= run_init;
      et_state <= E_IDLE;
      et_n     <= '0;
      dec_stop <= 1'b0;
      for (int s = 0; s < 2; s++) begin
        slot_busy[s]  <= 1'b0;
        slot_ready[s] <= 1'b0;
      end
      if (run_init) begin
        layers_done <= '0;
        checks      <= '0;
        ok          <= '0;
        failed      <= '0;
        armed       <= 1'b0;
        converged   <= 1'b0;
        rescued     <= 1'b0;
        limit_layers <= WN'(iter_limit) * WN'(MB);
      end
    end else begin
      // ---------------------------------------------------- read engine
      // stage 0
      if (re_acc) begin
        p_run    <= 1'b1;
        p_e      <= '0;
        p_g      <= re_req_g;
        p_lstart <= loff_rom[re_req_l];
        p_deg    <= WE'(loff_rom[int'(re_req_l) + 1] - loff_rom[re_req_l]);
        p_slot   <= re_req_slot;
        p_fi     <= re_req_fi;
        p_mode   <= re_req_mode;
        if (re_req_mode == M_RD) begin
          slot_busy[re_req_slot]  <= 1'b1;
          slot_l[re_req_slot]     <= re_req_l;
          slot_g[re_req_slot]     <= re_req_g;
          slot_n[re_req_slot]     <= re_req_n;
          slot_first[re_req_slot] <= re_req_firstgrp;
          slot_last[re_req_slot]  <= re_req_lastgrp;
        end
      end else if (p_run && p_e == p_deg - WE'(1)) begin
        p_run <= 1'b0;
      end
      v1 <= p_run;
      if (p_run) begin
        sd1     <= sched_rom[int'(p_lstart) + int'(p_e)];
        e1      <= p_e;
        g1      <= p_g;
        lstart1 <= p_lstart;
        slot1   <= p_slot;
        fi1     <= p_fi;
        mode1   <= p_mode;
        last1   <= p_e == p_deg - WE'(1);
        if (!(re_acc && p_e == p_deg - WE'(1))) p_e <= p_e + WE'(1);
      end
      // stage 1
      v2 <= v1;
      if (v1) begin
        e2     <= e1;
        rot2   <= rot1;
        saddr2 <= saddr1;
        sgn2   <= sgn_mem[saddr1];
        slot2  <= slot1;
        fi2    <= fi1;
        mode2  <= mode1;
        last2  <= last1;
      end
      // stage 2
      if (in_rd2) begin
        sgn_mem[saddr2]                  <= lane_snew;
        q_mem[int'(slot2) * MAX_DEG + int'(e2)] <= q_word;
      end
      if (in_sat2) par_acc <= (first_e2 ? '0 : par_acc) ^ lane_hd;
      fin      <= v2 && last2;
      fin_slot <= slot2;
      fin_mode <= mode2;
      // group finished
      if (fin) begin
        if (fin_mode == M_RD) begin
          for (int k = 0; k < 2; k++)
            if (fin_slot == 1'(k)) rec_wr[k] <= rec_new;
          slot_ready[fin_slot] <= 1'b1;
        end else begin
          sat_par  <= par_acc;
          sat_done <= 1'b1;
        end
      end

      // ---------------------------------------------------- read scheduler
      if (rs_acc) begin
        rs_slot <= !rs_slot;
        if (rs_k == (WG+1)'(G - 1)) begin
          rs_k <= '0;
          rs_n <= rs_n + WN'(1);
          rs_l <= (rs_l == W_LAYER'(MB - 1)) ? '0 : rs_l + 1'b1;
        end else begin
          rs_k <= rs_k + 1'b1;
        end
      end

      // ---------------------------------------------------- write engine
      if (w_start) begin
        w_run     <= 1'b1;
        w_e       <= '0;
        w_slot    <= w_head;
        w_g       <= slot_g[w_head];
        w_lstart  <= loff_rom[slot_l[w_head]];
        w_deg     <= WE'(loff_rom[int'(slot_l[w_head]) + 1] - loff_rom[slot_l[w_head]]);
        w_lastgrp <= slot_last[w_head];
        slot_ready[w_head] <= 1'b0;
        w_head    <= !w_head;
        wst_row   <= WROW'(int'(slot_l[w_head]) * G + int'(slot_g[w_head]));   // committed during write-back
        if (slot_first[w_head]) begin
          wok      <= 1'b1;
          clr_mask <= '0;
          et_l     <= slot_l[w_head];
        end
      end else if (w_run && w_e == w_deg - WE'(1)) begin
        w_run <= 1'b0;
      end
      // Release the slot REL_D edges before the write group ends: the next read
      // group into it then starts in lockstep with the write engine, so every
      // group's read-to-write latency stays a few cycles (the schedule is
      // hazard-free up to MAX_HAZARD_FREE_LATENCY) even after write stalls, and
      // its Q / record writes stay behind this group's reads of them.
      if (w_run && w_e == w_rel) slot_busy[w_slot] <= 1'b0;
      wv1 <= w_run;
      if (w_run) begin
        wsd1   <= sched_rom[int'(w_lstart) + int'(w_e)];
        we1    <= w_e;
        wg1    <= w_g;
        wslot1 <= w_slot;
        wlast1 <= w_e == w_deg - WE'(1);
        wlg1   <= w_lastgrp;
        if (!(w_start && w_e == w_deg - WE'(1))) w_e <= w_e + WE'(1);
      end
      wv2 <= wv1;
      if (wv1) begin
        we2    <= we1;
        wrot2  <= wrot1;
        waddr2 <= waddr1;
        q2     <= q_mem[int'(wslot1) * MAX_DEG + int'(we1)];
        cmask2 <= cmask_rom[wcol1];
        wslot2 <= wslot1;
        wlast2 <= wlast1;
        wlg2   <= wlg1;
      end
      if (wv2) begin
        wpar <= ((we2 == '0) ? '0 : wpar) ^ lane_neg;
        if (|lane_flip) clr_mask <= clr_mask | cmask2;   // never with a layer's first w_start
      end
      wfin      <= wv2 && wlast2;
      wfin_last <= wlg2;
      if (wfin) begin
        if (|wpar) wok <= 1'b0;
      end

      // ---------------------------------------------------- early termination
      case (et_state)
        E_IDLE: if (et_go) begin
          logic [MB-1:0] excl, ok_n, failed_n;
          excl            = clr_mask & ~(MB'(1) << et_l);
          ok_n            = ok & ~excl;
          failed_n        = failed & ~excl;
          ok_n[et_l]      = wok_f;
          failed_n[et_l]  = 1'b0;
          ok              <= ok_n;
          failed          <= failed_n;
          layers_done     <= layers_done + 16'd1;
          tr_layer_done   <= 1'b1;
          tr_layer_flag   <= wok_f;
          if (&ok_n) begin
            if (cfg_et_en) begin
              converged <= 1'b1;
              dec_stop  <= 1'b1;
            end else begin
              et_n <= et_n + WN'(1);   // all verified: no check pass, no arming
            end
          end else if (armed) begin
            armed         <= 1'b0;
            tr_check_mask <= '0;
            tr_check_pass <= '0;
            ck_layer      <= '0;
            et_state      <= E_CHK_SEL;
          end else begin
            if (clr_mask == '0 && (MB - popc(ok_n)) <= int'(cfg_et_k)) armed <= 1'b1;
            et_n <= et_n + WN'(1);
          end
        end
        E_CHK_SEL: begin   // next unverified, not failed layer >= ck_layer
          logic               found;
          logic [W_LAYER-1:0] x;
          found = 1'b0;
          x     = '0;
          for (int i = MB - 1; i >= 0; i--)
            if (i >= int'(ck_layer) && !ok[i] && !failed[i]) begin
              found = 1'b1;
              x     = W_LAYER'(i);
            end
          if (found) begin
            ck_layer <= x;
            ck_bad   <= 1'b0;
            ck_k     <= '0;
            et_state <= E_CHK_GO;
          end else begin
            et_state <= E_CHK_DONE;
          end
        end
        E_CHK_GO: if (re_acc) et_state <= E_CHK_WAIT;
        E_CHK_WAIT: if (sat_done) begin
          if (ck_k == (WG+1)'(G - 1)) begin
            tr_check_mask[ck_layer] <= 1'b1;
            if (!ck_bad && !(|sat_par)) begin
              tr_check_pass[ck_layer] <= 1'b1;
              ok[ck_layer]            <= 1'b1;
            end else begin
              failed[ck_layer] <= 1'b1;
            end
            if (ck_layer == W_LAYER'(MB - 1)) et_state <= E_CHK_DONE;
            else begin
              ck_layer <= ck_layer + 1'b1;
              et_state <= E_CHK_SEL;
            end
          end else begin
            ck_bad   <= ck_bad | (|sat_par);
            ck_k     <= ck_k + 1'b1;
            et_state <= E_CHK_GO;
          end
        end
        E_CHK_DONE: begin
          if (tr_check_mask != '0) begin
            checks         <= checks + 16'd1;
            tr_check       <= 1'b1;
            tr_check_after <= layers_done;
          end
          if (&ok) begin
            if (cfg_et_en) begin
              converged <= 1'b1;
              dec_stop  <= 1'b1;
              et_state  <= E_IDLE;
            end else begin
              et_state <= E_FINISH;
            end
          end else begin
            et_state <= E_ARM;
          end
        end
        E_ARM: begin
          if (clr_mask == '0 && (MB - popc(ok)) <= int'(cfg_et_k)) armed <= 1'b1;
          et_state <= E_FINISH;
        end
        E_FINISH: begin
          et_n     <= et_n + WN'(1);
          et_state <= E_IDLE;
        end
        default: et_state <= E_IDLE;
      endcase

      // convergence: discard read-ahead
      if (dec_stop) begin
        p_run <= 1'b0;
        v1    <= 1'b0;
        v2    <= 1'b0;
        fin   <= 1'b0;
        rs_on <= 1'b0;
        for (int s = 0; s < 2; s++) begin
          slot_busy[s]  <= 1'b0;
          slot_ready[s] <= 1'b0;
        end
      end
    end

  end

  wire dec_done = (dec_stop || (et_n == limit_layers && !et_busy)) && !p_run && !v1 && !v2 && !fin &&
                  !w_run && !wv1 && !wv2 && !wfin;

  // ================================================================ sequential: frame FSM
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state <= S_IDLE;
    end else begin
      case (state)
        S_IDLE: if (ld_done) state <= S_INIT;
        S_INIT: state <= S_RUN;          // engines, scheduler and ET reset in this cycle
        S_RUN:  if (dec_done) state <= S_DEC_END;
        S_DEC_END: begin
          if (!converged && cfg_cf_en) begin
            n_un      <= '0;
            sw_layer  <= '0;
            grp_k     <= '0;
            cf_verify <= 1'b0;
            state     <= S_CF_GO;
          end else begin
            state <= S_OUT_START;
          end
        end

        // ------------------------------------------------ chain fix
        S_CF_GO:   if (re_acc) state <= S_CF_WAIT;
        S_CF_WAIT: if (sat_done) begin
          if (cf_verify) begin
            if (|sat_par) begin            // a row is unsatisfied: undo, next candidate
              fi    <= '0;
              state <= S_CF_URD;
            end else if (sweep_last) begin // every row satisfied: accept
              fi    <= '0;
              state <= S_CF_POST;
            end else begin
              if (grp_k == (WG+1)'(G - 1)) begin
                grp_k    <= '0;
                sw_layer <= sw_layer + 1'b1;
              end else grp_k <= grp_k + 1'b1;
              state <= S_CF_GO;
            end
          end else begin
            scan  <= sat_par;
            state <= S_CF_SCAN;
          end
        end
        S_CF_SCAN: begin   // record the group's unsatisfied rows, lowest lane first
          if (scan == '0) begin
            if (sweep_last) begin
              if (n_un == '0) state <= S_OUT_START;    // nothing to fix
              else begin
                si    <= '0;
                sj    <= WR5'(1);
                sb    <= '0;
                state <= S_CF_SORT;
              end
            end else begin
              if (grp_k == (WG+1)'(G - 1)) begin
                grp_k    <= '0;
                sw_layer <= sw_layer + 1'b1;
              end else grp_k <= grp_k + 1'b1;
              state <= S_CF_GO;
            end
          end else begin
            logic [WNH-1:0] t;
            t = '0;
            for (int b = NH - 1; b >= 0; b--) if (scan[b]) t = WNH'(b);
            scan[t] <= 1'b0;
            if (n_un == WR5'(MAXUNSAT)) state <= S_OUT_START;   // more than 16: give up
            else begin
              un_l[n_un] <= sw_layer;
              un_i[n_un] <= W_SHIFT'(int'(grp_k) + G * int'(t));
              n_un       <= n_un + 1'b1;
            end
          end
        end
        S_CF_SORT: begin   // selection sort of the unsatisfied rows by (layer, offset)
          if (si + WR5'(1) >= n_un) begin
            n_cd       <= WR5'(1);
            cd_none[0] <= 1'b1;
            cd_u[0]    <= '0;
            ri         <= '0;
            rk         <= '0;
            state      <= S_CF_CAND;
          end else begin
            logic [WR5-1:0] b;
            b = ({un_l[sj], un_i[sj]} < {un_l[sb], un_i[sb]}) ? sj : sb;
            if (sj + WR5'(1) == n_un) begin
              un_l[si] <= un_l[b];
              un_i[si] <= un_i[b];
              un_l[b]  <= un_l[si];
              un_i[b]  <= un_i[si];
              si       <= si + WR5'(1);
              sb       <= si + WR5'(1);
              sj       <= si + WR5'(2);
            end else begin
              sb <= b;
              sj <= sj + WR5'(1);
            end
          end
        end
        S_CF_CAND: begin   // candidates: none, then kb bits implied by each row in order
          if (ri == n_un) begin
            ci    <= '0;
            state <= S_CF_BUILD;
          end else begin
            if (un_l[ri] == kb_layer(rk)) begin
              logic [W_SHIFT-1:0] u;
              logic               dup;
              u   = un_i[ri] + kb_shift(rk);
              dup = 1'b0;
              for (int c = 1; c < MAXCD; c++)
                if (WR5'(c) < n_cd && cd_u[c] == u) dup = 1'b1;
              if (!dup) begin
                cd_none[n_cd] <= 1'b0;
                cd_u[n_cd]    <= u;
                n_cd          <= n_cd + WR5'(1);
              end
            end
            if (rk == 2'd2) begin
              rk <= '0;
              ri <= ri + WR5'(1);
            end else rk <= rk + 2'd1;
          end
        end
        S_CF_BUILD: begin  // working set = unsatisfied rows
          for (int r = 0; r < MAXUNSAT; r++) begin
            wk_l[r] <= un_l[r];
            wk_i[r] <= un_i[r];
          end
          n_wk <= n_un;
          rk   <= '0;
          state <= cd_none[ci] ? S_CF_PSORT : S_CF_TOG;
          si   <= '0;
          sj   <= WR5'(1);
          sb   <= '0;
        end
        S_CF_TOG: begin    // toggle the rows of kb bit u
          logic [W_LAYER-1:0] tl;
          logic [W_SHIFT-1:0] ti;
          logic               hit;
          logic [WR5-1:0]     at;
          tl  = kb_layer(rk);
          ti  = cd_u[ci] - kb_shift(rk);
          hit = 1'b0;
          at  = '0;
          for (int r = MAXW - 1; r >= 0; r--)
            if (WR5'(r) < n_wk && wk_l[r] == tl && wk_i[r] == ti) begin
              hit = 1'b1;
              at  = WR5'(r);
            end
          if (hit) begin               // remove: move the last entry into its place
            wk_l[at] <= wk_l[n_wk - WR5'(1)];
            wk_i[at] <= wk_i[n_wk - WR5'(1)];
            n_wk     <= n_wk - WR5'(1);
          end else begin
            wk_l[n_wk] <= tl;
            wk_i[n_wk] <= ti;
            n_wk       <= n_wk + WR5'(1);
          end
          if (rk == 2'd2) state <= S_CF_PSORT;
          rk <= rk + 2'd1;
        end
        S_CF_PSORT: begin  // selection sort of the working set by (offset, layer)
          if (si + WR5'(1) >= n_wk) begin
            state <= S_CF_PCHK;
          end else begin
            logic [WR5-1:0] b;
            b = ({wk_i[sj], wk_l[sj]} < {wk_i[sb], wk_l[sb]}) ? sj : sb;
            if (sj + WR5'(1) == n_wk) begin
              wk_l[si] <= wk_l[b];
              wk_i[si] <= wk_i[b];
              wk_l[b]  <= wk_l[si];
              wk_i[b]  <= wk_i[si];
              si       <= si + WR5'(1);
              sb       <= si + WR5'(1);
              sj       <= si + WR5'(2);
            end else begin
              sb <= b;
              sj <= sj + WR5'(1);
            end
          end
        end
        S_CF_PCHK: begin   // every offset holds an even number of rows?
          logic good;
          good = !n_wk[0];
          for (int m = 0; m < MAXW / 2; m++)
            if (WR5'(2 * m + 1) < n_wk && wk_i[2*m] != wk_i[2*m+1]) good = 1'b0;
          if (!good) state <= S_CF_NEXTC;
          else begin
            if (!cd_none[ci]) begin
              fl_col[0] <= W_COL'(KB);
              fl_off[0] <= cd_u[ci];
              n_fl      <= WFL'(1);
            end else begin
              n_fl <= '0;
            end
            pm    <= '0;
            fj    <= (W_LAYER+1)'(wk_l[0]) + 1'b1;
            state <= S_CF_FGEN;
          end
        end
        S_CF_FGEN: begin   // flips: chain bits kb+a+1 .. kb+b at offset t, pair by pair
          if ({pm, 1'b0} >= {1'b0, n_wk}) begin
            fi    <= '0;
            state <= S_CF_FRD;
          end else if (fj <= (W_LAYER+1)'(wk_l[2*pm+1])) begin
            fl_col[n_fl] <= W_COL'(KB) + W_COL'(fj);
            fl_off[n_fl] <= wk_i[2*pm];
            n_fl         <= n_fl + WFL'(1);
            fj           <= fj + 1'b1;
          end else begin
            pm <= pm + WR5'(1);
            fj <= (W_LAYER+1)'(wk_l[2*(pm+WR5'(1))]) + 1'b1;
          end
        end
        S_CF_FRD: state <= S_CF_FWR;   // read the word of flip fi
        S_CF_FWR: begin                // save the old value, write the flipped one
          fl_old[fi] <= app_rdata[APP_W * int'(fl_bank) +: APP_W];
          if (fi + WFL'(1) == n_fl) begin
            sw_layer  <= '0;
            grp_k     <= '0;
            cf_verify <= 1'b1;
            state     <= S_CF_GO;
          end else begin
            fi    <= fi + WFL'(1);
            state <= S_CF_FRD;
          end
        end
        S_CF_URD: state <= S_CF_UWR;
        S_CF_UWR: begin                // restore the old value
          if (fi + WFL'(1) == n_fl) state <= S_CF_NEXTC;
          else begin
            fi    <= fi + WFL'(1);
            state <= S_CF_URD;
          end
        end
        S_CF_NEXTC: begin
          if (ci + WR5'(1) == n_cd) state <= S_OUT_START;     // no candidate worked
          else begin
            ci    <= ci + WR5'(1);
            state <= S_CF_BUILD;
          end
        end
        S_CF_POST: begin               // report the accepted flips, in order
          if (fi == n_fl) begin
            converged <= 1'b1;
            rescued   <= 1'b1;
            state     <= S_OUT_START;
          end else fi <= fi + WFL'(1);
        end

        // ------------------------------------------------ output
        S_OUT_START: state <= S_OUT;
        S_OUT:       if (frame_done) state <= ld_done ? S_INIT : S_IDLE;
        default: state <= S_IDLE;
      endcase
    end
  end

  // ================================================================ record prefetch and commit
  // Prefetch: from EMPTY, read the next RS group's record (REC_BEATS beats,
  // shifted into rec_pf); READY gates that group's acceptance; on its first
  // edge entering phase 1 the record moves to rec_cur and the next prefetch
  // starts. Commit: from the first write-back edge of a group, its new record
  // (rec_wr_sel, the slot the write engine is on) is written beat by beat.
  wire [WG-1:0]       pf_tg     = gstart_rom[rs_l] + WG'(rs_k);
  wire                pf_start  = (pf_state == PF_EMPTY) && rs_on && !dec_stop;
  wire                pf_iss_en = pf_start || (pf_state == PF_FILL && pf_iss != WRB'(REC_BEATS));
  wire [WROW-1:0]     pf_row_now = pf_start ? WROW'(int'(rs_l) * G + int'(pf_tg)) : pf_row;
  localparam int WRA = $clog2(MB * G * REC_BEATS);
  wire [WRA-1:0]      rec_raddr = WRA'(int'(pf_row_now) * REC_BEATS + (pf_start ? 0 : int'(pf_iss)));
  wire [WRA-1:0]      rec_waddr = WRA'(int'(wc_row) * REC_BEATS + int'(wc_beat));
  wire [REC_PW-1:0]   rec_wr_pad = REC_PW'(rec_wr_sel);
  logic [REC_BW-1:0]  wbeats [REC_BEATS];
  always_comb begin
    for (int i = 0; i < REC_BEATS; i++) wbeats[i] = rec_wr_pad[i*REC_BW +: REC_BW];
  end

  always_ff @(posedge clk) begin   // the record RAM: one read port, one write port
    if (pf_iss_en) rec_q <= rec_mem[rec_raddr];
    if (wc_busy)   rec_mem[rec_waddr] <= wbeats[wc_beat];
  end

  always_ff @(posedge clk) begin
    if (!rst_n || state == S_INIT) begin
      pf_state <= PF_EMPTY;
      pf_rv    <= 1'b0;
      wc_busy  <= 1'b0;
    end else begin
      pf_rv <= pf_iss_en;
      if (pf_rv) begin
        rec_pf <= {pf_fi ? REC_BW'(0) : rec_q, rec_pf[REC_PW-1:REC_BW]};
        pf_cap <= pf_cap + 1'b1;
      end
      case (pf_state)
        PF_EMPTY: if (pf_start) begin
          pf_fi    <= rs_n < WN'(MB);
          pf_row   <= pf_row_now;
          pf_iss   <= WRB'(1);
          pf_cap   <= '0;
          pf_state <= PF_FILL;
        end
        PF_FILL: begin
          if (pf_iss != WRB'(REC_BEATS)) pf_iss <= pf_iss + 1'b1;
          if (pf_rv && pf_cap == WRB'(REC_BEATS - 1)) pf_state <= PF_READY;
        end
        PF_READY: if (rs_acc) pf_state <= PF_TAKEN;
        PF_TAKEN: if (v1 && e1 == '0 && mode1 == M_RD) begin
          rec_cur  <= rec_pf[NH*REC_W-1:0];
          pf_state <= PF_EMPTY;
        end
        default: pf_state <= PF_EMPTY;
      endcase
      // commit
      if (wv2 && we2 == '0) begin
        wc_busy <= 1'b1;
        wc_beat <= '0;
        wc_row  <= wst_row;
        wc_slot <= wslot2;
      end else if (wc_busy) begin
        wc_beat <= wc_beat + 1'b1;
        if (wc_beat == WRB'(REC_BEATS - 1)) wc_busy <= 1'b0;
      end
    end
  end

`ifndef SYNTHESIS
  always_ff @(posedge clk) begin
    if (rst_n && state != S_INIT) begin
      if (wv2 && we2 == '0 && wc_busy)
        $fatal(1, "qcldpc_dec_core: record commit still running when the next group starts");
      if (wc_busy && wslot2 != wc_slot)
        $fatal(1, "qcldpc_dec_core: record commit outlived its write group");
    end
  end
`endif

  // ================================================================ sequential: loader
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      gb_cnt   <= '0;
      ld_busy  <= 1'b0;
      ld_done  <= 1'b0;
      asm_full <= '{1'b0, 1'b0};
      ab_fill  <= 1'b0;
      ab_wr    <= 1'b0;
    end else begin
      if (state == S_INIT) ld_done <= 1'b0;   // the decoder takes the frame
      // gearbox: beats in, CK-pattern chunks out
      if (ld_en) begin
        logic [BUF_W-1:0] g;
        logic [WBUF-1:0]  c;
        g = gb;
        c = gb_cnt;
        if (can_emit && !chunk_short) begin
          g = g >> chunk_bits;
          c = c - chunk_bits;
        end
        if (accept) begin
          g = g | (BUF_W'(s_tdata) << {c[WBUF-1:LDW], LDW'(0)});   // c is a multiple of DATA_W
          c = c + WBUF'(DATA_W);
        end
        gb     <= g;
        gb_cnt <= c;
      end
      if (frame_start) begin
        rd_soft      <= cfg_soft;
        iter_limit   <= ((cfg_soft ? cfg_iter_soft : cfg_iter_hard) == 8'd0) ? 8'd1
                                                                            : (cfg_soft ? cfg_iter_soft : cfg_iter_hard);
        ld_busy      <= 1'b1;
        in_beats     <= WIB'(1);
        chunk        <= '0;
        chunk_in_col <= '0;
        ld_col       <= '0;
        ld_a         <= '0;
      end else if (accept) begin
        in_beats <= in_beats + WIB'(1);
      end
      // a chunk into the assembler being filled
      if (can_emit) begin
        for (int c = 0; c < CPC; c++)   // constant indices: one enable per chunk slot
          if (chunk_in_col == $bits(chunk_in_col)'(c)) begin
            for (int p = 0; p < CK; p++)
              for (int k = 0; k < 2; k++)
                if (ab_fill == 1'(k)) asm_pat[k][c * CK + p] <= rd_soft ? gb[3*p +: 3] : {2'b00, gb[p]};
            for (int k = 0; k < 2; k++)
              if (ab_fill == 1'(k)) asm_sh[k][c] <= chunk_short;
          end
        chunk <= chunk + 1'b1;
        if (chunk_in_col == $bits(chunk_in_col)'(CPC - 1)) begin
          chunk_in_col      <= '0;
          asm_full[ab_fill] <= 1'b1;
          ab_fill           <= !ab_fill;
        end else begin
          chunk_in_col <= chunk_in_col + 1'b1;
        end
      end
      // the other assembler into the APP RAM
      if (ld_wr) begin
        ld_a <= ld_a + 1'b1;
        if (ld_a == $bits(ld_a)'(G - 1)) begin
          ld_a            <= '0;
          ld_col          <= ld_col + 1'b1;
          asm_full[ab_wr] <= 1'b0;
          ab_wr           <= !ab_wr;
          if (ld_col == $bits(ld_col)'(NB - 1)) begin
            ld_busy <= 1'b0;
            ld_done <= 1'b1;
          end
        end
      end
    end
  end

  // ================================================================ sequential: output pass
  always_ff @(posedge clk) begin
    if (!rst_n || state == S_OUT_START) begin
      or_col    <= '0;
      or_a      <= '0;
      or_buf    <= 1'b0;
      orv       <= 1'b0;
      obuf_full <= '{1'b0, 1'b0};
      oe_buf    <= 1'b0;
      ob        <= '0;
      obeats    <= '0;
      o_status  <= 1'b0;
      out_cols  <= '0;
      out_pend  <= rst_n;    // set at S_OUT_START, cleared once every info column is read
    end else begin
      // read side: issue, then capture the APP signs one clock later
      orv      <= or_iss;
      orv_a    <= WG'(or_a);
      orv_buf  <= or_buf;
      orv_last <= or_a == (WG+1)'(G - 1);
      if (or_iss) begin
        or_a <= or_a + 1'b1;
        if (or_a == (WG+1)'(G - 1)) begin
          or_a     <= '0;
          or_col   <= or_col + 1'b1;
          or_buf   <= !or_buf;
          out_cols <= out_cols + 1'b1;
          if (or_col == $bits(or_col)'(KB - 1)) out_pend <= 1'b0;
        end
      end
      if (orv) begin
        // constant bit indices: one decoded write enable per word position
        for (int a = 0; a < G; a++)
          if (orv_a == WG'(a))
            for (int k = 0; k < 2; k++)
              if (orv_buf == 1'(k))
                for (int b = 0; b < NH; b++) obits[k][a + G * b] <= app_rdata[b*APP_W + APP_W - 1];
        if (orv_last) obuf_full[orv_buf] <= 1'b1;
      end
      // send side
      if (o_beat) begin
        obeats <= obeats + 1'b1;
        ob     <= ob + 1'b1;
        if (o_buf_last) begin
          ob                <= '0;
          obuf_full[oe_buf] <= 1'b0;
          oe_buf            <= !oe_buf;
        end
        if (obeats + 1'b1 == $bits(obeats)'(OUT_BEATS)) o_status <= 1'b1;
      end
    end
  end

`ifndef SYNTHESIS
  // ---------------------------------------------------------------- hazard monitor (simulation only)
  // A word read by a phase-1 group is pending until that group writes it back.
  // Any read of a pending word would see stale data: the schedule must prevent it.
  logic [NB*G-1:0] pending;
  always_ff @(posedge clk) begin
    if (!rst_n || state == S_INIT) pending <= '0;
    else begin
      if (v1) begin
        // check passes may read words of the layer being read ahead: they
        // must see the state before it, which they do (its writes wait for ET)
        if (mode1 == M_RD && pending[addr1]) begin
          $display("qcldpc_dec_core: read slot %0d edge %0d, reading layer index %0d, ET at %0d", slot1, e1, rs_n, et_n);
          $fatal(1, "qcldpc_dec_core: APP read hazard at word %0d", addr1);
        end
        if (mode1 == M_RD) pending[addr1] <= 1'b1;
      end
      if (wv2) pending[waddr2] <= 1'b0;
    end
  end
`endif
endmodule
