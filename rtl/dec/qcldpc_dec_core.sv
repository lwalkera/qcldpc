// Layered normalised min-sum QC-LDPC decoder core, bit-exact with
// FixedDecoder (src/decoder.cpp): schedule order, flags + check early
// termination, parity-chain post-processing, input LUT. See
// docs/architecture.md section 4 and rtl/README.md.
//
// This first version runs one group at a time through a two-stage pass
// engine (phase-1 reads, record commit, phase-2 writes, then the next group):
// no read/write overlap, so it is sequentially exact by construction. The
// overlapped pipeline (architecture section 4.4) is a later step.
//
// Frame: LOAD (read patterns -> LLR LUT -> APP RAM) -> layers with early
// termination and read-only check passes -> chain fix if not converged ->
// OUTPUT (hard decisions of the info bits, then one status beat with tlast).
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
  // configuration (sampled at frame start)
  input  logic              cfg_soft,          // 0: 1-bit hard read, 1: 3-bit soft read
  input  logic [8*CH_W-1:0] cfg_lut,           // entry p at [p*CH_W +: CH_W], two's complement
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
  output logic [1:0]        phase,             // 0 idle, 1 load, 2 decode (incl. chain fix), 3 output
  output logic              frame_start,       // pulse: first beat of a frame accepted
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
  logic [NH*REC_W-1:0]     rec_mem [MB * G];        // compressed C2V record per group
  logic [NH-1:0]           sgn_mem [NUM_CIRC * G];  // C2V sign per edge
  logic [NH*(APP_W+1)-1:0] q_mem   [MAX_DEG];       // {hd, Q} per lane, one group

  logic                app_re, app_we;
  logic [WA-1:0]       app_raddr, app_waddr;
  logic [NH*APP_W-1:0] app_rdata, app_wdata;
  always_ff @(posedge clk) begin
    if (app_re) app_rdata <= app_mem[app_raddr];
    if (app_we) app_mem[app_waddr] <= app_wdata;
  end

  // ================================================================ helpers
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic [NH*APP_W-1:0] rot_banks_r(input logic [NH*APP_W-1:0] w, input logic [WNH-1:0] r);
    logic [2*NH*APP_W-1:0] ww;   // lane t <- bank (r + t) mod NH
    ww = {w, w} >> (APP_W * int'(r));
    return ww[NH*APP_W-1:0];
  endfunction
  function automatic logic [NH*APP_W-1:0] rot_banks_l(input logic [NH*APP_W-1:0] w, input logic [WNH-1:0] r);
    logic [2*NH*APP_W-1:0] ww;   // bank (r + t) mod NH <- lane t
    ww = {w, w} << (APP_W * int'(r));
    return ww[2*NH*APP_W-1 -: NH*APP_W];
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */
  function automatic int popc(input logic [MB-1:0] v);
    int n = 0;
    for (int i = 0; i < MB; i++) n += int'(v[i]);
    return n;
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
    S_IDLE, S_LOAD, S_LOAD_WR, S_INIT,
    S_LAYER, S_RD_GO, S_RD_WAIT, S_COMMIT, S_WR_GO, S_WR_WAIT, S_GRP_END, S_LAYER_END,
    S_CHK_SEL, S_CHK_GO, S_CHK_WAIT, S_CHK_DONE, S_ARM, S_NEXT, S_DEC_END,
    S_CF_GO, S_CF_WAIT, S_CF_SCAN, S_CF_SORT, S_CF_CAND, S_CF_BUILD, S_CF_TOG, S_CF_PSORT,
    S_CF_PCHK, S_CF_FGEN, S_CF_FRD, S_CF_FWR, S_CF_URD, S_CF_UWR, S_CF_NEXTC, S_CF_POST,
    S_OUT_START, S_OUT_RD, S_OUT_LAST, S_OUT_BEATS, S_OUT_STATUS
  } state_t;
  state_t state;

  logic       rd_soft;                 // latched read mode
  logic [7:0] iter_limit;

  // ================================================================ load
  logic [BUF_W-1:0]  gb;
  logic [WBUF-1:0]   gb_cnt;
  logic [$clog2(NCHUNK+1)-1:0] chunk;
  logic [$clog2(CPC+1)-1:0]    chunk_in_col;
  logic [APP_W-1:0]  asm_llr [Z];
  logic [WIB-1:0]    in_beats;
  logic [WG:0]       ld_a;
  logic [$clog2(NB+1)-1:0] ld_col;

  wire            rb3         = (state == S_IDLE) ? cfg_soft : rd_soft;
  wire [WIB-1:0]  frame_beats = rb3 ? WIB'(MAXBEATS) : WIB'(N_TX / DATA_W);
  wire [WBUF-1:0] chunk_bits  = rb3 ? WBUF'(3 * CK) : WBUF'(CK);
  wire chunk_short = (chunk >= $bits(chunk)'(SH_LO)) && (chunk < $bits(chunk)'(SH_HI));
  wire can_emit    = (state == S_LOAD) && (chunk < $bits(chunk)'(NCHUNK)) && (chunk_short || gb_cnt >= chunk_bits);
  wire [WBUF-1:0] gb_after = (can_emit && !chunk_short) ? gb_cnt - chunk_bits : gb_cnt;
  wire load_room = ({1'b0, gb_after} + (WBUF+1)'(DATA_W)) <= (WBUF+1)'(BUF_W);
  assign s_tready = enable && ((state == S_IDLE) || (state == S_LOAD && in_beats != frame_beats && load_room));
  wire accept       = s_tvalid && s_tready;
  wire last_in_beat = (state == S_IDLE) ? (frame_beats == WIB'(1)) : (in_beats == frame_beats - WIB'(1));
  assign err_tlast_early   = accept && s_tlast && !last_in_beat;
  assign err_tlast_missing = accept && !s_tlast && last_in_beat;
  assign frame_start       = accept && (state == S_IDLE);

  logic [APP_W-1:0] chunk_llr [CK];
  always_comb begin
    for (int p = 0; p < CK; p++) begin
      logic [2:0]      pat;
      logic [CH_W-1:0] lv;
      pat = rd_soft ? gb[3*p +: 3] : {2'b00, gb[p]};
      lv  = cfg_lut[CH_W * int'(pat) +: CH_W];
      chunk_llr[p] = chunk_short ? APP_W'(APP_MAX) : APP_W'($signed(lv));
    end
  end

  // ================================================================ decode state
  logic [7:0]         iter;
  logic [W_LAYER-1:0] layer;
  logic [WG:0]        grp_k;
  logic [15:0]        layers_done, checks;
  logic [MB-1:0]      ok, failed, clr_mask;
  logic               armed, wok, converged, rescued;
  logic [W_LAYER-1:0] sw_layer;       // layer of a check / sweep pass
  logic               sw_bad;

  // ================================================================ pass engine
  // One group of one layer: issue edges -> stage 1 (schedule ROM data) ->
  // stage 2 (APP / sign / Q data). Modes: RD phase 1, WR phase 2, SAT read-only
  // row parity. pass_done pulses one cycle after the last stage-2 edge.
  typedef enum logic [1:0] {M_RD, M_WR, M_SAT} mode_t;
  mode_t              pmode;
  logic               p_run, p_busy, pass_done;
  logic [W_EOFF-1:0]  p_lstart;
  logic [WE-1:0]      p_deg, p_e;
  logic [WG-1:0]      p_g;
  logic               v1, v2;
  logic [WE-1:0]      e1, e2;
  logic [W_SCHED-1:0] sd1;
  logic [WNH-1:0]     rot2;
  logic [WA-1:0]      addr2;
  logic [WSA-1:0]     saddr2;
  logic [NH*(APP_W+1)-1:0] q2;
  logic [MB-1:0]      cmask2;
  logic [NH-1:0]      sgn2;
  logic [NH-1:0]      par_acc;        // SAT: parity of APP signs read; WR: of signs written

  // pass start, decoded from the FSM state
  logic               start_pass;
  mode_t              start_mode;
  logic [W_LAYER-1:0] start_l;
  logic [WG-1:0]      start_g;
  always_comb begin
    start_pass = 1'b0;
    start_mode = M_SAT;
    start_l    = sw_layer;
    start_g    = WG'(grp_k);
    case (state)
      S_RD_GO: begin
        start_pass = 1'b1;
        start_mode = M_RD;
        start_l    = layer;
        start_g    = gstart_rom[layer] + WG'(grp_k);
      end
      S_WR_GO: begin
        start_pass = 1'b1;
        start_mode = M_WR;
        start_l    = layer;
        start_g    = p_g;
      end
      S_CHK_GO, S_CF_GO: start_pass = 1'b1;
      default: ;
    endcase
  end

  wire [W_COL-1:0]   col1   = sd1[W_SHIFT +: W_COL];
  wire               unused_last = sd1[W_SCHED-1];   // layer ends come from layer_offset.mem
  wire [W_SHIFT-1:0] u1     = W_SHIFT'(p_g) + sd1[W_SHIFT-1:0];   // (g + s) mod Z
  wire [WNH-1:0]     rot1   = WNH'(u1 >> WG);
  wire [W_SHIFT-1:0] u1_lo  = u1 & W_SHIFT'(G - 1);
  wire [WA-1:0]      addr1  = WA'(col1) * WA'(G) + WA'(u1_lo);
  wire [WSA-1:0]     saddr1 = (WSA'(p_lstart) + WSA'(e1)) * WSA'(G) + WSA'(p_g);

  // lanes
  logic [NH*REC_W-1:0] rec_cur;       // phase 1: old record; phase 2: new record
  logic [NH*REC_W-1:0] rec_new;
  logic [NH*APP_W-1:0] lane_l, lane_q, lane_a;
  logic [NH-1:0]       lane_hd, lane_snew, lane_flip, lane_neg;
  wire  first_iter = iter == 8'd0;
  wire  first_e2   = e2 == '0;
  wire  in_rd2     = v2 && pmode == M_RD;
  wire  in_wr2     = v2 && pmode == M_WR;
  wire  in_sat2    = v2 && pmode == M_SAT;
  assign lane_l = rot_banks_r(app_rdata, rot2);

  for (genvar t = 0; t < NH; t++) begin : g_lane
    wire [APP_W:0] qe = q2[t*(APP_W+1) +: (APP_W+1)];
    logic unused_par;
    qcldpc_dec_lane #(.APP_W(APP_W), .MAG_W(MAG_W), .IDX_W(IDX_W), .NORM_NUM(NORM_NUM), .NORM_SHIFT(NORM_SHIFT)) u_lane (
      .clk,
      .rd_start(first_e2), .rd_en(in_rd2), .rd_e(IDX_W'(e2)),
      .rd_l($signed(lane_l[t*APP_W +: APP_W])),
      .rd_rec(first_iter ? '0 : rec_cur[t*REC_W +: REC_W]),
      .rd_sgn(first_iter ? 1'b0 : sgn2[t]),
      .rd_q(lane_q[t*APP_W +: APP_W]), .rd_hd(lane_hd[t]), .rd_snew(lane_snew[t]),
      .new_rec(rec_new[t*REC_W +: REC_W]), .row_par(unused_par),
      .wr_en(in_wr2), .wr_e(IDX_W'(e2)), .wr_rec(rec_cur[t*REC_W +: REC_W]),
      .wr_q($signed(qe[APP_W-1:0])), .wr_hd(qe[APP_W]),
      .wr_a(lane_a[t*APP_W +: APP_W]), .wr_flip(lane_flip[t])
    );
    assign lane_neg[t] = lane_a[t*APP_W + APP_W - 1];
  end

  logic [NH*(APP_W+1)-1:0] q_word;
  always_comb begin
    for (int t = 0; t < NH; t++) q_word[t*(APP_W+1) +: (APP_W+1)] = {lane_hd[t], lane_q[t*APP_W +: APP_W]};
  end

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

  // ================================================================ output state
  logic [$clog2(KB+1)-1:0]        oc;
  logic [WG:0]                    oa;
  logic [Z-1:0]                   obits;
  logic [$clog2(OBPB+1)-1:0]      ob;
  logic [$clog2(OUT_BEATS+1)-1:0] obeats;

  // ================================================================ combinational outputs
  always_comb begin
    m_tvalid = 1'b0;
    m_tdata  = '0;
    m_tlast  = 1'b0;
    if (state == S_OUT_BEATS) begin
      m_tvalid = 1'b1;
      m_tdata  = obits[DATA_W * int'(ob) +: DATA_W];
    end else if (state == S_OUT_STATUS) begin
      m_tvalid       = 1'b1;
      m_tdata[15:0]  = layers_done;
      m_tdata[16]    = converged;
      m_tdata[17]    = rescued;
      m_tdata[31:24] = (checks > 16'd255) ? 8'd255 : checks[7:0];
      m_tlast        = 1'b1;
    end
  end
  assign frame_done    = (state == S_OUT_STATUS) && m_tready;
  assign busy          = state != S_IDLE;
  always_comb begin
    case (state)
      S_IDLE:                     phase = 2'd0;
      S_LOAD, S_LOAD_WR:          phase = 2'd1;
      S_OUT_START, S_OUT_RD, S_OUT_LAST, S_OUT_BEATS, S_OUT_STATUS: phase = 2'd3;
      default:                    phase = 2'd2;
    endcase
  end
  assign res_converged = converged;
  assign res_rescued   = rescued;
  assign res_layers    = layers_done;
  assign res_checks    = checks;

  // APP write port
  always_comb begin
    logic [APP_W-1:0] v;
    app_we    = 1'b0;
    app_waddr = addr2;
    app_wdata = rot_banks_l(lane_a, rot2);
    v         = app_rdata[APP_W * int'(fl_bank) +: APP_W];
    if (state == S_LOAD_WR) begin
      app_we    = 1'b1;
      app_waddr = WA'(ld_col) * WA'(G) + WA'(ld_a);
      for (int b = 0; b < NH; b++) app_wdata[b*APP_W +: APP_W] = asm_llr[int'(ld_a) + G * b];
    end else if (in_wr2) begin
      app_we = 1'b1;
    end else if (state == S_CF_FWR || state == S_CF_UWR) begin
      app_we    = 1'b1;
      app_waddr = fl_addr;
      app_wdata = app_rdata;
      if (state == S_CF_FWR) v = (v == '0) ? '1 : APP_W'(-$signed(v));   // v -> -v, 0 -> -1
      else                   v = fl_old[fi];
      app_wdata[APP_W * int'(fl_bank) +: APP_W] = v;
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
    end else if (state == S_OUT_RD) begin
      app_re    = 1'b1;
      app_raddr = WA'(oc) * WA'(G) + WA'(oa);
    end
  end

  // trace taps
  assign tr_app_we    = in_wr2;
  assign tr_app_addr  = addr2;
  assign tr_app_data  = app_wdata;
  assign tr_rec_we    = state == S_COMMIT;
  assign tr_rec_data  = rec_new;
  assign tr_post      = (state == S_CF_POST) && (fi < n_fl);
  assign tr_post_addr = fl_addr;
  assign tr_post_bank = fl_bank;

  // ================================================================ sequential: pass engine + load datapath
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      p_run     <= 1'b0;
      p_busy    <= 1'b0;
      pass_done <= 1'b0;
      v1        <= 1'b0;
      v2        <= 1'b0;
      gb_cnt    <= '0;
    end else begin
      pass_done <= p_busy && !p_run && !v1 && !v2 && !start_pass;
      if (p_busy && !p_run && !v1 && !v2) p_busy <= 1'b0;
      // stage 0 -> 1
      v1 <= p_run;
      if (p_run) begin
        sd1 <= sched_rom[int'(p_lstart) + int'(p_e)];
        e1  <= p_e;
        if (p_e == p_deg - WE'(1)) p_run <= 1'b0;
        p_e <= p_e + WE'(1);
      end
      // stage 1 -> 2
      v2 <= v1;
      if (v1) begin
        e2     <= e1;
        rot2   <= rot1;
        addr2  <= addr1;
        saddr2 <= saddr1;
        sgn2   <= sgn_mem[saddr1];
        q2     <= q_mem[e1];
        cmask2 <= cmask_rom[col1];
      end
      // stage 2
      if (in_rd2) begin
        sgn_mem[saddr2] <= lane_snew;
        q_mem[e2]       <= q_word;
      end
      if (in_wr2) begin
        par_acc <= (first_e2 ? '0 : par_acc) ^ lane_neg;
        if (|lane_flip) clr_mask <= clr_mask | cmask2;
      end
      if (in_sat2) par_acc <= (first_e2 ? '0 : par_acc) ^ lane_hd;
      // pass start
      if (start_pass) begin
        p_run    <= 1'b1;
        p_busy   <= 1'b1;
        p_e      <= '0;
        p_g      <= start_g;
        p_lstart <= loff_rom[start_l];
        p_deg    <= WE'(loff_rom[int'(start_l) + 1] - loff_rom[start_l]);
        pmode    <= start_mode;
        if (start_mode == M_RD) rec_cur <= rec_mem[int'(start_l) * G + int'(start_g)];
      end
      // record commit
      if (state == S_COMMIT) begin
        rec_mem[int'(layer) * G + int'(p_g)] <= rec_new;
        rec_cur <= rec_new;
      end
      if (state == S_LAYER) clr_mask <= '0;

      // load gearbox
      if (state == S_LOAD || state == S_IDLE) begin
        logic [BUF_W-1:0] g;
        logic [WBUF-1:0]  c;
        g = gb;
        c = gb_cnt;
        if (can_emit && !chunk_short) begin
          g = g >> chunk_bits;
          c = c - chunk_bits;
        end
        if (accept) begin
          g = g | (BUF_W'(s_tdata) << c);
          c = c + WBUF'(DATA_W);
        end
        gb     <= g;
        gb_cnt <= c;
      end
    end
  end

  // ================================================================ sequential: frame FSM
  always_ff @(posedge clk) begin
    tr_layer_done <= 1'b0;
    tr_check      <= 1'b0;
    if (!rst_n) begin
      state <= S_IDLE;
    end else begin
      case (state)
        // ------------------------------------------------ load
        S_IDLE: if (accept) begin
          rd_soft         <= cfg_soft;
          iter_limit   <= ((cfg_soft ? cfg_iter_soft : cfg_iter_hard) == 8'd0) ? 8'd1
                                                                              : (cfg_soft ? cfg_iter_soft : cfg_iter_hard);
          in_beats     <= WIB'(1);
          chunk        <= '0;
          chunk_in_col <= '0;
          ld_col       <= '0;
          state        <= S_LOAD;
        end
        S_LOAD: begin
          if (accept) in_beats <= in_beats + WIB'(1);
          if (can_emit) begin
            for (int p = 0; p < CK; p++) asm_llr[int'(chunk_in_col) * CK + p] <= chunk_llr[p];
            chunk <= chunk + 1'b1;
            if (chunk_in_col == $bits(chunk_in_col)'(CPC - 1)) begin
              chunk_in_col <= '0;
              ld_a         <= '0;
              state        <= S_LOAD_WR;
            end else begin
              chunk_in_col <= chunk_in_col + 1'b1;
            end
          end
        end
        S_LOAD_WR: begin   // write the G words of block column ld_col
          ld_a <= ld_a + 1'b1;
          if (ld_a == $bits(ld_a)'(G - 1)) begin
            ld_col <= ld_col + 1'b1;
            state  <= (ld_col == $bits(ld_col)'(NB - 1)) ? S_INIT : S_LOAD;
          end
        end
        S_INIT: begin
          iter        <= '0;
          layer       <= '0;
          layers_done <= '0;
          checks      <= '0;
          ok          <= '0;
          failed      <= '0;
          armed       <= 1'b0;
          converged   <= 1'b0;
          rescued     <= 1'b0;
          state       <= S_LAYER;
        end

        // ------------------------------------------------ one layer, group by group
        S_LAYER: begin
          grp_k <= '0;
          wok   <= 1'b1;
          state <= S_RD_GO;
        end
        S_RD_GO:   state <= S_RD_WAIT;
        S_RD_WAIT: if (pass_done) state <= S_COMMIT;
        S_COMMIT:  state <= S_WR_GO;
        S_WR_GO:   state <= S_WR_WAIT;
        S_WR_WAIT: if (pass_done) state <= S_GRP_END;
        S_GRP_END: begin
          if (|par_acc) wok <= 1'b0;
          if (grp_k == (WG+1)'(G - 1)) begin
            state <= S_LAYER_END;
          end else begin
            grp_k <= grp_k + 1'b1;
            state <= S_RD_GO;
          end
        end

        // ------------------------------------------------ early termination
        S_LAYER_END: begin
          logic [MB-1:0] excl, ok_n, failed_n;
          excl            = clr_mask & ~(MB'(1) << layer);
          ok_n            = ok & ~excl;
          failed_n        = failed & ~excl;
          ok_n[layer]     = wok;
          failed_n[layer] = 1'b0;
          ok              <= ok_n;
          failed          <= failed_n;
          layers_done     <= layers_done + 16'd1;
          tr_layer_done   <= 1'b1;
          tr_layer_flag   <= wok;
          if (&ok_n) begin
            if (cfg_et_en) begin
              converged <= 1'b1;
              state     <= S_DEC_END;
            end else begin
              state <= S_NEXT;          // all verified: no check pass, no arming
            end
          end else if (armed) begin
            armed         <= 1'b0;
            tr_check_mask <= '0;
            tr_check_pass <= '0;
            sw_layer      <= '0;
            state         <= S_CHK_SEL;
          end else begin
            state <= S_ARM;
          end
        end
        S_CHK_SEL: begin   // next unverified, not failed layer >= sw_layer
          logic               found;
          logic [W_LAYER-1:0] x;
          found = 1'b0;
          x     = '0;
          for (int i = MB - 1; i >= 0; i--)
            if (i >= int'(sw_layer) && !ok[i] && !failed[i]) begin
              found = 1'b1;
              x     = W_LAYER'(i);
            end
          if (found) begin
            sw_layer <= x;
            sw_bad   <= 1'b0;
            grp_k    <= '0;
            state    <= S_CHK_GO;
          end else begin
            state <= S_CHK_DONE;
          end
        end
        S_CHK_GO:   state <= S_CHK_WAIT;
        S_CHK_WAIT: if (pass_done) begin
          if (grp_k == (WG+1)'(G - 1)) begin
            tr_check_mask[sw_layer] <= 1'b1;
            if (!sw_bad && !(|par_acc)) begin
              tr_check_pass[sw_layer] <= 1'b1;
              ok[sw_layer]            <= 1'b1;
            end else begin
              failed[sw_layer] <= 1'b1;
            end
            if (sw_layer == W_LAYER'(MB - 1)) state <= S_CHK_DONE;
            else begin
              sw_layer <= sw_layer + 1'b1;
              state    <= S_CHK_SEL;
            end
          end else begin
            sw_bad <= sw_bad | (|par_acc);
            grp_k  <= grp_k + 1'b1;
            state  <= S_CHK_GO;
          end
        end
        S_CHK_DONE: begin
          if (tr_check_mask != '0) begin
            checks         <= checks + 16'd1;
            tr_check       <= 1'b1;
            tr_check_after <= layers_done;
          end
          if (&ok) begin
            if (cfg_et_en) begin
              converged <= 1'b1;
              state     <= S_DEC_END;
            end else begin
              state <= S_NEXT;
            end
          end else begin
            state <= S_ARM;
          end
        end
        S_ARM: begin
          if (clr_mask == '0 && (MB - popc(ok)) <= int'(cfg_et_k)) armed <= 1'b1;
          state <= S_NEXT;
        end
        S_NEXT: begin
          if (layer == W_LAYER'(MB - 1)) begin
            layer <= '0;
            iter  <= iter + 8'd1;
            state <= (iter + 8'd1 == iter_limit) ? S_DEC_END : S_LAYER;
          end else begin
            layer <= layer + 1'b1;
            state <= S_LAYER;
          end
        end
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
        S_CF_GO:   state <= S_CF_WAIT;
        S_CF_WAIT: if (pass_done) begin
          if (cf_verify) begin
            if (|par_acc) begin            // a row is unsatisfied: undo, next candidate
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
            scan  <= par_acc;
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
        S_OUT_START: begin
          oc     <= '0;
          oa     <= '0;
          ob     <= '0;
          obeats <= '0;
          state  <= S_OUT_RD;
        end
        S_OUT_RD: begin   // read the G words of block column oc, collect APP signs
          if (oa != '0)
            for (int b = 0; b < NH; b++) obits[int'(oa) - 1 + G * b] <= app_rdata[b*APP_W + APP_W - 1];
          if (oa == (WG+1)'(G - 1)) state <= S_OUT_LAST;
          oa <= oa + 1'b1;
        end
        S_OUT_LAST: begin
          for (int b = 0; b < NH; b++) obits[G - 1 + G * b] <= app_rdata[b*APP_W + APP_W - 1];
          ob    <= '0;
          state <= S_OUT_BEATS;
        end
        S_OUT_BEATS: if (m_tready) begin
          obeats <= obeats + 1'b1;
          ob     <= ob + 1'b1;
          if (obeats + 1'b1 == $bits(obeats)'(OUT_BEATS)) state <= S_OUT_STATUS;
          else if (ob == $bits(ob)'(OBPB - 1)) begin
            oc    <= oc + 1'b1;
            oa    <= '0;
            state <= S_OUT_RD;
          end
        end
        S_OUT_STATUS: if (m_tready) state <= S_IDLE;
        default: state <= S_IDLE;
      endcase
    end
  end
endmodule
