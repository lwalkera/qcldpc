// One check-node lane of the layered normalised min-sum decoder: the
// per-edge arithmetic of FixedDecoder::process_layer, bit for bit,
// pipelined for a short path between registers.
//
// Phase 1 (three stages, one edge per clock):
//   A: R_old from the old compressed record and the edge's old sign -> register
//   B: Q = sat(L - R_old), the read-time hard decision, the new sign and the
//      clipped magnitude -> register (outputs rd_q, rd_hd, rd_snew)
//   C: min1 / min2 / idx / sign-product tracker update
// Commit: new record = {sp, idx, (m2 * NORM_NUM) >> NORM_SHIFT, (m1 * ...) >> ...},
// valid the clock after the group's last stage-C edge.
// Phase 2 (two stages):
//   A: the new message's magnitude for this edge (min2 if it is the min1
//      edge, else min1) and the sign product -> register
//   B: R_new takes the sign of the product and Q; A = sat(Q + R_new), and the
//      hard-decision flip against the read-time decision (combinational out).
module qcldpc_dec_lane #(
  parameter int APP_W      = 9,
  parameter int MAG_W      = 6,
  parameter int IDX_W      = 6,
  parameter int NORM_NUM   = 3,
  parameter int NORM_SHIFT = 2,
  localparam int REC_W     = 2 * MAG_W + IDX_W + 1
) (
  input  logic                    clk,
  // phase 1, stage A
  input  logic                    pa_en,       // a read edge is in stage A
  input  logic                    pa_start,    // first edge of its group
  input  logic [IDX_W-1:0]        pa_e,        // schedule position of the edge
  input  logic [REC_W-1:0]        pa_rec,      // old record {sp, idx, m2, m1}
  input  logic                    pa_sgn,      // old sign of this edge
  // phase 1, stage B
  input  logic signed [APP_W-1:0] pb_l,        // APP value read
  // phase 1 results (registered, stage C)
  output logic signed [APP_W-1:0] rd_q,
  output logic                    rd_hd,       // L < 0
  output logic                    rd_snew,     // Q < 0
  output logic [REC_W-1:0]        new_rec,
  // phase 2, stage A
  input  logic                    wa_en,
  input  logic [IDX_W-1:0]        wa_e,
  input  logic [REC_W-1:0]        wa_rec,      // new record
  // phase 2, stage B
  input  logic signed [APP_W-1:0] wb_q,
  input  logic                    wb_hd,
  output logic signed [APP_W-1:0] wr_a,
  output logic                    wr_flip
);
  localparam int APP_MAX = (1 << (APP_W - 1)) - 1;
  localparam int MAG_MAX = (1 << MAG_W) - 1;
  localparam int TW      = MAG_W + 1;         // tracker width (holds MAG_MAX + 1 = "infinity")

  function automatic logic signed [APP_W-1:0] sat(input logic signed [APP_W+1:0] v);
    if (v > (APP_W+2)'(APP_MAX))       return APP_W'(APP_MAX);
    else if (v < -(APP_W+2)'(APP_MAX)) return APP_W'(-APP_MAX);
    else                               return APP_W'(v);
  endfunction

  // ---- phase 1, stage A: R_old
  logic signed [MAG_W+1:0] b_r;
  logic                    b_en, b_start;
  logic [IDX_W-1:0]        b_e;
  always_ff @(posedge clk) begin
    logic [MAG_W-1:0] m1, m2, m;
    logic [IDX_W-1:0] idx;
    logic             sp;
    {sp, idx, m2, m1} = pa_rec;
    m       = (idx == pa_e) ? m2 : m1;
    b_r     <= (sp ^ pa_sgn) ? -$signed({2'b00, m}) : $signed({2'b00, m});
    b_en    <= pa_en;
    b_start <= pa_start;
    b_e     <= pa_e;
  end

  // ---- phase 1, stage B: Q and its magnitude
  wire signed [APP_W-1:0] q     = sat((APP_W+2)'(pb_l) - (APP_W+2)'(b_r));
  wire                    q_neg = q < 0;
  wire [APP_W-1:0]        q_abs = q_neg ? APP_W'(-q) : APP_W'(q);
  logic [TW-1:0]          c_mag;
  logic                   c_en, c_start;
  logic [IDX_W-1:0]       c_e;
  always_ff @(posedge clk) begin
    rd_q    <= q;
    rd_hd   <= pb_l < 0;
    rd_snew <= q_neg;
    c_mag   <= (q_abs > APP_W'(MAG_MAX)) ? TW'(MAG_MAX) : TW'(q_abs);
    c_en    <= b_en;
    c_start <= b_start;
    c_e     <= b_e;
  end

  // ---- phase 1, stage C: tracker (fresh at the first edge of a group)
  logic [TW-1:0]    lm1, lm2;
  logic [IDX_W-1:0] lidx;
  logic             lsp;
  wire [TW-1:0]    t_m1  = c_start ? TW'(MAG_MAX + 1) : lm1;
  wire [TW-1:0]    t_m2  = c_start ? TW'(MAG_MAX + 1) : lm2;
  wire [IDX_W-1:0] t_idx = c_start ? '0 : lidx;
  wire             t_sp  = c_start ? 1'b0 : lsp;
  wire             lt1   = c_mag < t_m1;   // strict: the first minimum wins
  always_ff @(posedge clk) begin
    if (c_en) begin
      lm2  <= lt1 ? t_m1 : ((c_mag < t_m2) ? c_mag : t_m2);
      lm1  <= lt1 ? c_mag : t_m1;
      lidx <= lt1 ? c_e : t_idx;
      lsp  <= t_sp ^ rd_snew;
    end
  end

  // ---- commit
  function automatic logic [MAG_W-1:0] adjust(input logic [TW-1:0] m);
    logic [TW+7:0] p;
    p = (TW+8)'(m) * (TW+8)'(NORM_NUM);
    return MAG_W'(p >> NORM_SHIFT);
  endfunction
  assign new_rec = {lsp, lidx, adjust(lm2), adjust(lm1)};

  // ---- phase 2, stage A: new message magnitude and sign product
  logic [MAG_W-1:0] w_m;
  logic             w_sp;
  always_ff @(posedge clk) begin
    if (wa_en) begin
      logic [MAG_W-1:0] m1, m2;
      logic [IDX_W-1:0] idx;
      logic             sp;
      {sp, idx, m2, m1} = wa_rec;
      w_m  <= (idx == wa_e) ? m2 : m1;
      w_sp <= sp;
    end
  end

  // ---- phase 2, stage B: A = sat(Q + R_new), R_new signed by sp ^ sign(Q)
  wire signed [MAG_W+1:0] r_new = (w_sp ^ (wb_q < 0)) ? -$signed({2'b00, w_m}) : $signed({2'b00, w_m});
  assign wr_a    = sat((APP_W+2)'(wb_q) + (APP_W+2)'(r_new));
  assign wr_flip = (wr_a < 0) != wb_hd;
endmodule
