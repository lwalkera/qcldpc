// One check-node lane of the layered normalised min-sum decoder: the
// per-edge arithmetic of FixedDecoder::process_layer, bit for bit.
//
// Phase 1 (rd_en): R_old from the old compressed record, Q = sat(L - R_old),
// clipped magnitude into the min1/min2/idx tracker, sign product, row parity
// of the APP signs read. Outputs Q, the read-time hard decision and the new
// sign for the sign RAM.
// Commit: new record = {sp, idx, (m2 * NORM_NUM) >> NORM_SHIFT, (m1 * ...) >> ...}.
// Phase 2 (wr_en): R_new from the new record (sign = sign of Q),
// A = sat(Q + R_new), hard-decision flip vs the read-time decision, and the
// row parity of the written signs.
module qcldpc_dec_lane #(
  parameter int APP_W      = 9,
  parameter int MAG_W      = 6,
  parameter int IDX_W      = 6,
  parameter int NORM_NUM   = 3,
  parameter int NORM_SHIFT = 2,
  localparam int REC_W     = 2 * MAG_W + IDX_W + 1
) (
  input  logic                    clk,
  // phase 1
  input  logic                    rd_start,    // first edge of a group: reset the tracker
  input  logic                    rd_en,
  input  logic [IDX_W-1:0]        rd_e,        // schedule position of the edge
  input  logic signed [APP_W-1:0] rd_l,        // APP value read
  input  logic [REC_W-1:0]        rd_rec,      // old record {sp, idx, m2, m1}
  input  logic                    rd_sgn,      // old sign of this edge
  output logic signed [APP_W-1:0] rd_q,
  output logic                    rd_hd,       // L < 0
  output logic                    rd_snew,     // Q < 0
  // commit (combinational from the tracker)
  output logic [REC_W-1:0]        new_rec,
  output logic                    row_par,     // parity of APP signs read in this group
  // phase 2
  input  logic                    wr_en,
  input  logic [IDX_W-1:0]        wr_e,
  input  logic [REC_W-1:0]        wr_rec,      // new record
  input  logic signed [APP_W-1:0] wr_q,
  input  logic                    wr_hd,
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

  function automatic logic signed [MAG_W+1:0] r_value(input logic [REC_W-1:0] rec, input logic [IDX_W-1:0] e,
                                                      input logic sgn);
    logic [MAG_W-1:0] m1, m2;
    logic [IDX_W-1:0] idx;
    logic             sp;
    logic [MAG_W-1:0] m;
    {sp, idx, m2, m1} = rec;
    m = (idx == e) ? m2 : m1;
    return (sp ^ sgn) ? -$signed({2'b00, m}) : $signed({2'b00, m});
  endfunction

  // ---- phase 1
  logic [TW-1:0]    lm1, lm2;
  logic [IDX_W-1:0] lidx;
  logic             lsp, lpar;

  wire signed [MAG_W+1:0] r_old = r_value(rd_rec, rd_e, rd_sgn);
  assign rd_q    = sat((APP_W+2)'(rd_l) - (APP_W+2)'(r_old));
  assign rd_hd   = rd_l < 0;
  assign rd_snew = rd_q < 0;
  wire [APP_W-1:0] q_abs = rd_snew ? APP_W'(-rd_q) : APP_W'(rd_q);
  wire [TW-1:0]    mag   = (q_abs > APP_W'(MAG_MAX)) ? TW'(MAG_MAX) : TW'(q_abs);

  // tracker state before this edge (fresh at the first edge of a group)
  wire [TW-1:0]    c_m1  = rd_start ? TW'(MAG_MAX + 1) : lm1;
  wire [TW-1:0]    c_m2  = rd_start ? TW'(MAG_MAX + 1) : lm2;
  wire [IDX_W-1:0] c_idx = rd_start ? '0 : lidx;
  wire             c_sp  = rd_start ? 1'b0 : lsp;
  wire             c_par = rd_start ? 1'b0 : lpar;
  wire             lt1   = mag < c_m1;   // strict: the first minimum wins

  always_ff @(posedge clk) begin
    if (rd_en) begin
      lm2  <= lt1 ? c_m1 : ((mag < c_m2) ? mag : c_m2);
      lm1  <= lt1 ? mag : c_m1;
      lidx <= lt1 ? rd_e : c_idx;
      lsp  <= c_sp ^ rd_snew;
      lpar <= c_par ^ rd_hd;
    end
  end

  // ---- commit
  function automatic logic [MAG_W-1:0] adjust(input logic [TW-1:0] m);
    logic [TW+7:0] p;
    p = (TW+8)'(m) * (TW+8)'(NORM_NUM);
    return MAG_W'(p >> NORM_SHIFT);
  endfunction
  assign new_rec = {lsp, lidx, adjust(lm2), adjust(lm1)};
  assign row_par = lpar;

  // ---- phase 2
  wire signed [MAG_W+1:0] r_new = r_value(wr_rec, wr_e, wr_q < 0);
  assign wr_a    = sat((APP_W+2)'(wr_q) + (APP_W+2)'(r_new));
  assign wr_flip = (wr_a < 0) != wr_hd;

  logic unused;
  assign unused = &{1'b0, wr_en};
endmodule
