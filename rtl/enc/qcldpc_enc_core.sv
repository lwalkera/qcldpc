// Streaming QC-LDPC encoder core (dual-diagonal / IRA parity), bit-exact with
// src/encoder.cpp. See docs/architecture.md section 3 and rtl/README.md.
//
// Input: one frame = INFO_BITS / DATA_W beats of info. Bit i of beat b is info
// bit b*DATA_W + i (byte-little-endian, LSB-first). Framing is by beat count;
// tlast is only checked (err_* pulses).
// Output (o_*): the codeword in transmission order. The info beats are passed
// through as they arrive, then MB parity blocks (p0, p1 .. p_{MB-1}),
// Z / DATA_W beats each, the last one with o_last.
//
// Algorithm (rot(v, s)[i] = v[(i + s) mod Z]):
//   lambda_r = XOR over info circulants (c, s) of row r of rot(u_c, s)
//   p0       = rot(XOR_r lambda_r, -P0_S_MID)
//   p1       = lambda_0 ^ rot(p0, P0_S_END)
//   p_{r+1}  = lambda_r ^ p_r ^ [r == X_ROW] rot(p0, P0_S_MID),  r = 1 .. MB-2
//
// Hardware: banked like the decoder. Bit i of a Z-bit block is lane i / G of
// word i mod G (G = Z / NE words of NE lanes). Lambda is an MB*G x NE simple
// dual-port RAM. Adding rot(u, s) into lambda word a takes u's word
// (a + s) mod G, rotated by s / G lanes (one more if a + s mod G wraps): an
// NE-lane rotator, one word per clock, G clocks per column entry. Per-row
// "written" flags replace clearing lambda between frames; a running XOR of
// the rotated words gives XOR_r lambda_r. The parity phase reads each lambda
// row a word at a time; the constant rotations of p0 are wiring. Input is
// accepted at the engine's pace (about one beat in G at 64 bits) and for the
// next frame once the current frame's parity has been emitted.
module qcldpc_enc_core
  import qc_code_pkg::*;
#(
  parameter int    DATA_W   = 64,
  parameter int    NE       = 64,              // lanes of the lambda engine
  parameter string ROM_FILE = "enc_columns.mem"
) (
  input  logic              clk,
  input  logic              rst_n,
  input  logic              enable,       // gates input acceptance
  // info input (AXI4-Stream)
  input  logic [DATA_W-1:0] s_tdata,
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,
  // codeword output (to the output FIFO)
  output logic [DATA_W-1:0] o_data,
  output logic              o_valid,
  input  logic              o_ready,
  output logic              o_last,
  // status
  output logic              busy,
  output logic              parity_phase,
  output logic              frame_start,       // pulse: first info beat of a frame accepted
  output logic              frame_done,        // pulse: last parity beat emitted
  output logic              err_tlast_early,   // pulse: tlast before the frame's last beat
  output logic              err_tlast_missing, // pulse: no tlast on the frame's last beat
  output logic              engine_stall       // input held back by the lambda engine
);
  localparam int BPB        = Z / DATA_W;          // beats per Z-bit block
  localparam int INFO_BEATS = INFO_BITS / DATA_W;
  localparam int WB         = (BPB > 1) ? $clog2(BPB) : 1;
  localparam int WIB        = $clog2(INFO_BEATS + 1);
  localparam int WC         = $clog2(KB + 1);
  localparam int WR         = $clog2(MB + 1);
  localparam int WK         = (ENC_DV > 1) ? $clog2(ENC_DV) : 1;
  localparam int WS         = W_SHIFT;
  localparam int G          = Z / NE;              // words per block
  localparam int WG         = $clog2(G);
  localparam int WNE        = $clog2(NE);
  localparam int WLA        = $clog2(MB * G);      // lambda word address

  initial begin
    if (Z % DATA_W != 0)         $fatal(1, "qcldpc_enc_core: DATA_W must divide Z");
    if (INFO_BITS % DATA_W != 0) $fatal(1, "qcldpc_enc_core: DATA_W must divide INFO_BITS");
    if (DATA_W % 8 != 0)         $fatal(1, "qcldpc_enc_core: DATA_W must be a multiple of 8");
    if (Z % NE != 0 || G < 2 || (1 << WG) != G || (1 << WNE) != NE)
      $fatal(1, "qcldpc_enc_core: NE must be a power of two dividing Z, with Z / NE >= 2");
  end

  // rot(v, s)[i] = v[(i + s) mod Z] on a full block (constant s here: wiring)
  function automatic logic [Z-1:0] rotr(input logic [Z-1:0] v, input int s);
    return (v >> s) | (v << (Z - s));
  endfunction
  // lane rotation: out lane t = in lane (t + n) mod NE, as WNE fixed stages
  function automatic logic [NE-1:0] rotl_lanes(input logic [NE-1:0] v, input logic [WNE-1:0] n);
    logic [NE-1:0] x;
    x = v;
    for (int k = 0; k < WNE; k++)
      if (n[k]) x = (x >> (1 << k)) | (x << (NE - (1 << k)));
    return x;
  endfunction
  // word a of a block (lanes t = bits a + G*t), and the reverse
  function automatic logic [NE-1:0] word_of(input logic [Z-1:0] v, input int a);
    logic [NE-1:0] w;
    for (int t = 0; t < NE; t++) w[t] = v[a + G * t];
    return w;
  endfunction

  // ---------------------------------------------------------------- ROM
  (* rom_style = "block" *) logic [W_ENC_WORD-1:0] rom [KB];
  initial $readmemh(ROM_FILE, rom);

  // ---------------------------------------------------------------- state
  typedef enum logic [2:0] {S_INFO, S_DRAIN, S_P0, S_READ, S_CALC, S_OUT} state_t;
  state_t state;

  logic [WIB-1:0] beat_cnt;      // info beats accepted in this frame
  logic [WB-1:0]  sub;           // beat within the current block
  logic [WC-1:0]  col;           // block column being assembled
  logic [Z-1:0]   asm_blk;       // block assembler

  // handover register to the engine
  logic [Z-1:0]          ublk;
  logic                  ublk_valid;
  logic [WK-1:0]         k;      // column entry
  logic [WG-1:0]         a;      // lambda word within the entry's row
  logic                  ew;     // the entry's row has been written this frame

  // lambda RAM, written flags, running sum (natural bit order)
  logic [NE-1:0] lam [MB * G];
  logic [MB-1:0] written;
  logic [Z-1:0]  sum;

  // engine stage A -> B
  logic               a_valid;
  logic [W_LAYER-1:0] a_layer;
  logic [WG-1:0]      a_word;
  logic               a_old;     // the word's old value counts
  logic [NE-1:0]      a_rot;
  logic [NE-1:0]      lam_q;     // registered RAM read data

  // parity phase
  logic [Z-1:0]  p0, p_prev, out_blk, lam_row;
  logic [WR-1:0] r;               // lambda row for the next parity block
  logic [WR-1:0] blocks_out;      // parity blocks emitted
  logic [WB-1:0] out_sub;
  logic [WG:0]   rd_a;            // parity read: words issued
  logic          rd_v;            // parity read data arriving
  logic [WG-1:0] rd_vw;

  // ---------------------------------------------------------------- input
  wire last_info_beat = beat_cnt == WIB'(INFO_BEATS - 1);
  wire handover_beat  = (sub == WB'(BPB - 1)) || last_info_beat;
  wire eng_last       = ublk_valid && (k == WK'(ENC_DV - 1)) && (a == WG'(G - 1));
  wire ublk_free      = !ublk_valid || eng_last;

  assign s_tready = enable && (state == S_INFO) && o_ready && !(handover_beat && !ublk_free);
  wire accept = s_tvalid && s_tready;

  assign engine_stall      = enable && (state == S_INFO) && s_tvalid && o_ready && handover_beat && !ublk_free;
  assign frame_start       = accept && (beat_cnt == '0);
  assign err_tlast_early   = accept && s_tlast && !last_info_beat;
  assign err_tlast_missing = accept && !s_tlast && last_info_beat;

  // the block including this beat (constant indices: one enable per beat slot)
  logic [Z-1:0] blk_next;
  always_comb begin
    blk_next = asm_blk;
    for (int b = 0; b < BPB; b++)
      if (sub == WB'(b)) blk_next[DATA_W * b +: DATA_W] = s_tdata;
  end

  // column ROM, read through a register so it maps to block RAM
  logic [W_ENC_WORD-1:0] ent_word;
  always_ff @(posedge clk) begin
    if (accept && handover_beat) ent_word <= rom[col];
  end

  // ---------------------------------------------------------------- engine
  // stage A: one lambda word per clock
  wire [W_ENC_ENTRY-1:0] ent    = ent_word[W_ENC_ENTRY * k +: W_ENC_ENTRY];
  wire                   ent_ok = ent[W_ENC_ENTRY-1];
  wire [W_LAYER-1:0]     ent_l  = ent[WS +: W_LAYER];
  wire [WS-1:0]          ent_s  = ent[WS-1:0];
  wire [WG:0]            a_sum  = (WG+1)'(a) + (WG+1)'(ent_s[WG-1:0]);   // a + s mod G, and its carry
  logic [NE-1:0]         u_word;                                         // u's word (a + s) mod G
  always_comb begin
    u_word = '0;
    for (int w = 0; w < G; w++)
      if (a_sum[WG-1:0] == WG'(w)) u_word = word_of(ublk, w);
  end
  wire [WNE-1:0] lane_rot = WNE'(ent_s >> WG) + WNE'(a_sum[WG]);

  // stage B: new lambda word
  wire [NE-1:0] b_new = (a_old ? lam_q : '0) ^ a_rot;

  // RAM ports
  logic           rd_en;
  logic [WLA-1:0] rd_addr;
  always_comb begin
    rd_en   = 1'b0;
    rd_addr = WLA'(int'(ent_l) * G + int'(a));
    if (ublk_valid && ent_ok) rd_en = 1'b1;
    else if (state == S_READ && rd_a != (WG+1)'(G)) begin
      rd_en   = 1'b1;
      rd_addr = WLA'(int'(r) * G + int'(rd_a));
    end
  end
  always_ff @(posedge clk) begin
    if (rd_en)   lam_q <= lam[rd_addr];
    if (a_valid) lam[WLA'(int'(a_layer) * G + int'(a_word))] <= b_new;
  end

  // ---------------------------------------------------------------- parity
  wire [Z-1:0] lam_r  = written[W_LAYER'(r)] ? lam_row : '0;
  wire [Z-1:0] p_next = (r == '0) ? (lam_r ^ rotr(p0, P0_S_END))
                                  : (lam_r ^ p_prev ^ ((r == WR'(X_ROW)) ? rotr(p0, P0_S_MID) : '0));

  // ---------------------------------------------------------------- output mux
  always_comb begin
    if (state == S_OUT) begin
      o_valid = 1'b1;
      o_data  = out_blk[DATA_W * out_sub +: DATA_W];
      o_last  = (blocks_out == WR'(MB - 1)) && (out_sub == WB'(BPB - 1));
    end else begin
      o_valid = accept;
      o_data  = s_tdata;
      o_last  = 1'b0;
    end
  end
  assign frame_done = (state == S_OUT) && o_ready && o_last;

  assign busy         = (state != S_INFO) || (beat_cnt != '0) || ublk_valid || a_valid;
  assign parity_phase = (state != S_INFO);

  // ---------------------------------------------------------------- sequential
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state      <= S_INFO;
      beat_cnt   <= '0;
      sub        <= '0;
      col        <= '0;
      asm_blk    <= '0;
      ublk_valid <= 1'b0;
      k          <= '0;
      a          <= '0;
      a_valid    <= 1'b0;
      written    <= '0;
      sum        <= '0;
      r          <= '0;
      blocks_out <= '0;
      out_sub    <= '0;
      rd_v       <= 1'b0;
    end else begin
      // ---- engine stage B: commit
      if (a_valid) begin
        if (a_word == '0) written[a_layer] <= 1'b1;
        for (int w = 0; w < G; w++)
          if (a_word == WG'(w))
            for (int t = 0; t < NE; t++) sum[w + G * t] <= sum[w + G * t] ^ a_rot[t];
      end
      // ---- engine stage A: issue (an entry's later words see its first word's flag)
      a_valid <= ublk_valid && ent_ok;
      if (ublk_valid) begin
        a_layer <= ent_l;
        a_word  <= a;
        a_old   <= (a == '0) ? written[ent_l] : ew;
        if (a == '0) ew <= written[ent_l];
        a_rot   <= rotl_lanes(u_word, lane_rot);
        a       <= a + WG'(1);
        if (a == WG'(G - 1)) begin
          if (k == WK'(ENC_DV - 1)) begin
            k          <= '0;
            ublk_valid <= 1'b0;
          end else begin
            k <= k + WK'(1);
          end
        end
      end
      // ---- info input
      if (accept) begin
        if (handover_beat) begin
          ublk       <= blk_next;
          ublk_valid <= 1'b1;
          asm_blk    <= '0;
          sub        <= '0;
          col        <= col + WC'(1);
        end else begin
          asm_blk <= blk_next;
          sub     <= sub + WB'(1);
        end
        if (last_info_beat) begin
          beat_cnt <= '0;
          state    <= S_DRAIN;
        end else begin
          beat_cnt <= beat_cnt + WIB'(1);
        end
      end
      // ---- parity read: collect lambda row r, a word per clock
      rd_v  <= state == S_READ && rd_a != (WG+1)'(G);
      rd_vw <= WG'(rd_a);
      if (rd_v)
        for (int w = 0; w < G; w++)
          if (rd_vw == WG'(w))
            for (int t = 0; t < NE; t++) lam_row[w + G * t] <= lam_q[t];
      // ---- parity phase
      case (state)
        S_DRAIN: if (!ublk_valid && !a_valid) state <= S_P0;   // last word committed
        S_P0: begin
          p0         <= rotr(sum, (Z - P0_S_MID) % Z);
          out_blk    <= rotr(sum, (Z - P0_S_MID) % Z);
          r          <= '0;
          blocks_out <= '0;
          out_sub    <= '0;
          state      <= S_OUT;
        end
        S_READ: begin
          if (rd_a != (WG+1)'(G)) rd_a <= rd_a + 1'b1;
          else if (!rd_v) state <= S_CALC;   // the last word is in lam_row
        end
        S_CALC: begin
          out_blk <= p_next;
          p_prev  <= p_next;
          r       <= r + WR'(1);
          state   <= S_OUT;
        end
        S_OUT: if (o_ready) begin
          if (out_sub == WB'(BPB - 1)) begin
            out_sub <= '0;
            if (blocks_out == WR'(MB - 1)) begin
              // frame complete: ready for the next one
              state   <= S_INFO;
              col     <= '0;
              written <= '0;
              sum     <= '0;
            end else begin
              blocks_out <= blocks_out + WR'(1);
              rd_a       <= '0;
              state      <= S_READ;
            end
          end else begin
            out_sub <= out_sub + WB'(1);
          end
        end
        default: ;
      endcase
    end
  end
endmodule
