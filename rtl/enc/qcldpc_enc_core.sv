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
// Hardware: a Z-bit block assembler; a 2-stage read-modify-write engine that
// XORs rot(u_c, s) into lambda (an MB x Z simple dual-port RAM), one column
// entry per clock, with write-to-read forwarding; per-row "written" flags
// instead of clearing lambda between frames; a running XOR of all rotated
// blocks for XOR_r lambda_r. Input is accepted for the next frame once the
// parity of the current one has been emitted.
module qcldpc_enc_core
  import qc_code_pkg::*;
#(
  parameter int    DATA_W   = 64,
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

  initial begin
    if (Z % DATA_W != 0)         $fatal(1, "qcldpc_enc_core: DATA_W must divide Z");
    if (INFO_BITS % DATA_W != 0) $fatal(1, "qcldpc_enc_core: DATA_W must divide INFO_BITS");
    if (DATA_W % 8 != 0)         $fatal(1, "qcldpc_enc_core: DATA_W must be a multiple of 8");
  end

  // rot(v, s)[i] = v[(i + s) mod Z]
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic [Z-1:0] rotr(input logic [Z-1:0] v, input logic [WS-1:0] s);
    logic [2*Z-1:0] vv;
    vv = {v, v} >> s;
    return vv[Z-1:0];
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // ---------------------------------------------------------------- ROM
  logic [W_ENC_WORD-1:0] rom [KB];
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
  logic [W_ENC_WORD-1:0] ent_word;
  logic [WK-1:0]         k;

  // lambda RAM, written flags, running sum
  logic [Z-1:0]  lam [MB];
  logic [MB-1:0] written;
  logic [Z-1:0]  sum;

  // engine stage A -> B
  logic          a_valid;
  logic [W_LAYER-1:0] a_layer;
  logic [Z-1:0]  a_rot;
  logic          a_fwd;
  logic [Z-1:0]  a_fwd_data;
  logic [Z-1:0]  lam_q;           // registered RAM read data

  // parity phase
  logic [Z-1:0]  p0, p_prev, out_blk;
  logic [WR-1:0] r;               // lambda row for the next parity block
  logic [WR-1:0] blocks_out;      // parity blocks emitted
  logic [WB-1:0] out_sub;

  // ---------------------------------------------------------------- input
  wire last_info_beat = beat_cnt == WIB'(INFO_BEATS - 1);
  wire handover_beat  = (sub == WB'(BPB - 1)) || last_info_beat;
  wire eng_last       = ublk_valid && (k == WK'(ENC_DV - 1));
  wire ublk_free      = !ublk_valid || eng_last;

  assign s_tready = enable && (state == S_INFO) && o_ready && !(handover_beat && !ublk_free);
  wire accept = s_tvalid && s_tready;

  assign engine_stall      = enable && (state == S_INFO) && s_tvalid && o_ready && handover_beat && !ublk_free;
  assign frame_start       = accept && (beat_cnt == '0);
  assign err_tlast_early   = accept && s_tlast && !last_info_beat;
  assign err_tlast_missing = accept && !s_tlast && last_info_beat;

  // the block including this beat, zero-filled past the info bits
  logic [Z-1:0] blk_next;
  always_comb begin
    blk_next = asm_blk;
    blk_next[DATA_W * sub +: DATA_W] = s_tdata;
  end

  // ---------------------------------------------------------------- engine
  // stage A: one column entry per clock
  wire [W_ENC_ENTRY-1:0] ent    = ent_word[W_ENC_ENTRY * k +: W_ENC_ENTRY];
  wire                   ent_ok = ent[W_ENC_ENTRY-1];
  wire [W_LAYER-1:0]     ent_l  = ent[WS +: W_LAYER];
  wire [WS-1:0]          ent_s  = ent[WS-1:0];

  // stage B: new lambda value
  wire [Z-1:0] b_old = a_fwd ? a_fwd_data : (written[a_layer] ? lam_q : '0);
  wire [Z-1:0] b_new = b_old ^ a_rot;

  // RAM ports
  logic              rd_en;
  logic [W_LAYER-1:0] rd_addr;
  always_comb begin
    rd_en   = 1'b0;
    rd_addr = ent_l;
    if (ublk_valid && ent_ok) rd_en = 1'b1;
    else if (state == S_READ) begin
      rd_en   = 1'b1;
      rd_addr = W_LAYER'(r);
    end
  end
  always_ff @(posedge clk) begin
    if (rd_en) lam_q <= lam[rd_addr];
    if (a_valid) lam[a_layer] <= b_new;
  end

  // ---------------------------------------------------------------- parity
  wire [Z-1:0] lam_r  = written[W_LAYER'(r)] ? lam_q : '0;
  wire [Z-1:0] p_next = (r == '0) ? (lam_r ^ rotr(p0, WS'(P0_S_END)))
                                  : (lam_r ^ p_prev ^ ((r == WR'(X_ROW)) ? rotr(p0, WS'(P0_S_MID)) : '0));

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
      a_valid    <= 1'b0;
      written    <= '0;
      sum        <= '0;
      r          <= '0;
      blocks_out <= '0;
      out_sub    <= '0;
    end else begin
      // ---- engine stage B: commit
      if (a_valid) begin
        written[a_layer] <= 1'b1;
        sum              <= sum ^ a_rot;
      end
      // ---- engine stage A: issue
      a_valid <= ublk_valid && ent_ok;
      if (ublk_valid) begin
        a_layer    <= ent_l;
        a_rot      <= rotr(ublk, ent_s);
        a_fwd      <= a_valid && (a_layer == ent_l);
        a_fwd_data <= b_new;
        if (k == WK'(ENC_DV - 1)) begin
          k          <= '0;
          ublk_valid <= 1'b0;
        end else begin
          k <= k + WK'(1);
        end
      end
      // ---- info input
      if (accept) begin
        if (handover_beat) begin
          ublk       <= blk_next;
          ublk_valid <= 1'b1;
          ent_word   <= rom[col];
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
      // ---- parity phase
      case (state)
        S_DRAIN: if (!ublk_valid && !a_valid) state <= S_P0;   // last block committed
        S_P0: begin
          p0         <= rotr(sum, WS'((Z - P0_S_MID) % Z));
          out_blk    <= rotr(sum, WS'((Z - P0_S_MID) % Z));
          r          <= '0;
          blocks_out <= '0;
          out_sub    <= '0;
          state      <= S_OUT;
        end
        S_READ: state <= S_CALC;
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
