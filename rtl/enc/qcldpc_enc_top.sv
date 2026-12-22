// QC-LDPC encoder top: AXI4-Stream in/out, APB3 registers, optional debug
// counters. Register map: rtl/README.md.
//
//   s_axi_st (info, INFO_BITS/DATA_W beats per frame)
//        -> qcldpc_enc_core -> output FIFO (FIFO_DEPTH beats) -> m_axi_st (codeword)
//
// Stream ports are named s_axi_st_* / m_axi_st_* (AXI4-Stream); the
// X_INTERFACE_INFO attributes map them to Vivado's AXI4-Stream interface,
// which would otherwise take an s_axi_ prefix for memory-mapped AXI.
//
// One clock (aclk) for streams and APB; aresetn is synchronous, active low.
module qcldpc_enc_top
  import qc_code_pkg::*;
#(
  parameter int    DATA_W     = 64,
  parameter int    FIFO_DEPTH = 32,
  parameter bit    DEBUG      = 1'b1,
  parameter string ROM_FILE   = "enc_columns.mem"
) (
  input  logic              aclk,
  input  logic              aresetn,
  // info in
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TDATA" *)
  input  logic [DATA_W-1:0] s_axi_st_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TVALID" *)
  input  logic              s_axi_st_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TREADY" *)
  output logic              s_axi_st_tready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TLAST" *)
  input  logic              s_axi_st_tlast,
  // codeword out
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axi_st TDATA" *)
  output logic [DATA_W-1:0] m_axi_st_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axi_st TVALID" *)
  output logic              m_axi_st_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axi_st TREADY" *)
  input  logic              m_axi_st_tready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axi_st TLAST" *)
  output logic              m_axi_st_tlast,
  // APB3 slave
  input  logic              psel,
  input  logic              penable,
  input  logic              pwrite,
  input  logic [11:0]       paddr,
  input  logic [31:0]       pwdata,
  output logic [31:0]       prdata,
  output logic              pready,
  output logic              pslverr,
  // interrupt: a STATUS error bit is set and enabled in IRQ_EN
  output logic              irq
);
  localparam int LW = $clog2(FIFO_DEPTH + 1);

  // ---------------------------------------------------------------- control
  logic ctrl_enable, soft_reset, dbg_clear;
  wire  core_rst_n = aresetn && !soft_reset;

  // ---------------------------------------------------------------- core
  logic [DATA_W-1:0] o_data;
  logic              o_valid, o_ready, o_last;
  logic busy, parity_phase, frame_start, frame_done, err_early, err_missing, engine_stall;

  qcldpc_enc_core #(.DATA_W(DATA_W), .ROM_FILE(ROM_FILE)) u_core (
    .clk(aclk), .rst_n(core_rst_n), .enable(ctrl_enable),
    .s_tdata(s_axi_st_tdata), .s_tvalid(s_axi_st_tvalid), .s_tready(s_axi_st_tready), .s_tlast(s_axi_st_tlast),
    .o_data, .o_valid, .o_ready, .o_last,
    .busy, .parity_phase, .frame_start, .frame_done,
    .err_tlast_early(err_early), .err_tlast_missing(err_missing), .engine_stall
  );

  // ---------------------------------------------------------------- output FIFO
  logic [LW-1:0] fifo_level;
  logic [31:0]   fifo_max, fifo_full;
  qcldpc_sync_fifo #(.WIDTH(DATA_W + 1), .DEPTH(FIFO_DEPTH), .DEBUG(DEBUG)) u_ofifo (
    .clk(aclk), .rst_n(core_rst_n),
    .in_valid(o_valid), .in_ready(o_ready), .in_data({o_last, o_data}),
    .out_valid(m_axi_st_tvalid), .out_ready(m_axi_st_tready), .out_data({m_axi_st_tlast, m_axi_st_tdata}),
    .level(fifo_level), .dbg_clear, .dbg_max_level(fifo_max), .dbg_full_cycles(fifo_full)
  );

  // ---------------------------------------------------------------- debug counters
  logic [31:0] c_in_beats, c_in_stall, c_eng_stall, c_out_beats, c_out_bp, c_frame_cycles, c_last_frame;
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c0 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(s_axi_st_tvalid && s_axi_st_tready), .value(c_in_beats));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c1 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(s_axi_st_tvalid && !s_axi_st_tready), .value(c_in_stall));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c2 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(engine_stall), .value(c_eng_stall));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c3 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(m_axi_st_tvalid && m_axi_st_tready), .value(c_out_beats));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c4 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(m_axi_st_tvalid && !m_axi_st_tready), .value(c_out_bp));
  // cycles from a frame's first info beat to its last parity beat into the FIFO
  logic in_frame;
  always_ff @(posedge aclk) begin
    if (!core_rst_n)      in_frame <= 1'b0;
    else if (frame_start) in_frame <= 1'b1;
    else if (frame_done)  in_frame <= 1'b0;
  end
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c5 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear || frame_start),
    .inc(in_frame), .value(c_frame_cycles));
  if (DEBUG) begin : g_last
    always_ff @(posedge aclk) begin
      if (!aresetn || dbg_clear) c_last_frame <= '0;
      else if (frame_done)       c_last_frame <= c_frame_cycles + 32'd1;
    end
  end else begin : g_nolast
    assign c_last_frame = '0;
    logic unused_dbg;
    assign unused_dbg = &{1'b0, c_frame_cycles};
  end

  // ---------------------------------------------------------------- registers
  localparam logic [31:0] ID      = 32'h5145_4E43;   // "QENC"
  localparam logic [31:0] VERSION = 32'h0001_0000;   // 1.0

  logic [31:0] frames;
  logic        st_err_early, st_err_missing;
  logic [1:0]  irq_en;

  wire wr = psel && penable && pwrite;
  assign pready  = 1'b1;
  assign pslverr = 1'b0;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ctrl_enable    <= 1'b1;
      soft_reset     <= 1'b0;
      dbg_clear      <= 1'b0;
      irq_en         <= '0;
      frames         <= '0;
      st_err_early   <= 1'b0;
      st_err_missing <= 1'b0;
    end else begin
      soft_reset <= 1'b0;
      dbg_clear  <= 1'b0;
      if (frame_done)  frames         <= frames + 32'd1;
      if (err_early)   st_err_early   <= 1'b1;
      if (err_missing) st_err_missing <= 1'b1;
      if (wr) begin
        case (paddr)
          12'h008: begin
            ctrl_enable <= pwdata[0];
            soft_reset  <= pwdata[1];
            dbg_clear   <= pwdata[2];
          end
          12'h00C: begin  // write 1 to clear
            if (pwdata[8]) st_err_early   <= 1'b0;
            if (pwdata[9]) st_err_missing <= 1'b0;
          end
          12'h024: irq_en <= pwdata[9:8];
          default: ;
        endcase
      end
    end
  end
  assign irq = |({st_err_missing, st_err_early} & irq_en);

  always_comb begin
    prdata = '0;
    case (paddr)
      12'h000: prdata = ID;
      12'h004: prdata = VERSION;
      12'h008: prdata = {31'd0, ctrl_enable};
      12'h00C: prdata = {22'd0, st_err_missing, st_err_early, 6'd0, parity_phase, busy};
      12'h010: prdata = frames;
      12'h014: prdata = {16'(DATA_W), 16'(Z)};
      12'h018: prdata = {16'(MB), 16'(KB)};
      12'h01C: prdata = 32'(INFO_BITS);
      12'h020: prdata = {16'(FIFO_DEPTH), 15'd0, DEBUG};
      12'h024: prdata = {22'd0, irq_en, 8'd0};
      // debug counters (0 when DEBUG = 0)
      12'h100: prdata = c_in_beats;
      12'h104: prdata = c_in_stall;
      12'h108: prdata = c_eng_stall;
      12'h10C: prdata = c_out_beats;
      12'h110: prdata = c_out_bp;
      12'h114: prdata = DEBUG ? 32'(fifo_level) : 32'd0;
      12'h118: prdata = fifo_max;
      12'h11C: prdata = fifo_full;
      12'h120: prdata = c_last_frame;
      default: prdata = '0;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pwdata[31:10], pwdata[7:3]};
endmodule
