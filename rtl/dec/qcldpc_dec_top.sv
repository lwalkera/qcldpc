// QC-LDPC decoder top: AXI4-Stream in/out through FIFOs, APB3 registers,
// optional debug counters. Register map: rtl/README.md.
//
//   s_axi_st (read patterns) -> input FIFO -> qcldpc_dec_core -> output FIFO -> m_axi_st
//   (decoded info bytes, then one status beat with tlast)
//
// Page buffers: by default each FIFO holds one page (the input FIFO one
// hard-read page, the output FIFO one decoded page plus its status beat), in
// block RAM. The source can then send the next page while the current one
// decodes, and the sink can drain a page while the next one decodes; the core
// spends only one combined load/output pass per page outside decoding. A
// depth of 0 removes a FIFO (for example when a DMA engine buffers pages in
// external memory and streams them at the core's pace); small depths give
// plain distributed-RAM FIFOs.
//
// Frame command on s_axi_st_cmd, sampled with a frame's first beat and ignored
// on the others: CMD_SOFT = read mode (0: 1-bit hard, 1: 3-bit soft), CMD_LUT
// = hard-LUT index (LUT_HARD table 0..3; ignored for soft reads). It is the
// s_axi_st interface's TUSER signal (X_INTERFACE_INFO maps it for Vivado IP
// packaging), named for what it carries. It
// travels with the frame through the input FIFO, so commands can be queued:
// each frame decodes with the mode and table it was sent with, and its status
// beat echoes them.
//
// Stream ports are named s_axi_st_* / m_axi_st_* (AXI4-Stream); the
// X_INTERFACE_INFO attributes map them to Vivado's AXI4-Stream interface,
// which would otherwise take an s_axi_ prefix for memory-mapped AXI.
//
// One clock (aclk) for streams and APB; aresetn is synchronous, active low.
// The tr_* outputs are the core's trace taps for testbenches; leave them
// unconnected in a design and they synthesise away.
module qcldpc_dec_top
  import qc_code_pkg::*;
#(
  parameter int    NH             = 64,
  parameter int    DATA_W         = 64,
  parameter int    CH_W           = 5,
  parameter int    APP_W          = 9,
  parameter int    C2V_W          = 7,
  parameter int    IN_FIFO_DEPTH  = N_TX / DATA_W,            // beats; one hard-read page, 0 = none
  parameter int    OUT_FIFO_DEPTH = INFO_BITS / DATA_W + 1,   // beats; one decoded page + status, 0 = none
  parameter bit    DEBUG          = 1'b1,
  parameter string SCHED_FILE     = "sched_nh64.mem",
  parameter string GSTART_FILE    = "group_start_nh64.mem",
  parameter string LOFF_FILE      = "layer_offset.mem",
  parameter string CMASK_FILE     = "col_layer_mask.mem",
  localparam int   G              = Z / NH,
  localparam int   WA             = $clog2(NB * G),
  localparam int   WNH            = (NH > 1) ? $clog2(NH) : 1,
  localparam int   REC_W          = 2 * (C2V_W - 1) + $clog2(MAX_DEG) + 1
) (
  input  logic              aclk,
  input  logic              aresetn,
  // read patterns in
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TDATA" *)
  input  logic [DATA_W-1:0] s_axi_st_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TVALID" *)
  input  logic              s_axi_st_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TREADY" *)
  output logic              s_axi_st_tready,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TLAST" *)
  input  logic              s_axi_st_tlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axi_st TUSER" *)
  input  logic [2:0]        s_axi_st_cmd,   // frame command, first beat: CMD_SOFT, CMD_LUT
  // decoded info + status out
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
  output logic              irq,
  // trace taps (testbench only)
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
  output logic                tr_dec_start,
  output logic                tr_dec_end,
  output logic                tr_post,
  output logic [WA-1:0]       tr_post_addr,
  output logic [WNH-1:0]      tr_post_bank
);
  localparam int ILW = $clog2(IN_FIFO_DEPTH + 2);
  localparam int OLW = $clog2(OUT_FIFO_DEPTH + 2);
  localparam int HARD_BEATS = N_TX / DATA_W;
  // s_axi_st_cmd fields
  localparam int CMD_SOFT = 0;          // read mode: 0 hard 1-bit, 1 soft 3-bit
  localparam int CMD_LUT  = 1;          // [CMD_LUT +: 2]: hard-LUT index
  localparam int SOFT_BEATS = 3 * N_TX / DATA_W;

  // ---------------------------------------------------------------- registers (state)
  logic       ctrl_enable, soft_reset, dbg_clear, ctrl_et_en, ctrl_cf_en;
  logic [7:0] iter_hard, iter_soft;
  logic [6:0] et_k;
  logic [7:0] lut_hard [8];          // table t, entry p at [2*t + p]
  logic [7:0] lut_soft [8];
  wire  core_rst_n = aresetn && !soft_reset;

  logic [8*CH_W-1:0] cfg_lut_hard;
  logic [8*CH_W-1:0] cfg_lut_soft;
  always_comb begin
    for (int p = 0; p < 8; p++) cfg_lut_hard[CH_W*p +: CH_W] = lut_hard[p][CH_W-1:0];
    for (int p = 0; p < 8; p++) cfg_lut_soft[CH_W*p +: CH_W] = lut_soft[p][CH_W-1:0];
  end

  // ---------------------------------------------------------------- command tag
  // Frames are counted by beats on s_axi_st; each beat carries its frame's
  // command, taken from s_axi_st_cmd on the first beat.
  logic [$clog2(SOFT_BEATS + 1)-1:0] tag_beats;   // beats of the current frame so far, 0 = between frames
  logic [2:0]                        tag_cmd;
  wire  s_acc     = s_axi_st_tvalid && s_axi_st_tready;
  wire  [2:0] beat_cmd = (tag_beats == '0) ? s_axi_st_cmd : tag_cmd;
  wire  beat_soft = beat_cmd[CMD_SOFT];
  always_ff @(posedge aclk) begin
    if (!core_rst_n) begin
      tag_beats <= '0;
      tag_cmd   <= '0;
    end else if (s_acc) begin
      if (tag_beats == '0) tag_cmd <= s_axi_st_cmd;
      tag_beats <= (tag_beats + 1'b1 == $bits(tag_beats)'(beat_soft ? SOFT_BEATS : HARD_BEATS))
                   ? '0 : tag_beats + 1'b1;
    end
  end

  // ---------------------------------------------------------------- input FIFO
  logic [DATA_W-1:0] ci_data;
  logic              ci_valid, ci_ready, ci_last;
  logic [2:0]        ci_cmd;
  logic [ILW-1:0]    ififo_level;
  logic [31:0]       ififo_max, ififo_full;
  if (IN_FIFO_DEPTH > 0) begin : g_ififo
    qcldpc_sync_fifo #(.WIDTH(DATA_W + 4), .DEPTH(IN_FIFO_DEPTH), .DEBUG(DEBUG)) u_ififo (
      .clk(aclk), .rst_n(core_rst_n),
      .in_valid(s_axi_st_tvalid), .in_ready(s_axi_st_tready), .in_data({beat_cmd, s_axi_st_tlast, s_axi_st_tdata}),
      .out_valid(ci_valid), .out_ready(ci_ready), .out_data({ci_cmd, ci_last, ci_data}),
      .level(ififo_level), .dbg_clear, .dbg_max_level(ififo_max), .dbg_full_cycles(ififo_full)
    );
  end else begin : g_no_ififo
    assign {ci_cmd, ci_last, ci_data, ci_valid} = {beat_cmd, s_axi_st_tlast, s_axi_st_tdata, s_axi_st_tvalid};
    assign s_axi_st_tready = ci_ready;
    assign ififo_level   = '0;
    assign ififo_max     = '0;
    assign ififo_full    = '0;
  end

  // ---------------------------------------------------------------- core
  logic [DATA_W-1:0] co_data;
  logic              co_valid, co_ready, co_last;
  logic              busy, frame_start, dec_start, frame_done, res_conv, res_resc, err_early, err_missing;
  logic              res_soft;
  logic [1:0]        phase, res_sel;
  logic [15:0]       res_layers, res_checks;
  qcldpc_dec_core #(
    .NH(NH), .DATA_W(DATA_W), .CH_W(CH_W), .APP_W(APP_W), .C2V_W(C2V_W),
    .SCHED_FILE(SCHED_FILE), .GSTART_FILE(GSTART_FILE), .LOFF_FILE(LOFF_FILE), .CMASK_FILE(CMASK_FILE)
  ) u_core (
    .clk(aclk), .rst_n(core_rst_n), .enable(ctrl_enable),
    .cfg_soft(ci_cmd[CMD_SOFT]), .cfg_lut_sel(ci_cmd[CMD_LUT +: 2]), .cfg_lut_hard, .cfg_lut_soft, .cfg_iter_hard(iter_hard), .cfg_iter_soft(iter_soft),
    .cfg_et_k(et_k), .cfg_et_en(ctrl_et_en), .cfg_cf_en(ctrl_cf_en),
    .s_tdata(ci_data), .s_tvalid(ci_valid), .s_tready(ci_ready), .s_tlast(ci_last),
    .m_tdata(co_data), .m_tvalid(co_valid), .m_tready(co_ready), .m_tlast(co_last),
    .busy, .phase, .frame_start, .dec_start, .frame_done, .res_converged(res_conv), .res_rescued(res_resc),
    .res_soft, .res_lut_sel(res_sel),
    .res_layers, .res_checks, .err_tlast_early(err_early), .err_tlast_missing(err_missing),
    .tr_app_we, .tr_app_addr, .tr_app_data, .tr_rec_we, .tr_rec_data,
    .tr_layer_done, .tr_layer_flag, .tr_check, .tr_check_after, .tr_check_mask, .tr_check_pass,
    .tr_dec_end, .tr_post, .tr_post_addr, .tr_post_bank
  );
  assign tr_dec_start = dec_start;

  // ---------------------------------------------------------------- output FIFO
  logic [OLW-1:0] ofifo_level;
  logic [31:0]    ofifo_max, ofifo_full;
  if (OUT_FIFO_DEPTH > 0) begin : g_ofifo
    qcldpc_sync_fifo #(.WIDTH(DATA_W + 1), .DEPTH(OUT_FIFO_DEPTH), .DEBUG(DEBUG)) u_ofifo (
      .clk(aclk), .rst_n(core_rst_n),
      .in_valid(co_valid), .in_ready(co_ready), .in_data({co_last, co_data}),
      .out_valid(m_axi_st_tvalid), .out_ready(m_axi_st_tready), .out_data({m_axi_st_tlast, m_axi_st_tdata}),
      .level(ofifo_level), .dbg_clear, .dbg_max_level(ofifo_max), .dbg_full_cycles(ofifo_full)
    );
  end else begin : g_no_ofifo
    assign {m_axi_st_tlast, m_axi_st_tdata, m_axi_st_tvalid} = {co_last, co_data, co_valid};
    assign co_ready    = m_axi_st_tready;
    assign ofifo_level = '0;
    assign ofifo_max   = '0;
    assign ofifo_full  = '0;
  end

  // ---------------------------------------------------------------- debug counters
  wire  [15:0] l = res_layers;
  logic [31:0] c_in_beats, c_in_stall, c_out_beats, c_out_bp, c_load, c_dec, c_out, c_frame, c_last_frame;
  logic [31:0] c_period, c_last_period, c_started;
  logic [31:0] c_layers, c_checks, c_conv, c_h0, c_h1, c_h2, c_h3;
  logic        in_frame;
  always_ff @(posedge aclk) begin
    if (!core_rst_n)      in_frame <= 1'b0;
    else if (dec_start)   in_frame <= 1'b1;
    else if (frame_done)  in_frame <= 1'b0;
  end
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c0 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(s_axi_st_tvalid && s_axi_st_tready), .value(c_in_beats));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c1 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(s_axi_st_tvalid && !s_axi_st_tready), .value(c_in_stall));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c2 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(m_axi_st_tvalid && m_axi_st_tready), .value(c_out_beats));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c3 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(m_axi_st_tvalid && !m_axi_st_tready), .value(c_out_bp));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c4 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(phase == 2'd1), .value(c_load));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c5 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(phase == 2'd2), .value(c_dec));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c6 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(phase == 2'd3), .value(c_out));
  // decode start -> status beat of one frame, and status beat -> status beat
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c7 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear || dec_start),
    .inc(in_frame), .value(c_frame));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c11 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear || frame_done),
    .inc(1'b1), .value(c_period));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c12 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(frame_start), .value(c_started));
  // per-frame accumulations at frame end
  wire fd = frame_done;
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c8 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(tr_layer_done), .value(c_layers));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c9 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(tr_check), .value(c_checks));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_c10 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(fd && res_conv), .value(c_conv));
  // iterations per frame = ceil(layers / MB): <= 2, 3..5, 6..10, > 10
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_h0 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(fd && l <= 16'(2 * MB)), .value(c_h0));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_h1 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(fd && l > 16'(2 * MB) && l <= 16'(5 * MB)), .value(c_h1));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_h2 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(fd && l > 16'(5 * MB) && l <= 16'(10 * MB)), .value(c_h2));
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_h3 (.clk(aclk), .rst_n(aresetn), .clear(dbg_clear),
    .inc(fd && l > 16'(10 * MB)), .value(c_h3));
  if (DEBUG) begin : g_last
    always_ff @(posedge aclk) begin
      if (!aresetn || dbg_clear) begin
        c_last_frame  <= '0;
        c_last_period <= '0;
      end else if (frame_done) begin
        c_last_frame  <= c_frame + 32'd1;
        c_last_period <= c_period + 32'd1;
      end
    end
  end else begin : g_nolast
    assign c_last_frame  = '0;
    assign c_last_period = '0;
    logic unused_dbg;
    assign unused_dbg = &{1'b0, c_frame, c_period};
  end

  // ---------------------------------------------------------------- APB
  localparam logic [31:0] ID      = 32'h5144_4543;   // "QDEC"
  localparam logic [31:0] VERSION = 32'h0003_0000;

  logic [31:0] frames, frames_failed, frames_rescued, last_result;
  logic        st_err_early, st_err_missing, st_dec_fail, st_frame_done;
  logic [3:0]  irq_en;

  wire wr = psel && penable && pwrite;
  assign pready  = 1'b1;
  assign pslverr = 1'b0;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ctrl_enable    <= 1'b1;
      ctrl_et_en     <= 1'b1;
      ctrl_cf_en     <= 1'b1;
      soft_reset     <= 1'b0;
      dbg_clear      <= 1'b0;
      iter_hard      <= 8'd30;
      iter_soft      <= 8'd50;
      et_k           <= 7'd4;
      for (int t = 0; t < 4; t++) begin
        lut_hard[2*t]   <= 8'(15);
        lut_hard[2*t+1] <= 8'(-15);
      end
      lut_soft[0]    <= 8'(15);
      lut_soft[1]    <= 8'(10);
      lut_soft[2]    <= 8'(6);
      lut_soft[3]    <= 8'(2);
      lut_soft[4]    <= 8'(-2);
      lut_soft[5]    <= 8'(-6);
      lut_soft[6]    <= 8'(-10);
      lut_soft[7]    <= 8'(-15);
      irq_en         <= '0;
      frames         <= '0;
      frames_failed  <= '0;
      frames_rescued <= '0;
      last_result    <= '0;
      st_err_early   <= 1'b0;
      st_err_missing <= 1'b0;
      st_dec_fail    <= 1'b0;
      st_frame_done  <= 1'b0;
    end else begin
      soft_reset <= 1'b0;
      dbg_clear  <= 1'b0;
      if (err_early)   st_err_early   <= 1'b1;
      if (err_missing) st_err_missing <= 1'b1;
      if (frame_done) begin
        frames        <= frames + 32'd1;
        st_frame_done <= 1'b1;
        last_result   <= {(res_checks > 16'd255) ? 8'd255 : res_checks[7:0], 3'd0, res_sel, res_soft,
                          res_resc, res_conv, res_layers};
        if (!res_conv) begin
          frames_failed <= frames_failed + 32'd1;
          st_dec_fail   <= 1'b1;
        end
        if (res_resc) frames_rescued <= frames_rescued + 32'd1;
      end
      if (wr) begin
        case (paddr)
          12'h008: begin
            ctrl_enable <= pwdata[0];
            soft_reset  <= pwdata[1];
            dbg_clear   <= pwdata[2];
            ctrl_et_en  <= pwdata[5];
            ctrl_cf_en  <= pwdata[6];
          end
          12'h00C: begin
            if (pwdata[8])  st_err_early   <= 1'b0;
            if (pwdata[9])  st_err_missing <= 1'b0;
            if (pwdata[10]) st_dec_fail    <= 1'b0;
            if (pwdata[11]) st_frame_done  <= 1'b0;
          end
          12'h024: irq_en <= pwdata[11:8];
          12'h030: begin
            iter_hard <= pwdata[7:0];
            iter_soft <= pwdata[15:8];
          end
          12'h034: et_k <= pwdata[6:0];
          12'h040: for (int p = 0; p < 4; p++) lut_hard[p]     <= pwdata[8*p +: 8];   // tables 0, 1
          12'h04C: for (int p = 0; p < 4; p++) lut_hard[p + 4] <= pwdata[8*p +: 8];   // tables 2, 3
          12'h044: for (int p = 0; p < 4; p++) lut_soft[p]     <= pwdata[8*p +: 8];
          12'h048: for (int p = 0; p < 4; p++) lut_soft[p + 4] <= pwdata[8*p +: 8];
          default: ;
        endcase
      end
    end
  end
  wire [3:0] st_err = {st_frame_done, st_dec_fail, st_err_missing, st_err_early};
  assign irq = |(st_err & irq_en);

  always_comb begin
    prdata = '0;
    case (paddr)
      12'h000: prdata = ID;
      12'h004: prdata = VERSION;
      12'h008: prdata = {25'd0, ctrl_cf_en, ctrl_et_en, 4'd0, ctrl_enable};
      12'h00C: prdata = {20'd0, st_err, 5'd0, phase, busy};
      12'h010: prdata = frames;
      12'h014: prdata = {16'(DATA_W), 16'(Z)};
      12'h018: prdata = {16'(MB), 16'(KB)};
      12'h01C: prdata = {12'd0, 4'(C2V_W), 4'(APP_W), 4'(CH_W), 8'(NH)};
      12'h020: prdata = {31'd0, DEBUG};
      12'h024: prdata = {20'd0, irq_en, 8'd0};
      12'h028: prdata = {16'(OUT_FIFO_DEPTH), 16'(IN_FIFO_DEPTH)};
      12'h030: prdata = {16'd0, iter_soft, iter_hard};
      12'h034: prdata = {25'd0, et_k};
      12'h040: prdata = {lut_hard[3], lut_hard[2], lut_hard[1], lut_hard[0]};
      12'h044: prdata = {lut_soft[3], lut_soft[2], lut_soft[1], lut_soft[0]};
      12'h048: prdata = {lut_soft[7], lut_soft[6], lut_soft[5], lut_soft[4]};
      12'h04C: prdata = {lut_hard[7], lut_hard[6], lut_hard[5], lut_hard[4]};
      12'h050: prdata = last_result;
      12'h054: prdata = frames_failed;
      12'h058: prdata = frames_rescued;
      // debug counters (0 when DEBUG = 0)
      12'h100: prdata = c_in_beats;
      12'h104: prdata = c_in_stall;
      12'h108: prdata = DEBUG ? 32'(ififo_level) : 32'd0;
      12'h10C: prdata = ififo_max;
      12'h110: prdata = ififo_full;
      12'h114: prdata = c_out_beats;
      12'h118: prdata = c_out_bp;
      12'h11C: prdata = DEBUG ? 32'(ofifo_level) : 32'd0;
      12'h120: prdata = ofifo_max;
      12'h124: prdata = ofifo_full;
      12'h128: prdata = c_load;
      12'h12C: prdata = c_dec;
      12'h130: prdata = c_out;
      12'h134: prdata = c_last_frame;
      12'h138: prdata = c_layers;
      12'h13C: prdata = c_checks;
      12'h140: prdata = c_conv;
      12'h144: prdata = c_h0;
      12'h148: prdata = c_h1;
      12'h14C: prdata = c_h2;
      12'h150: prdata = c_h3;
      12'h154: prdata = c_last_period;
      12'h158: prdata = c_started;
      default: prdata = '0;
    endcase
  end

  logic unused;
  assign unused = &{1'b0, pwdata[31:16], lut_hard[0][7:CH_W], lut_hard[1][7:CH_W], lut_hard[2][7:CH_W],
                    lut_hard[3][7:CH_W], lut_hard[4][7:CH_W], lut_hard[5][7:CH_W], lut_hard[6][7:CH_W],
                    lut_hard[7][7:CH_W], res_checks[15:8]};
endmodule
