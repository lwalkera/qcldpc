// Clocked testbench for qcldpc_dec_core (Verilator --binary --timing).
//
// Streams the frames of a `qcldpc vectors` set (read.mem) in back to back,
// as a source would, while earlier frames decode and are output. For each
// frame it compares, event by event and in order, the core's trace taps with
// the model's dumps (app_wr.mem, c2v_wr.mem, layer.mem, et_check.mem,
// post.mem), the decoded bytes with hard.mem and the status beat with
// expect.svh. Configuration (read mode, LUT, iteration limit, ET threshold,
// chain fix) comes from the set's vectors_pkg.sv and lut.mem. Each frame's
// command (read mode, hard-LUT index) goes on s_axi_st_cmd with its first beat; even
// frames select hard table lut_a and odd frames lut_b, which both hold the
// set's LUT, while the other tables hold it negated. The status beat must
// echo the command.
//
// Plusargs: +dir=<vector set> +first=N +count=N +repeat=N (send the range N
// times) +in_gap=PCT +out_stall=PCT (random source gaps / sink stalls)
// +serial=1 (send a frame only after the previous one is output)
// +lut_a=T +lut_b=T (hard tables 0-3 for even / odd frames; default 1, 2).
module dec_tb;
  import qc_code_pkg::*;

  parameter int NH     = 64;
  parameter int DATA_W = 64;
  parameter string VDIR = ".";
  parameter bit USE_TOP = 1'b0;   // 1: qcldpc_dec_top, configured and checked over APB
  parameter int IN_FIFO_DEPTH  = qc_code_pkg::N_TX / DATA_W;           // top only
  parameter int OUT_FIFO_DEPTH = qc_code_pkg::INFO_BITS / DATA_W + 1;  // top only

  localparam int G       = Z / NH;
  localparam int NV      = vectors_pkg::NUM_VECTORS;
  localparam int RB      = vectors_pkg::READ_BITS;
  localparam int CH_W    = vectors_pkg::W_CH;
  localparam int APP_W   = vectors_pkg::W_APP;
  localparam int C2V_W   = vectors_pkg::W_MAG + 1;
  localparam int WA      = vectors_pkg::W_ADDR;
  localparam int WAW     = vectors_pkg::W_APP_WORD;
  localparam int WCW     = vectors_pkg::W_C2V_WORD;
  localparam int WEW     = vectors_pkg::W_ET_WORD;
  localparam int WPW     = vectors_pkg::W_POST_WORD;
  localparam int WBK     = vectors_pkg::W_BANK;
  localparam int MAXAPP  = vectors_pkg::MAX_ITER * NUM_CIRC * G;
  localparam int MAXGRP  = vectors_pkg::MAX_ITER * MB * G;
  localparam int MAXLAY  = vectors_pkg::MAX_ITER * MB;
  localparam int INFO_BYTES = INFO_BITS / 8;
  localparam int IN_BEATS   = N_TX * RB / DATA_W;
  localparam int OUT_BEATS  = INFO_BITS / DATA_W;
  localparam int REC_W   = 2 * (C2V_W - 1) + $clog2(MAX_DEG) + 1;

  logic aclk = 0, rst_n = 0;
  always #2.5 aclk = ~aclk;

  // ---------------------------------------------------------------- DUT
  logic [DATA_W-1:0] s_tdata, m_tdata;
  logic s_tvalid = 0, s_tready, s_tlast = 0, m_tvalid, m_tready = 0, m_tlast;
  logic [2:0] s_cmd = '0;                  // frame command: [0] soft, [2:1] hard-LUT index
  logic [8*CH_W-1:0] cfg_lut, cfg_lut_h;   // soft table; the four hard tables
  logic tr_dec_start, tr_dec_end;
  logic busy, frame_start, frame_done, res_conv, res_resc, err_e, err_m;
  logic [1:0] phase;
  logic c_res_soft;          // core mode: the command echo ports (the status beat is checked)
  logic [1:0] c_res_sel;
  logic [15:0] res_layers, res_checks;
  logic tr_app_we, tr_rec_we, tr_layer_done, tr_layer_flag, tr_check, tr_post;
  logic [WA-1:0] tr_app_addr, tr_post_addr;
  logic [NH*APP_W-1:0] tr_app_data;
  logic [NH*REC_W-1:0] tr_rec_data;
  logic [15:0] tr_check_after;
  logic [MB-1:0] tr_check_mask, tr_check_pass;
  logic [WBK-1:0] tr_post_bank;

  logic psel = 0, penable = 0, pwrite = 0, pready, pslverr, irq;
  logic [11:0] paddr = '0;
  logic [31:0] pwdata = '0, prdata;

  if (USE_TOP) begin : g_top
    qcldpc_dec_top #(
      .NH(NH), .DATA_W(DATA_W), .CH_W(CH_W), .APP_W(APP_W), .C2V_W(C2V_W),
      .IN_FIFO_DEPTH(IN_FIFO_DEPTH), .OUT_FIFO_DEPTH(OUT_FIFO_DEPTH),
      .SCHED_FILE({VDIR, "/sched_nh64.mem"}), .GSTART_FILE({VDIR, "/group_start_nh64.mem"}),
      .LOFF_FILE({VDIR, "/layer_offset.mem"}), .CMASK_FILE({VDIR, "/col_layer_mask.mem"})
    ) dut (
      .aclk, .aresetn(rst_n),
      .s_axi_st_tdata(s_tdata), .s_axi_st_tvalid(s_tvalid), .s_axi_st_tready(s_tready), .s_axi_st_tlast(s_tlast),
      .s_axi_st_cmd(s_cmd),
      .m_axi_st_tdata(m_tdata), .m_axi_st_tvalid(m_tvalid), .m_axi_st_tready(m_tready), .m_axi_st_tlast(m_tlast),
      .psel, .penable, .pwrite, .paddr, .pwdata, .prdata, .pready, .pslverr, .irq,
      .tr_app_we, .tr_app_addr, .tr_app_data, .tr_rec_we, .tr_rec_data,
      .tr_layer_done, .tr_layer_flag, .tr_check, .tr_check_after, .tr_check_mask, .tr_check_pass,
      .tr_dec_start, .tr_dec_end, .tr_post, .tr_post_addr, .tr_post_bank
    );
    assign phase = 2'd0;
    assign frame_start = 1'b0;
    assign frame_done = 1'b0;
  end else begin : g_core
    assign prdata  = '0;
    assign pready  = 1'b1;
    assign pslverr = 1'b0;
    assign irq     = 1'b0;
  qcldpc_dec_core #(
      .NH(NH), .DATA_W(DATA_W), .CH_W(CH_W), .APP_W(APP_W), .C2V_W(C2V_W),
      .SCHED_FILE({VDIR, "/sched_nh64.mem"}), .GSTART_FILE({VDIR, "/group_start_nh64.mem"}),
      .LOFF_FILE({VDIR, "/layer_offset.mem"}), .CMASK_FILE({VDIR, "/col_layer_mask.mem"})
    ) dut (
      .clk(aclk), .rst_n, .enable(1'b1),
      .cfg_soft(s_cmd[0]), .cfg_lut_sel(s_cmd[2:1]), .cfg_lut_hard(cfg_lut_h), .cfg_lut_soft(cfg_lut),
      .cfg_iter_hard(8'(vectors_pkg::MAX_ITER)), .cfg_iter_soft(8'(vectors_pkg::MAX_ITER)),
      .cfg_et_k(7'(vectors_pkg::ET_CHECK_MAX)), .cfg_et_en(vectors_pkg::EARLY_TERM),
      .cfg_cf_en(vectors_pkg::CHAIN_FIX),
      .s_tdata, .s_tvalid, .s_tready, .s_tlast,
      .m_tdata, .m_tvalid, .m_tready, .m_tlast,
      .busy, .phase, .frame_start, .dec_start(tr_dec_start), .frame_done, .res_converged(res_conv),
      .res_rescued(res_resc), .res_soft(c_res_soft), .res_lut_sel(c_res_sel), .res_layers, .res_checks, .err_tlast_early(err_e), .err_tlast_missing(err_m),
      .tr_app_we, .tr_app_addr, .tr_app_data, .tr_rec_we, .tr_rec_data,
      .tr_layer_done, .tr_layer_flag, .tr_check, .tr_check_after, .tr_check_mask, .tr_check_pass,
      .tr_dec_end, .tr_post, .tr_post_addr, .tr_post_bank
    );
  end


  // ---------------------------------------------------------------- run state
  logic [WAW-1:0]   ref_app [MAXAPP];
  logic [WCW-1:0]   ref_c2v [MAXGRP];
  logic [0:0]       ref_lay [MAXLAY];
  logic [WEW-1:0]   ref_et  [MAXLAY];
  logic [WPW-1:0]   ref_post[512];
  logic [CH_W-1:0]  lut_m   [8];
  string dir;
  int first = 0, count = NV, reps = 1, in_gap = 0, out_stall = 20, serial = 0;
  int lut_a = 1, lut_b = 2;   // hard tables holding the set's LUT, used by even / odd frames
  int nframes = 0, nvec = 0;
  int errors = 0, v_errors = 0;
  // trace side: the frame being decoded
  int t_frame = -1;
  int n_app, n_c2v, n_lay, n_et, n_post, exp_layers_t, trace_layers;
  int i_app, i_c2v, i_lay, i_et, i_post;
  // per-frame results
  longint f_dec_cyc[$], f_gap[$], f_period[$];
  int     f_app[$], f_et[$], f_post[$];
  int frames_out = 0;
  int sum_layers = 0, sum_checks = 0, sum_failed = 0, sum_rescued = 0;
  logic [DATA_W-1:0] last_status;
  longint cyc = 0, t_dec_s = 0, t_dec_e = -1, t_first_beat = -1, t_first_dec = -1, t_done_prev = -1;

  always @(posedge aclk) cyc++;

  function automatic int vec_of(int f);
    return first + (f % nvec);
  endfunction

  function automatic logic [1:0] sel_of(int f);
    return 2'((f % 2 == 0) ? lut_a : lut_b);
  endfunction

  function automatic int expect_param(string path, string name);
    int fd, val;
    string line, rest;
    fd = $fopen(path, "r");
    if (fd == 0) $fatal(1, "cannot open %s", path);
    while ($fgets(line, fd) > 0)
      for (int i = 0; i + name.len() <= line.len(); i++)
        if (line.substr(i, i + name.len() - 1) == name)
          for (int j = i; j < line.len(); j++)
            if (line[j] == "=") begin
              rest = line.substr(j + 1, line.len() - 1);
              if ($sscanf(rest, " 1'b%d", val) == 1 || $sscanf(rest, " %d", val) == 1) begin
                $fclose(fd);
                return val;
              end
            end
    $fclose(fd);
    $fatal(1, "%s not found in %s", name, path);
    return -1;
  endfunction

  // ---------------------------------------------------------------- APB
  task automatic apb_write(input logic [11:0] a, input logic [31:0] d);
    @(negedge aclk);
    psel = 1; pwrite = 1; paddr = a; pwdata = d; penable = 0;
    @(negedge aclk);
    penable = 1;
    @(negedge aclk);
    psel = 0; penable = 0; pwrite = 0;
  endtask
  task automatic apb_read(input logic [11:0] a, output logic [31:0] d);
    @(negedge aclk);
    psel = 1; pwrite = 0; paddr = a; penable = 0;
    @(negedge aclk);
    penable = 1;
    #1 d = prdata;
    @(negedge aclk);
    psel = 0; penable = 0;
  endtask

  task automatic fail(input string msg);
    if (v_errors < 8) $display("  FAIL %s", msg);
    v_errors++;
    errors++;
  endtask

  // ---------------------------------------------------------------- trace monitors
  always @(posedge aclk) begin
    if (rst_n) begin
      if (tr_dec_start) begin   // the next frame starts decoding: load its references
        string vd;
        t_frame++;
        vd = $sformatf("%s/vec%03d", dir, vec_of(t_frame));
        n_app        = expect_param({vd, "/expect.svh"}, "VEC_APP_WRITES");
        n_c2v        = expect_param({vd, "/expect.svh"}, "VEC_C2V_WRITES");
        n_et         = expect_param({vd, "/expect.svh"}, "VEC_ET_CHECKS");
        n_post       = expect_param({vd, "/expect.svh"}, "VEC_POST_FLIPS");
        exp_layers_t = expect_param({vd, "/expect.svh"}, "VEC_LAYERS");
        trace_layers = expect_param({vd, "/expect.svh"}, "VEC_TRACE_LAYERS");
        n_lay        = trace_layers;
        if (n_app > 0)  $readmemh({vd, "/app_wr.mem"}, ref_app, 0, n_app - 1);
        if (n_c2v > 0)  $readmemh({vd, "/c2v_wr.mem"}, ref_c2v, 0, n_c2v - 1);
        if (n_lay > 0)  $readmemh({vd, "/layer.mem"}, ref_lay, 0, n_lay - 1);
        if (n_et > 0)   $readmemh({vd, "/et_check.mem"}, ref_et, 0, n_et - 1);
        if (n_post > 0) $readmemh({vd, "/post.mem"}, ref_post, 0, n_post - 1);
        i_app = 0; i_c2v = 0; i_lay = 0; i_et = 0; i_post = 0;
        f_gap.push_back(t_dec_e < 0 ? -1 : cyc - t_dec_e);
        if (t_first_dec < 0) t_first_dec = cyc;
        t_dec_s = cyc;
      end
      if (tr_app_we) begin
        if (i_app < n_app) begin
          if ({tr_app_addr, tr_app_data} !== ref_app[i_app])
            fail($sformatf("frame %0d app write %0d: addr %0d (ref %0d) data differs", t_frame, i_app,
                           tr_app_addr, ref_app[i_app][WAW-1 -: WA]));
        end
        i_app++;
      end
      if (tr_rec_we) begin
        if (i_c2v < n_c2v && tr_rec_data !== ref_c2v[i_c2v])
          fail($sformatf("frame %0d c2v record %0d differs", t_frame, i_c2v));
        i_c2v++;
      end
      if (tr_layer_done) begin
        if (i_lay < n_lay && tr_layer_flag !== ref_lay[i_lay][0])
          fail($sformatf("frame %0d layer flag %0d: %0d, ref %0d", t_frame, i_lay, tr_layer_flag, ref_lay[i_lay][0]));
        i_lay++;
      end
      if (tr_check) begin
        if (i_et >= n_et) fail($sformatf("frame %0d: extra check pass after %0d layers", t_frame, tr_check_after));
        else if ({tr_check_pass, tr_check_mask, tr_check_after} !== ref_et[i_et])
          fail($sformatf("frame %0d check pass %0d after %0d layers differs", t_frame, i_et, tr_check_after));
        i_et++;
      end
      if (tr_post) begin
        if (i_post >= n_post || {tr_post_addr, tr_post_bank} !== ref_post[i_post])
          fail($sformatf("frame %0d post flip %0d differs", t_frame, i_post));
        i_post++;
      end
      if (tr_dec_end) begin     // decoding and chain fix done: every event must have been seen
        if (i_app != n_app && trace_layers == exp_layers_t)
          fail($sformatf("frame %0d: %0d APP writes, ref %0d", t_frame, i_app, n_app));
        if (i_c2v != n_c2v && trace_layers == exp_layers_t)
          fail($sformatf("frame %0d: %0d c2v records, ref %0d", t_frame, i_c2v, n_c2v));
        if (i_lay != exp_layers_t) fail($sformatf("frame %0d: %0d layers, ref %0d", t_frame, i_lay, exp_layers_t));
        if (i_et != n_et)     fail($sformatf("frame %0d: %0d check passes, ref %0d", t_frame, i_et, n_et));
        if (i_post != n_post) fail($sformatf("frame %0d: %0d post flips, ref %0d", t_frame, i_post, n_post));
        f_dec_cyc.push_back(cyc - t_dec_s);
        f_app.push_back(i_app);
        f_et.push_back(i_et);
        f_post.push_back(i_post);
        t_dec_e = cyc;
      end
    end
  end

  // ---------------------------------------------------------------- source
  task automatic send_frames();
    logic [3:0] rd_pat [N_TX];
    for (int f = 0; f < nframes; f++) begin
      $readmemh($sformatf("%s/vec%03d/read.mem", dir, vec_of(f)), rd_pat);
      if (serial != 0 && frames_out < f) begin   // idle the bus while waiting for the previous frame
        @(negedge aclk);
        s_tvalid = 0;
        s_tlast  = 0;
        wait (frames_out >= f);
      end
      for (int b = 0; b < IN_BEATS; b++) begin
        logic [DATA_W-1:0] w;
        int bit_pos;
        for (int i = 0; i < DATA_W; i++) begin
          bit_pos = b * DATA_W + i;
          w[i] = rd_pat[bit_pos / RB][bit_pos % RB];
        end
        @(negedge aclk);
        while ($urandom_range(99) < in_gap) begin
          s_tvalid = 0;
          @(negedge aclk);
        end
        s_tdata  = w;
        s_tlast  = (b == IN_BEATS - 1);
        s_cmd    = (b == 0) ? {sel_of(f), 1'(RB == 3)} : 3'($urandom);   // ignored after the first beat
        s_tvalid = 1;
        #1;
        while (!s_tready) begin
          @(negedge aclk);
          #1;
        end
        if (t_first_beat < 0) t_first_beat = cyc;
        @(posedge aclk);
      end
    end
    @(negedge aclk);
    s_tvalid = 0;
    s_tlast  = 0;
  endtask

  // ---------------------------------------------------------------- sink
  task automatic receive_frames();
    logic [7:0] hard_b [INFO_BYTES];
    for (int f = 0; f < nframes; f++) begin
      string vd;
      int ob, exp_layers, exp_conv, exp_rescue, e0;
      logic [DATA_W-1:0] status;
      vd = $sformatf("%s/vec%03d", dir, vec_of(f));
      $readmemh({vd, "/hard.mem"}, hard_b);
      exp_layers = expect_param({vd, "/expect.svh"}, "VEC_LAYERS");
      exp_conv   = expect_param({vd, "/expect.svh"}, "VEC_CONVERGED");
      exp_rescue = expect_param({vd, "/expect.svh"}, "VEC_CHAIN_FIX");
      sum_checks += expect_param({vd, "/expect.svh"}, "VEC_ET_CHECKS");
      e0 = errors;
      ob = 0;
      while (ob < OUT_BEATS + 1) begin
        @(negedge aclk);
        m_tready = ($urandom_range(99) >= out_stall);
        #1;
        if (m_tvalid && m_tready) begin
          if (ob < OUT_BEATS) begin
            for (int i = 0; i < DATA_W / 8; i++)
              if (m_tdata[8*i +: 8] !== hard_b[ob * (DATA_W / 8) + i]) begin
                fail($sformatf("frame %0d output beat %0d byte %0d: %02x, ref %02x", f, ob, i,
                               m_tdata[8*i +: 8], hard_b[ob * (DATA_W / 8) + i]));
                break;
              end
            if (m_tlast) fail($sformatf("frame %0d: tlast before the status beat", f));
          end else begin
            status = m_tdata;
            if (!m_tlast) fail($sformatf("frame %0d: no tlast on the status beat", f));
          end
          ob++;
        end
      end
      @(posedge aclk);
      f_period.push_back(t_done_prev < 0 ? -1 : cyc - t_done_prev);
      t_done_prev = cyc;
      if (int'(status[15:0]) != exp_layers) fail($sformatf("frame %0d: layers %0d, ref %0d", f, status[15:0], exp_layers));
      if (int'(status[16]) != exp_conv)     fail($sformatf("frame %0d: converged %0d, ref %0d", f, status[16], exp_conv));
      if (int'(status[17]) != exp_rescue)   fail($sformatf("frame %0d: rescued %0d, ref %0d", f, status[17], exp_rescue));
      if (status[20:18] != {sel_of(f), 1'(RB == 3)} || status[23:21] != 3'd0)
        fail($sformatf("frame %0d: status command echo %0d, sent %0d", f, status[23:18], {sel_of(f), 1'(RB == 3)}));
      sum_layers += exp_layers;
      sum_failed += int'(exp_conv == 0);
      sum_rescued += exp_rescue;
      last_status = status;
      wait (f_dec_cyc.size() > f);
      $display("vec%03d (frame %0d): %0d layers, converged %0d, rescued %0d, %0d APP writes, %0d check passes, %0d post flips: %s",
               vec_of(f), f, status[15:0], status[16], status[17], f_app[f], f_et[f], f_post[f],
               errors == e0 ? "PASS" : "FAIL");
      if (f == 0)
        $display("        cycles: decode %0d (%0d per iteration); load before it %0d",
                 f_dec_cyc[f], f_dec_cyc[f] * MB / ((status[15:0] == 0) ? 64'd1 : 64'(status[15:0])),
                 t_first_dec - t_first_beat);
      else
        $display("        cycles: decode %0d (%0d per iteration); since the previous decode %0d; status to status %0d",
                 f_dec_cyc[f], f_dec_cyc[f] * MB / ((status[15:0] == 0) ? 64'd1 : 64'(status[15:0])),
                 f_gap[f], f_period[f]);
      frames_out++;
    end
    @(negedge aclk);
    m_tready = 0;
  endtask

  initial begin
    if (!$value$plusargs("dir=%s", dir)) $fatal(1, "missing +dir=");
    void'($value$plusargs("out_stall=%d", out_stall));
    void'($value$plusargs("in_gap=%d", in_gap));
    void'($value$plusargs("first=%d", first));
    void'($value$plusargs("count=%d", count));
    void'($value$plusargs("repeat=%d", reps));
    void'($value$plusargs("serial=%d", serial));
    void'($value$plusargs("lut_a=%d", lut_a));
    void'($value$plusargs("lut_b=%d", lut_b));
    nvec    = (first + count > NV) ? NV - first : count;
    nframes = nvec * reps;
    for (int p = 0; p < 8; p++) lut_m[p] = '0;
    $readmemh({dir, "/lut.mem"}, lut_m, 0, (1 << RB) - 1);
    cfg_lut = '0;
    for (int p = 0; p < (1 << RB); p++) cfg_lut[CH_W*p +: CH_W] = lut_m[p];
    // hard tables: the set's LUT in tables lut_a and lut_b, negated in the
    // others, so decoding with a wrong table breaks the trace comparison
    for (int t = 0; t < 4; t++)
      for (int p = 0; p < 2; p++)
        cfg_lut_h[CH_W*(2*t+p) +: CH_W] = (t == lut_a || t == lut_b) ? lut_m[p] : -lut_m[p];
    $display("dec_tb: %s, NH=%0d DATA_W=%0d, %0d-bit read, max %0d iterations, vectors %0d..%0d of %0d x %0d, %s",
             USE_TOP ? $sformatf("top (FIFOs %0d / %0d beats)", IN_FIFO_DEPTH, OUT_FIFO_DEPTH) : "core",
             NH, DATA_W, RB, vectors_pkg::MAX_ITER, first, first + nvec - 1, NV, reps,
             (serial != 0) ? "serial" : "streaming");
    repeat (5) @(posedge aclk);
    rst_n = 1;
    if (USE_TOP) begin
      logic [31:0] d;
      apb_read(12'h000, d);
      if (d != 32'h5144_4543) begin $display("  FAIL ID %08x", d); errors++; end
      apb_read(12'h028, d);
      if (d != {16'(OUT_FIFO_DEPTH), 16'(IN_FIFO_DEPTH)}) begin $display("  FAIL FIFO_DEPTHS %08x", d); errors++; end
      apb_write(12'h030, {16'd0, 8'(vectors_pkg::MAX_ITER), 8'(vectors_pkg::MAX_ITER)});
      apb_write(12'h034, 32'(vectors_pkg::ET_CHECK_MAX));
      if (RB == 3) begin
        apb_write(12'h044, {8'($signed(lut_m[3])), 8'($signed(lut_m[2])), 8'($signed(lut_m[1])), 8'($signed(lut_m[0]))});
        apb_write(12'h048, {8'($signed(lut_m[7])), 8'($signed(lut_m[6])), 8'($signed(lut_m[5])), 8'($signed(lut_m[4]))});
      end else begin
      end
      begin   // hard tables 0-3, a byte per entry, sign-extended
        logic [31:0] w [2];
        for (int t = 0; t < 4; t++)
          for (int p = 0; p < 2; p++)
            w[t / 2][8*(2*(t%2)+p) +: 8] = 8'($signed(cfg_lut_h[CH_W*(2*t+p) +: CH_W]));
        apb_write(12'h040, w[0]);
        apb_write(12'h04C, w[1]);
        apb_read(12'h04C, d);
        if (d[31:16] != w[1][31:16]) begin $display("  FAIL LUT_HARD23 readback %08x", d); errors++; end
      end
      apb_write(12'h008, {25'd0, vectors_pkg::CHAIN_FIX, vectors_pkg::EARLY_TERM, 5'b00001});
      apb_write(12'h024, 32'h800);   // IRQ on FRAME_DONE
    end
    fork
      send_frames();
      receive_frames();
    join
    begin
      longint dsum = 0, gsum = 0, psum = 0;
      longint ng = 0, np = 0, lsum = 0;
      for (int f = 0; f < nframes; f++) dsum += f_dec_cyc[f];
      for (int f = 1; f < nframes; f++) begin gsum += f_gap[f]; ng++; end
      for (int f = 1; f < nframes; f++) begin psum += f_period[f]; np++; end
      lsum = 64'(sum_layers);
      $display("summary: %0d frames, decode %0d cycles per iteration on average; between decodes %0d; status to status %0d",
               nframes, dsum * MB / ((lsum == 0) ? 1 : lsum), (ng == 0) ? -1 : gsum / ng, (np == 0) ? -1 : psum / np);
    end
    if (USE_TOP) begin
      logic [31:0] d;
      repeat (20) @(posedge aclk);
      apb_read(12'h010, d); if (d != nframes) begin $display("  FAIL FRAMES %0d, want %0d", d, nframes); errors++; end
      apb_read(12'h050, d); if (d != {last_status[31:24], 3'd0, last_status[20:16], last_status[15:0]}) begin
        $display("  FAIL LAST_RESULT %08x", d); errors++; end
      apb_read(12'h054, d); if (d != sum_failed) begin $display("  FAIL FRAMES_FAILED %0d", d); errors++; end
      apb_read(12'h058, d); if (d != sum_rescued) begin $display("  FAIL FRAMES_RESCUED %0d", d); errors++; end
      apb_read(12'h00C, d); if (d[11] != 1'b1 || irq != 1'b1) begin $display("  FAIL STATUS.FRAME_DONE / irq"); errors++; end
      if (d[0] != 1'b0) begin $display("  FAIL STATUS.BUSY after the last frame"); errors++; end
      apb_read(12'h100, d); if (d != nframes * IN_BEATS) begin $display("  FAIL DBG_IN_BEATS %0d", d); errors++; end
      apb_read(12'h114, d); if (d != nframes * (OUT_BEATS + 1)) begin $display("  FAIL DBG_OUT_BEATS %0d", d); errors++; end
      apb_read(12'h138, d); if (d != sum_layers) begin $display("  FAIL DBG_LAYERS %0d, want %0d", d, sum_layers); errors++; end
      apb_read(12'h13C, d); if (d != sum_checks) begin $display("  FAIL DBG_CHECK_PASSES %0d", d); errors++; end
      apb_read(12'h158, d); if (d != nframes) begin $display("  FAIL DBG_FRAMES_STARTED %0d", d); errors++; end
      begin
        logic [31:0] h0, h1, h2, h3, ld, dc, oc, lf, pd, im, om;
        apb_read(12'h144, h0); apb_read(12'h148, h1); apb_read(12'h14C, h2); apb_read(12'h150, h3);
        if (h0 + h1 + h2 + h3 != nframes) begin $display("  FAIL iteration histogram sum"); errors++; end
        apb_read(12'h128, ld); apb_read(12'h12C, dc); apb_read(12'h130, oc); apb_read(12'h134, lf);
        apb_read(12'h154, pd); apb_read(12'h10C, im); apb_read(12'h120, om);
        if (64'(dc) != f_dec_cyc.sum()) begin
          $display("  FAIL DBG_DECODE_CYCLES %0d, want %0d", dc, f_dec_cyc.sum()); errors++; end
        $display("  registers ok; cycles: load only %0d, decode %0d, output %0d, last frame %0d, last period %0d;",
                 ld, dc, oc, lf, pd);
        $display("  FIFO high water: in %0d, out %0d; iterations <=2/3-5/6-10/>10: %0d/%0d/%0d/%0d",
                 im, om, h0, h1, h2, h3);
      end
    end
    if (errors == 0) $display("PASS");
    else $fatal(1, "FAILED with %0d errors", errors);
    $finish;
  end
endmodule
