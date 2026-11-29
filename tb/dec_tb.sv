// Clocked testbench for qcldpc_dec_core (Verilator --binary --timing).
//
// For every frame of a `qcldpc vectors` set: stream read.mem in, then compare,
// event by event and in order, the core's trace taps with the model's dumps
// (app_wr.mem, c2v_wr.mem, layer.mem, et_check.mem, post.mem), the decoded
// bytes with hard.mem and the status beat with expect.svh. Configuration
// (read mode, LUT, iteration limit, ET threshold, chain fix) comes from the
// set's vectors_pkg.sv and lut.mem.
//
// Plusargs: +dir=<vector set> +out_stall=PCT +first=N +count=N
module dec_tb;
  import qc_code_pkg::*;

  parameter int NH     = 64;
  parameter int DATA_W = 64;
  parameter string VDIR = ".";
  parameter bit USE_TOP = 1'b0;   // 1: qcldpc_dec_top, configured and checked over APB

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
  logic [8*CH_W-1:0] cfg_lut;
  logic busy, frame_start, frame_done, res_conv, res_resc, err_e, err_m;
  logic [1:0] phase, phase_q = 0;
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
      .SCHED_FILE({VDIR, "/sched_nh64.mem"}), .GSTART_FILE({VDIR, "/group_start_nh64.mem"}),
      .LOFF_FILE({VDIR, "/layer_offset.mem"}), .CMASK_FILE({VDIR, "/col_layer_mask.mem"})
    ) dut (
      .aclk, .aresetn(rst_n),
      .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready), .s_axis_tlast(s_tlast),
      .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready), .m_axis_tlast(m_tlast),
      .psel, .penable, .pwrite, .paddr, .pwdata, .prdata, .pready, .pslverr, .irq,
      .tr_app_we, .tr_app_addr, .tr_app_data, .tr_rec_we, .tr_rec_data,
      .tr_layer_done, .tr_layer_flag, .tr_check, .tr_check_after, .tr_check_mask, .tr_check_pass,
      .tr_post, .tr_post_addr, .tr_post_bank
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
      .cfg_soft(RB == 3), .cfg_lut,
      .cfg_iter_hard(8'(vectors_pkg::MAX_ITER)), .cfg_iter_soft(8'(vectors_pkg::MAX_ITER)),
      .cfg_et_k(7'(vectors_pkg::ET_CHECK_MAX)), .cfg_et_en(vectors_pkg::EARLY_TERM),
      .cfg_cf_en(vectors_pkg::CHAIN_FIX),
      .s_tdata, .s_tvalid, .s_tready, .s_tlast,
      .m_tdata, .m_tvalid, .m_tready, .m_tlast,
      .busy, .phase, .frame_start, .frame_done, .res_converged(res_conv), .res_rescued(res_resc),
      .res_layers, .res_checks, .err_tlast_early(err_e), .err_tlast_missing(err_m),
      .tr_app_we, .tr_app_addr, .tr_app_data, .tr_rec_we, .tr_rec_data,
      .tr_layer_done, .tr_layer_flag, .tr_check, .tr_check_after, .tr_check_mask, .tr_check_pass,
      .tr_post, .tr_post_addr, .tr_post_bank
    );
  end


  // ---------------------------------------------------------------- reference data
  logic [WAW-1:0]   ref_app [MAXAPP];
  logic [WCW-1:0]   ref_c2v [MAXGRP];
  logic [0:0]       ref_lay [MAXLAY];
  logic [WEW-1:0]   ref_et  [MAXLAY];
  logic [WPW-1:0]   ref_post[512];
  logic [3:0]       rd_pat  [N_TX];
  logic [7:0]       hard_b  [INFO_BYTES];
  logic [CH_W-1:0]  lut_m   [8];
  int n_app, n_c2v, n_lay, n_et, n_post, exp_layers, exp_conv, exp_rescue, trace_layers;
  int i_app, i_c2v, i_lay, i_et, i_post, errors = 0, v_errors;
  string dir;
  int out_stall = 20;
  int sum_layers = 0, sum_checks = 0, sum_failed = 0, sum_rescued = 0;
  logic [DATA_W-1:0] last_status;
  // cycle accounting: frame start -> decode start (load) -> output start -> frame done
  longint cyc = 0, t_start, t_dec, t_out, t_done;
  always @(posedge aclk) begin
    cyc++;
    if (frame_start) t_start = cyc;
    if (phase == 2'd2 && phase_q != 2'd2) t_dec = cyc;
    if (phase == 2'd3 && phase_q != 2'd3) t_out = cyc;
    phase_q <= phase;
    if (frame_done) t_done = cyc;
  end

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
      if (tr_app_we) begin
        if (i_app < n_app) begin
          if ({tr_app_addr, tr_app_data} !== ref_app[i_app])
            fail($sformatf("app write %0d: addr %0d (ref %0d) data differs", i_app, tr_app_addr,
                           ref_app[i_app][WAW-1 -: WA]));
        end
        i_app++;
      end
      if (tr_rec_we) begin
        if (i_c2v < n_c2v && tr_rec_data !== ref_c2v[i_c2v]) fail($sformatf("c2v record %0d differs", i_c2v));
        i_c2v++;
      end
      if (tr_layer_done) begin
        if (i_lay < n_lay && tr_layer_flag !== ref_lay[i_lay][0])
          fail($sformatf("layer flag %0d: %0d, ref %0d", i_lay, tr_layer_flag, ref_lay[i_lay][0]));
        i_lay++;
      end
      if (tr_check) begin
        if (i_et >= n_et) fail($sformatf("extra check pass after %0d layers", tr_check_after));
        else if ({tr_check_pass, tr_check_mask, tr_check_after} !== ref_et[i_et])
          fail($sformatf("check pass %0d after %0d layers differs", i_et, tr_check_after));
        i_et++;
      end
      if (tr_post) begin
        if (i_post >= n_post || {tr_post_addr, tr_post_bank} !== ref_post[i_post])
          fail($sformatf("post flip %0d differs", i_post));
        i_post++;
      end
    end
  end

  // ---------------------------------------------------------------- frame
  task automatic run_vector(input int v);
    string vd;
    int ob;
    logic [DATA_W-1:0] status;
    vd = $sformatf("%s/vec%03d", dir, v);
    n_app        = expect_param({vd, "/expect.svh"}, "VEC_APP_WRITES");
    n_c2v        = expect_param({vd, "/expect.svh"}, "VEC_C2V_WRITES");
    n_et         = expect_param({vd, "/expect.svh"}, "VEC_ET_CHECKS");
    n_post       = expect_param({vd, "/expect.svh"}, "VEC_POST_FLIPS");
    exp_layers   = expect_param({vd, "/expect.svh"}, "VEC_LAYERS");
    trace_layers = expect_param({vd, "/expect.svh"}, "VEC_TRACE_LAYERS");
    exp_conv     = expect_param({vd, "/expect.svh"}, "VEC_CONVERGED");
    exp_rescue   = expect_param({vd, "/expect.svh"}, "VEC_CHAIN_FIX");
    n_lay        = trace_layers;
    if (n_app > 0) $readmemh({vd, "/app_wr.mem"}, ref_app, 0, n_app - 1);
    if (n_c2v > 0) $readmemh({vd, "/c2v_wr.mem"}, ref_c2v, 0, n_c2v - 1);
    if (n_lay > 0) $readmemh({vd, "/layer.mem"}, ref_lay, 0, n_lay - 1);
    if (n_et > 0)  $readmemh({vd, "/et_check.mem"}, ref_et, 0, n_et - 1);
    if (n_post > 0) $readmemh({vd, "/post.mem"}, ref_post, 0, n_post - 1);
    $readmemh({vd, "/read.mem"}, rd_pat);
    $readmemh({vd, "/hard.mem"}, hard_b);
    i_app = 0; i_c2v = 0; i_lay = 0; i_et = 0; i_post = 0; v_errors = 0;

    fork
      begin  // producer: patterns packed READ_BITS each, LSB first
        logic [DATA_W-1:0] w;
        int bit_pos;
        for (int b = 0; b < IN_BEATS; b++) begin
          for (int i = 0; i < DATA_W; i++) begin
            bit_pos = b * DATA_W + i;
            w[i] = rd_pat[bit_pos / RB][bit_pos % RB];
          end
          @(negedge aclk);
          s_tdata  = w;
          s_tlast  = (b == IN_BEATS - 1);
          s_tvalid = 1;
          #1;
          while (!s_tready) begin
            @(negedge aclk);
            #1;
          end
          @(posedge aclk);
        end
        @(negedge aclk);
        s_tvalid = 0;
        s_tlast  = 0;
      end
      begin  // consumer: info bytes then the status beat
        ob = 0;
        forever begin
          @(negedge aclk);
          m_tready = ($urandom_range(99) >= out_stall);
          #1;
          if (m_tvalid && m_tready) begin
            if (ob < OUT_BEATS) begin
              for (int i = 0; i < DATA_W / 8; i++)
                if (m_tdata[8*i +: 8] !== hard_b[ob * (DATA_W / 8) + i]) begin
                  fail($sformatf("output beat %0d byte %0d: %02x, ref %02x", ob, i, m_tdata[8*i +: 8],
                                 hard_b[ob * (DATA_W / 8) + i]));
                  break;
                end
              if (m_tlast) fail("tlast before the status beat");
            end else begin
              status = m_tdata;
              if (!m_tlast) fail("no tlast on the status beat");
            end
            ob++;
            if (ob == OUT_BEATS + 1) break;
          end
        end
      end
    join
    @(negedge aclk);
    m_tready = 0;

    sum_layers += exp_layers;
    sum_checks += n_et;
    sum_failed += int'(exp_conv == 0);
    sum_rescued += exp_rescue;
    last_status = status;
    if (int'(status[15:0]) != exp_layers) fail($sformatf("layers %0d, ref %0d", status[15:0], exp_layers));
    if (int'(status[16]) != exp_conv)     fail($sformatf("converged %0d, ref %0d", status[16], exp_conv));
    if (int'(status[17]) != exp_rescue)   fail($sformatf("rescued %0d, ref %0d", status[17], exp_rescue));
    if (i_app != n_app && trace_layers == exp_layers) fail($sformatf("%0d APP writes, ref %0d", i_app, n_app));
    if (i_c2v != n_c2v && trace_layers == exp_layers) fail($sformatf("%0d c2v records, ref %0d", i_c2v, n_c2v));
    if (i_et != n_et)     fail($sformatf("%0d check passes, ref %0d", i_et, n_et));
    if (i_post != n_post) fail($sformatf("%0d post flips, ref %0d", i_post, n_post));
    $display("vec%03d: %0d layers, converged %0d, rescued %0d, %0d APP writes, %0d check passes, %0d post flips: %s",
             v, status[15:0], status[16], status[17], i_app, i_et, i_post, v_errors == 0 ? "PASS" : "FAIL");
    $display("        cycles: load %0d, decode %0d (%0d per iteration), output %0d",
             t_dec - t_start, t_out - t_dec, (t_out - t_dec) * MB / ((status[15:0] == 0) ? 64'd1 : 64'(status[15:0])),
             t_done - t_out);
  endtask

  initial begin
    int first = 0, count = NV;
    if (!$value$plusargs("dir=%s", dir)) $fatal(1, "missing +dir=");
    void'($value$plusargs("out_stall=%d", out_stall));
    void'($value$plusargs("first=%d", first));
    void'($value$plusargs("count=%d", count));
    for (int p = 0; p < 8; p++) lut_m[p] = '0;
    $readmemh({dir, "/lut.mem"}, lut_m, 0, (1 << RB) - 1);
    cfg_lut = '0;
    for (int p = 0; p < (1 << RB); p++) cfg_lut[CH_W*p +: CH_W] = lut_m[p];
    $display("dec_tb: NH=%0d DATA_W=%0d, %0d-bit read, max %0d iterations, vectors %0d..%0d of %0d",
             NH, DATA_W, RB, vectors_pkg::MAX_ITER, first, first + count - 1, NV);
    repeat (5) @(posedge aclk);
    rst_n = 1;
    if (USE_TOP) begin
      logic [31:0] d;
      apb_read(12'h000, d);
      if (d != 32'h5144_4543) begin $display("  FAIL ID %08x", d); errors++; end
      apb_write(12'h030, {16'd0, 8'(vectors_pkg::MAX_ITER), 8'(vectors_pkg::MAX_ITER)});
      apb_write(12'h034, 32'(vectors_pkg::ET_CHECK_MAX));
      if (RB == 3) begin
        apb_write(12'h044, {8'($signed(lut_m[3])), 8'($signed(lut_m[2])), 8'($signed(lut_m[1])), 8'($signed(lut_m[0]))});
        apb_write(12'h048, {8'($signed(lut_m[7])), 8'($signed(lut_m[6])), 8'($signed(lut_m[5])), 8'($signed(lut_m[4]))});
      end else begin
        apb_write(12'h040, {16'd0, 8'($signed(lut_m[1])), 8'($signed(lut_m[0]))});
      end
      apb_write(12'h008, {25'd0, vectors_pkg::CHAIN_FIX, vectors_pkg::EARLY_TERM, RB == 3, 4'b0001});
      apb_write(12'h024, 32'h800);   // IRQ on FRAME_DONE
    end
    for (int v = first; v < first + count && v < NV; v++) run_vector(v);
    if (USE_TOP) begin
      logic [31:0] d;
      int nf;
      nf = (first + count > NV) ? NV - first : count;
      repeat (20) @(posedge aclk);
      apb_read(12'h010, d); if (d != nf) begin $display("  FAIL FRAMES %0d, want %0d", d, nf); errors++; end
      apb_read(12'h050, d); if (d != {last_status[31:24], 6'd0, last_status[17:16], last_status[15:0]}) begin
        $display("  FAIL LAST_RESULT %08x", d); errors++; end
      apb_read(12'h054, d); if (d != sum_failed) begin $display("  FAIL FRAMES_FAILED %0d", d); errors++; end
      apb_read(12'h058, d); if (d != sum_rescued) begin $display("  FAIL FRAMES_RESCUED %0d", d); errors++; end
      apb_read(12'h00C, d); if (d[11] != 1'b1 || irq != 1'b1) begin $display("  FAIL STATUS.FRAME_DONE / irq"); errors++; end
      apb_read(12'h100, d); if (d != nf * IN_BEATS) begin $display("  FAIL DBG_IN_BEATS %0d", d); errors++; end
      apb_read(12'h114, d); if (d != nf * (OUT_BEATS + 1)) begin $display("  FAIL DBG_OUT_BEATS %0d", d); errors++; end
      apb_read(12'h138, d); if (d != sum_layers) begin $display("  FAIL DBG_LAYERS %0d, want %0d", d, sum_layers); errors++; end
      apb_read(12'h13C, d); if (d != sum_checks) begin $display("  FAIL DBG_CHECK_PASSES %0d", d); errors++; end
      begin
        logic [31:0] h0, h1, h2, h3, ld, dc, oc, lf;
        apb_read(12'h144, h0); apb_read(12'h148, h1); apb_read(12'h14C, h2); apb_read(12'h150, h3);
        if (h0 + h1 + h2 + h3 != nf) begin $display("  FAIL iteration histogram sum"); errors++; end
        apb_read(12'h128, ld); apb_read(12'h12C, dc); apb_read(12'h130, oc); apb_read(12'h134, lf);
        $display("  registers ok; cycles: load %0d, decode %0d, output %0d, last frame %0d; iterations <=2/3-5/6-10/>10: %0d/%0d/%0d/%0d",
                 ld, dc, oc, lf, h0, h1, h2, h3);
      end
    end
    if (errors == 0) $display("PASS");
    else $fatal(1, "FAILED with %0d errors", errors);
    $finish;
  end
endmodule
