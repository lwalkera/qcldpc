// Clocked testbench for qcldpc_enc_top (Verilator --binary --timing).
//
// Drives NUM_VECTORS frames of a `qcldpc vectors` set back to back, plus one
// extra frame (vector 0's data) with tlast on the wrong beat, with random
// input gaps and random output backpressure. Every output beat is checked
// against info.mem + parity.mem. Registers are checked over APB: ID/config,
// frame count, exact debug-counter values, STATUS error bits (W1C), IRQ,
// CTRL.ENABLE and CTRL.DBG_CLEAR.
//
// Plusargs: +dir=<vector set> +seed=N +in_gap=PCT +out_stall=PCT
// Build/run: tb/run_enc.sh
module enc_tb;
  import qc_code_pkg::*;

  parameter int DATA_W     = 64;
  parameter int FIFO_DEPTH = 32;
  parameter bit DEBUG      = 1'b1;
  parameter string ROM_FILE = "enc_columns.mem";

  localparam int NV         = vectors_pkg::NUM_VECTORS;
  localparam int NBYTE      = DATA_W / 8;
  localparam int INFO_BYTES = INFO_BITS / 8;
  localparam int PAR_BYTES  = MB * Z / 8;
  localparam int INFO_BEATS = INFO_BITS / DATA_W;
  localparam int PAR_BEATS  = MB * Z / DATA_W;
  localparam int CW_BEATS   = INFO_BEATS + PAR_BEATS;
  localparam int NF         = NV + 1;   // + the tlast-error frame

  logic aclk = 0, aresetn = 0;
  always #2.5 aclk = ~aclk;   // 200 MHz

  logic [DATA_W-1:0] s_tdata, m_tdata;
  logic s_tvalid = 0, s_tready, s_tlast = 0, m_tvalid, m_tready = 0, m_tlast;
  logic psel = 0, penable = 0, pwrite = 0, pready, pslverr, irq;
  logic [11:0] paddr = '0;
  logic [31:0] pwdata = '0, prdata;

  qcldpc_enc_top #(.DATA_W(DATA_W), .FIFO_DEPTH(FIFO_DEPTH), .DEBUG(DEBUG), .ROM_FILE(ROM_FILE)) dut (
    .aclk, .aresetn,
    .s_axi_st_tdata(s_tdata), .s_axi_st_tvalid(s_tvalid), .s_axi_st_tready(s_tready), .s_axi_st_tlast(s_tlast),
    .m_axi_st_tdata(m_tdata), .m_axi_st_tvalid(m_tvalid), .m_axi_st_tready(m_tready), .m_axi_st_tlast(m_tlast),
    .psel, .penable, .pwrite, .paddr, .pwdata, .prdata, .pready, .pslverr, .irq
  );

  // ---------------------------------------------------------------- vectors
  logic [7:0] info_b [NV][INFO_BYTES];
  logic [7:0] par_b  [NV][PAR_BYTES];
  logic [7:0] tmp_i [INFO_BYTES];
  logic [7:0] tmp_p [PAR_BYTES];
  string dir;
  int seed = 1, in_gap = 30, out_stall = 30;
  int errors = 0;

  function automatic logic [DATA_W-1:0] exp_beat(int f, int b);
    int v = (f < NV) ? f : 0;
    logic [DATA_W-1:0] d;
    for (int i = 0; i < NBYTE; i++)
      d[8*i +: 8] = (b < INFO_BEATS) ? info_b[v][b * NBYTE + i] : par_b[v][(b - INFO_BEATS) * NBYTE + i];
    return d;
  endfunction

  // ---------------------------------------------------------------- APB
  task automatic apb_write(input logic [11:0] a, input logic [31:0] d);
    @(posedge aclk);
    psel <= 1; pwrite <= 1; paddr <= a; pwdata <= d; penable <= 0;
    @(posedge aclk);
    penable <= 1;
    @(posedge aclk);
    while (!pready) @(posedge aclk);
    psel <= 0; penable <= 0; pwrite <= 0;
  endtask
  task automatic apb_read(input logic [11:0] a, output logic [31:0] d);
    @(posedge aclk);
    psel <= 1; pwrite <= 0; paddr <= a; penable <= 0;
    @(posedge aclk);
    penable <= 1;
    @(posedge aclk);
    while (!pready) @(posedge aclk);
    d = prdata;
    psel <= 0; penable <= 0;
  endtask
  task automatic check(input string what, input logic [31:0] got, input logic [31:0] want);
    if (got !== want) begin
      $display("FAIL %s: got 0x%08x (%0d), want 0x%08x (%0d)", what, got, got, want, want);
      errors++;
    end else begin
      $display("  ok %-28s %0d", what, got);
    end
  endtask

  // ---------------------------------------------------------------- producer
  // Streams are driven at the falling edge and sampled 1 ns later, when every
  // signal is stable until the rising edge where the handshake happens.
  task automatic send_frame(input int f);
    int v = (f < NV) ? f : 0;
    for (int b = 0; b < INFO_BEATS; b++) begin
      while ($urandom_range(99) < in_gap) begin
        @(negedge aclk);
        s_tvalid = 0;
      end
      @(negedge aclk);
      for (int i = 0; i < NBYTE; i++) s_tdata[8*i +: 8] = info_b[v][b * NBYTE + i];
      // frame NV: tlast on beat 10 instead of the last beat
      s_tlast  = (f < NV) ? (b == INFO_BEATS - 1) : (b == 10);
      s_tvalid = 1;
      #1;
      while (!s_tready) begin
        @(negedge aclk);
        #1;
      end
      @(posedge aclk);   // accepted here
    end
    @(negedge aclk);
    s_tvalid = 0;
    s_tlast  = 0;
  endtask

  // ---------------------------------------------------------------- consumer
  int rx_frames = 0;
  initial begin
    int beat = 0;
    forever begin
      @(negedge aclk);
      m_tready = ($urandom_range(99) >= out_stall);
      #1;
      if (m_tvalid && m_tready) begin   // accepted at the next rising edge
        if (rx_frames < NF) begin
          if (m_tdata !== exp_beat(rx_frames, beat)) begin
            if (errors < 10)
              $display("FAIL frame %0d beat %0d (%s): got %h want %h", rx_frames, beat,
                       beat < INFO_BEATS ? "info" : "parity", m_tdata, exp_beat(rx_frames, beat));
            errors++;
          end
          if (m_tlast !== (beat == CW_BEATS - 1)) begin
            $display("FAIL frame %0d beat %0d: tlast=%0d", rx_frames, beat, m_tlast);
            errors++;
          end
        end
        if (beat == CW_BEATS - 1) begin
          beat = 0;
          rx_frames++;
        end else begin
          beat++;
        end
      end
    end
  end

  // ---------------------------------------------------------------- watchdog
  initial begin
    repeat (4_000_000) @(posedge aclk);
    $fatal(1, "timeout: %0d of %0d frames received", rx_frames, NF);
  end

  // ---------------------------------------------------------------- main
  initial begin
    logic [31:0] d;
    if (!$value$plusargs("dir=%s", dir)) $fatal(1, "missing +dir=");
    void'($value$plusargs("seed=%d", seed));
    void'($value$plusargs("in_gap=%d", in_gap));
    void'($value$plusargs("out_stall=%d", out_stall));
    void'($urandom(seed));
    for (int v = 0; v < NV; v++) begin
      $readmemh($sformatf("%s/vec%03d/info.mem", dir, v), tmp_i);
      $readmemh($sformatf("%s/vec%03d/parity.mem", dir, v), tmp_p);
      for (int i = 0; i < INFO_BYTES; i++) info_b[v][i] = tmp_i[i];
      for (int i = 0; i < PAR_BYTES; i++)  par_b[v][i]  = tmp_p[i];
    end
    $display("enc_tb: DATA_W=%0d FIFO_DEPTH=%0d DEBUG=%0d, %0d frames + 1 tlast-error frame, in_gap %0d%%, out_stall %0d%%",
             DATA_W, FIFO_DEPTH, DEBUG, NV, in_gap, out_stall);

    repeat (5) @(posedge aclk);
    aresetn <= 1;
    repeat (2) @(posedge aclk);

    apb_read(12'h000, d); check("ID", d, 32'h5145_4E43);
    apb_read(12'h014, d); check("CFG0 {DATA_W, Z}", d, {16'(DATA_W), 16'(Z)});
    apb_read(12'h018, d); check("CFG1 {MB, KB}", d, {16'(MB), 16'(KB)});
    apb_read(12'h020, d); check("CAPS {FIFO_DEPTH, DEBUG}", d, {16'(FIFO_DEPTH), 15'd0, DEBUG});
    apb_write(12'h024, 32'h300);   // IRQ_EN: both tlast errors

    // ENABLE: with input held off by CTRL, the core must not accept anything
    apb_write(12'h008, 32'h0);
    @(negedge aclk);
    s_tvalid = 1;
    s_tdata  = '0;
    repeat (20) begin
      @(negedge aclk);
      #1;
      if (s_tready) begin
        $display("FAIL s_tready high while CTRL.ENABLE = 0");
        errors++;
      end
    end
    s_tvalid = 0;
    apb_write(12'h008, 32'h1);

    // all frames back to back
    for (int f = 0; f < NF; f++) send_frame(f);
    while (rx_frames < NF) @(posedge aclk);
    repeat (10) @(posedge aclk);

    apb_read(12'h010, d); check("FRAMES", d, NF);
    apb_read(12'h00C, d); check("STATUS (both tlast errors)", d, 32'h300);
    check("irq", {31'd0, irq}, 1);
    apb_write(12'h00C, 32'h300);
    apb_read(12'h00C, d); check("STATUS after W1C", d, 32'h0);
    check("irq after W1C", {31'd0, irq}, 0);
    if (DEBUG) begin
      apb_read(12'h100, d); check("DBG_IN_BEATS", d, NF * INFO_BEATS);
      apb_read(12'h10C, d); check("DBG_OUT_BEATS", d, NF * CW_BEATS);
      apb_read(12'h114, d); check("DBG_FIFO_LEVEL (idle)", d, 0);
      apb_read(12'h118, d);
      if (d == 0 || d > FIFO_DEPTH) begin $display("FAIL DBG_FIFO_MAX %0d", d); errors++; end
      else $display("  ok %-28s %0d", "DBG_FIFO_MAX", d);
      apb_read(12'h120, d);
      if (d < CW_BEATS) begin $display("FAIL DBG_LAST_FRAME_CYCLES %0d", d); errors++; end
      else $display("  ok %-28s %0d", "DBG_LAST_FRAME_CYCLES", d);
      apb_read(12'h104, d); $display("     DBG_IN_STALL %0d, ", d);
      apb_read(12'h108, d); $display("     DBG_ENGINE_STALL %0d", d);
      apb_read(12'h110, d); $display("     DBG_OUT_BACKPRESSURE %0d", d);
      apb_read(12'h11C, d); $display("     DBG_FIFO_FULL %0d", d);
      apb_write(12'h008, 32'h5);     // ENABLE + DBG_CLEAR
      apb_read(12'h100, d); check("DBG_IN_BEATS after clear", d, 0);
      apb_read(12'h118, d); check("DBG_FIFO_MAX after clear", d, 0);
    end else begin
      apb_read(12'h100, d); check("DBG_IN_BEATS (DEBUG=0)", d, 0);
    end

    if (errors == 0) $display("PASS (%0d frames, %0d beats each)", NF, CW_BEATS);
    else $display("FAILED with %0d errors", errors);
    if (errors != 0) $fatal(1, "enc_tb failed");
    $finish;
  end
endmodule
