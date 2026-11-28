// Replays one qcldpc test vector using only the dumped files (see FORMAT.txt):
//   * builds the initial APP image from read.mem + lut.mem,
//   * checks every APP write address in app_wr.mem against the exported
//     schedule (sched_nh<NH>.mem, group_start_nh<NH>.mem) and applies it,
//   * checks the final APP signs against hard.mem, and the info bit errors and
//     write count against expect.svh.
// This is a format/consistency check and a starting point for the decoder
// testbench, where app_wr.mem becomes the reference for the RTL write port.
//
// Compile with the packages from the vector directory, e.g. tb/run_vectors.sh.
// Run with +dir=<vector set directory> +vec=<index>.
module vec_replay_tb;
  localparam int Z     = vectors_pkg::Z;
  localparam int MB    = vectors_pkg::MB;
  localparam int KB    = vectors_pkg::KB;
  localparam int NH    = vectors_pkg::NH;
  localparam int G     = vectors_pkg::G;
  localparam int NB    = qc_code_pkg::NB;
  localparam int NFULL = NB * Z;
  localparam int N_TX  = vectors_pkg::N_TX;
  localparam int INFO_BITS = vectors_pkg::INFO_BITS;
  localparam int SHORT = KB * Z - INFO_BITS;
  localparam int NCIRC = qc_code_pkg::NUM_CIRC;
  localparam int WS    = qc_code_pkg::W_SCHED;
  localparam int WCOL  = qc_code_pkg::W_COL;
  localparam int WSH   = qc_code_pkg::W_SHIFT;
  localparam int WG    = G > 1 ? $clog2(G) : 1;
  localparam int RB    = vectors_pkg::READ_BITS;
  localparam int WCH   = vectors_pkg::W_CH;
  localparam int WAPP  = vectors_pkg::W_APP;
  localparam int WADDR = vectors_pkg::W_ADDR;
  localparam int WAW   = vectors_pkg::W_APP_WORD;
  localparam int MAXW  = vectors_pkg::MAX_ITER * NCIRC * G;  // max app_wr.mem lines
  localparam int WBANK = vectors_pkg::W_BANK;
  localparam int WPW   = vectors_pkg::W_POST_WORD;
  localparam int MAXP  = 4096;                                // max post.mem lines

  logic [WS-1:0]            sched  [NCIRC];
  logic [WG-1:0]            gstart [MB];
  logic [WCH-1:0]           lut    [1 << RB];
  logic [3:0]               rd     [N_TX];       // one hex digit per read pattern
  logic [WAW-1:0]           aw     [MAXW];
  logic [7:0]               hardm  [INFO_BITS / 8];
  logic [7:0]               infom  [INFO_BITS / 8];
  logic signed [WAPP-1:0]   app    [NFULL];
  logic [WPW-1:0]           pflip  [MAXP];
  int                       lfirst [MB + 1];     // first schedule entry of each layer

  string dir, vdir;
  int    vec;

  // Reads "localparam ... NAME = value;" from expect.svh.
  function automatic int expect_param(string path, string name);
    int fd, v;
    string line, key;
    fd = $fopen(path, "r");
    if (fd == 0) $fatal(1, "cannot open %s", path);
    while ($fgets(line, fd) > 0) begin
      for (int i = 0; i + name.len() <= line.len(); i++)
        if (line.substr(i, i + name.len() - 1) == name) begin
          for (int j = i; j < line.len(); j++)
            if (line[j] == "=") begin
              key = line.substr(j + 1, line.len() - 1);
              // 1'b0 / 1'b1 or a decimal number
              if ($sscanf(key, " 1'b%d", v) == 1 || $sscanf(key, " %d", v) == 1) begin
                $fclose(fd);
                return v;
              end
            end
        end
    end
    $fclose(fd);
    $fatal(1, "%s not found in %s", name, path);
    return -1;
  endfunction

  initial begin
    int layers, n_writes, exp_errors, converged, n_post;
    int li, errors, bad_addr, bad_hard;
    if (!$value$plusargs("dir=%s", dir)) $fatal(1, "missing +dir=");
    if (!$value$plusargs("vec=%d", vec)) vec = 0;
    vdir = $sformatf("%s/vec%03d", dir, vec);

    $readmemh($sformatf("%s/sched_nh%0d.mem", dir, NH), sched);
    $readmemh($sformatf("%s/group_start_nh%0d.mem", dir, NH), gstart);
    $readmemh($sformatf("%s/lut.mem", dir), lut);
    $readmemh($sformatf("%s/read.mem", vdir), rd);
    $readmemh($sformatf("%s/hard.mem", vdir), hardm);
    $readmemh($sformatf("%s/info.mem", vdir), infom);
    layers     = expect_param({vdir, "/expect.svh"}, "VEC_LAYERS");
    n_writes   = expect_param({vdir, "/expect.svh"}, "VEC_APP_WRITES");
    exp_errors = expect_param({vdir, "/expect.svh"}, "VEC_INFO_BIT_ERRORS");
    converged  = expect_param({vdir, "/expect.svh"}, "VEC_CONVERGED");
    n_post     = expect_param({vdir, "/expect.svh"}, "VEC_POST_FLIPS");
    if (n_post > MAXP) $fatal(1, "post.mem has %0d lines, more than MAXP=%0d", n_post, MAXP);
    if (n_post > 0) $readmemh($sformatf("%s/post.mem", vdir), pflip, 0, n_post - 1);
    if (n_writes > MAXW) $fatal(1, "app_wr.mem has %0d lines, more than MAXW=%0d", n_writes, MAXW);
    $readmemh($sformatf("%s/app_wr.mem", vdir), aw, 0, n_writes - 1);

    // Layer boundaries from the last_in_layer bit of the schedule ROM.
    begin
      int l = 0;
      lfirst[0] = 0;
      for (int e = 0; e < NCIRC; e++)
        if (sched[e][WS-1]) begin
          l++;
          lfirst[l] = e + 1;
        end
      if (l != MB) $fatal(1, "schedule has %0d layers, expected %0d", l, MB);
    end

    // Initial APP image: LUT[read] for transmitted bits, +APP_MAX for shortened.
    for (int p = 0; p < NFULL; p++) begin
      int t;
      t = p < INFO_BITS ? p : (p < KB * Z ? -1 : p - SHORT);
      if (t < 0) app[p] = WAPP'(vectors_pkg::APP_MAX);
      else       app[p] = WAPP'($signed(lut[rd[t][RB-1:0]]));
    end

    // Replay the APP write stream in schedule order.
    li = 0;
    bad_addr = 0;
    for (int n = 0; n < layers; n++) begin
      int l;
      l = n % MB;
      for (int k = 0; k < G; k++) begin
        int g;
        g = (int'(gstart[l]) + k) % G;
        for (int e = lfirst[l]; e < lfirst[l + 1]; e++) begin
          int col, sh, a, addr;
          col  = int'(sched[e][WSH +: WCOL]);
          sh   = int'(sched[e][0 +: WSH]);
          a    = (g + sh) % G;
          addr = int'(aw[li][NH * WAPP +: WADDR]);
          if (addr != col * G + a) begin
            if (bad_addr < 5)
              $display("addr mismatch: write %0d (layer %0d slot %0d pos %0d): got %0d, schedule says %0d",
                       li, l, k, e - lfirst[l], addr, col * G + a);
            bad_addr++;
          end
          for (int b = 0; b < NH; b++) app[col * Z + b * G + a] = aw[li][b * WAPP +: WAPP];
          li++;
        end
      end
    end

    // Parity-chain post-processing: flip the listed APP signs.
    for (int i = 0; i < n_post; i++) begin
      int b, addr, p;
      b    = int'(pflip[i][0 +: WBANK]);
      addr = int'(pflip[i][WBANK +: WADDR]);
      p    = (addr / G) * Z + b * G + addr % G;
      app[p] = app[p] == 0 ? -1 : -app[p];
    end

    // Final hard decisions vs hard.mem, and info bit errors vs expect.svh.
    bad_hard = 0;
    errors = 0;
    for (int i = 0; i < INFO_BITS; i++) begin
      logic h;
      h = hardm[i / 8][i % 8];
      if (h != (app[i] < 0)) bad_hard++;
      if (h != infom[i / 8][i % 8]) errors++;
    end

    $display("vec%03d: %0d layers, %0d APP writes replayed, converged=%0d, info bit errors %0d",
             vec, layers, li, converged, errors);
    if (li != n_writes) $fatal(1, "replayed %0d writes, expect.svh says %0d", li, n_writes);
    if (bad_addr != 0) $fatal(1, "%0d write addresses differ from the schedule", bad_addr);
    if (bad_hard != 0) $fatal(1, "%0d replayed hard decisions differ from hard.mem", bad_hard);
    if (errors != exp_errors) $fatal(1, "info bit errors %0d, expect.svh says %0d", errors, exp_errors);
    if (converged != 0 && errors != 0) $fatal(1, "converged but %0d info bit errors", errors);
    $display("PASS");
    $finish;
  end
endmodule
