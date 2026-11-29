// Synchronous valid/ready FIFO, fall-through (out_data is the head entry
// whenever out_valid).
//
// Two storage styles:
//  * SYNC_READ = 0: asynchronous read, for small depths in distributed RAM.
//    Holds DEPTH entries.
//  * SYNC_READ = 1 (default above 64 entries): the RAM is read through a
//    registered port with a read enable, which maps to block RAM (the head
//    entry sits in the RAM's output register). Holds DEPTH + 1 entries; a
//    write is visible at the output two clocks later. Full throughput.
// DEPTH need not be a power of two, so a buffer can be sized to exactly one
// page.
//
// Debug (DEBUG = 1): current level, high-water mark, and the number of cycles
// the FIFO was full (its producer could not push). Cleared by dbg_clear. With
// DEBUG = 0 the debug outputs are constant 0 (level is always available).
module qcldpc_sync_fifo #(
  parameter int WIDTH     = 64,
  parameter int DEPTH     = 16,   // >= 2
  parameter bit SYNC_READ = (DEPTH > 64),
  parameter bit DEBUG     = 1'b1,
  localparam int AW = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int LW = $clog2(DEPTH + 2)
) (
  input  logic             clk,
  input  logic             rst_n,
  // write side
  input  logic             in_valid,
  output logic             in_ready,
  input  logic [WIDTH-1:0] in_data,
  // read side
  output logic             out_valid,
  input  logic             out_ready,
  output logic [WIDTH-1:0] out_data,
  // status / debug
  output logic [LW-1:0]    level,
  input  logic             dbg_clear,
  output logic [31:0]      dbg_max_level,
  output logic [31:0]      dbg_full_cycles
);
  initial begin
    if (DEPTH < 2) $fatal(1, "qcldpc_sync_fifo: DEPTH must be >= 2");
  end

  logic [WIDTH-1:0] mem [DEPTH];
  logic [AW-1:0]    wr_ptr, rd_ptr;
  logic [LW-1:0]    count;              // entries in mem

  function automatic logic [AW-1:0] inc(input logic [AW-1:0] p);
    return (p == AW'(DEPTH - 1)) ? '0 : p + AW'(1);
  endfunction

  assign in_ready = count != LW'(DEPTH);
  wire   push     = in_valid && in_ready;

  always_ff @(posedge clk) begin
    if (push) mem[wr_ptr] <= in_data;
  end

  logic rd;                             // an entry leaves mem this cycle
  if (SYNC_READ) begin : g_sync
    logic             head_v;
    logic [WIDTH-1:0] head;             // the RAM's output register
    assign rd        = (count != '0) && (!head_v || out_ready);
    assign out_valid = head_v;
    assign out_data  = head;
    assign level     = count + LW'(head_v);
    always_ff @(posedge clk) begin
      if (rd) head <= mem[rd_ptr];
    end
    always_ff @(posedge clk) begin
      if (!rst_n)          head_v <= 1'b0;
      else if (rd)         head_v <= 1'b1;
      else if (out_ready)  head_v <= 1'b0;
    end
  end else begin : g_async
    assign out_valid = count != '0;
    assign out_data  = mem[rd_ptr];
    assign level     = count;
    assign rd        = out_valid && out_ready;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      count  <= '0;
    end else begin
      if (push) wr_ptr <= inc(wr_ptr);
      if (rd)   rd_ptr <= inc(rd_ptr);
      case ({push, rd})
        2'b10:   count <= count + LW'(1);
        2'b01:   count <= count - LW'(1);
        default: ;
      endcase
    end
  end

  // ---- debug ----
  if (DEBUG) begin : g_dbg
    logic [LW-1:0] max_level;
    always_ff @(posedge clk) begin
      if (!rst_n || dbg_clear) max_level <= '0;
      else if (level > max_level) max_level <= level;
    end
    assign dbg_max_level = 32'(max_level);
  end else begin : g_nodbg
    assign dbg_max_level = '0;
  end
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_full_cycles (
    .clk, .rst_n, .clear(dbg_clear), .inc(!in_ready), .value(dbg_full_cycles)
  );
endmodule
