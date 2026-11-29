// Synchronous valid/ready FIFO, fall-through (out_data is the head entry
// whenever out_valid). Small depths map to distributed RAM.
//
// Debug (DEBUG = 1): current level, high-water mark, and the number of cycles
// the FIFO was full (its producer could not push). Cleared by dbg_clear. With
// DEBUG = 0 the debug outputs are constant 0 (level is always available).
module qcldpc_sync_fifo #(
  parameter int WIDTH = 64,
  parameter int DEPTH = 16,   // power of two, >= 2
  parameter bit DEBUG = 1'b1,
  localparam int AW = $clog2(DEPTH),
  localparam int LW = $clog2(DEPTH + 1)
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
    if (DEPTH < 2 || (DEPTH & (DEPTH - 1)) != 0) $fatal(1, "qcldpc_sync_fifo: DEPTH must be a power of two >= 2");
  end

  logic [WIDTH-1:0] mem [DEPTH];
  logic [AW-1:0]    wr_ptr, rd_ptr;
  logic [LW-1:0]    count;

  assign in_ready  = count != LW'(DEPTH);
  assign out_valid = count != '0;
  assign out_data  = mem[rd_ptr];
  assign level     = count;

  wire push = in_valid && in_ready;
  wire pop  = out_valid && out_ready;

  always_ff @(posedge clk) begin
    if (push) mem[wr_ptr] <= in_data;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      count  <= '0;
    end else begin
      if (push) wr_ptr <= wr_ptr + AW'(1);
      if (pop)  rd_ptr <= rd_ptr + AW'(1);
      case ({push, pop})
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
      else if (count > max_level) max_level <= count;
    end
    assign dbg_max_level = 32'(max_level);
  end else begin : g_nodbg
    assign dbg_max_level = '0;
  end
  qcldpc_dbg_cnt #(.ENABLE(DEBUG)) u_full_cycles (
    .clk, .rst_n, .clear(dbg_clear), .inc(!in_ready), .value(dbg_full_cycles)
  );
endmodule
