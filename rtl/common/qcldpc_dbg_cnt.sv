// Saturating 32-bit debug counter. With ENABLE = 0 it is a constant 0 and
// synthesises away, so debug counters cost nothing when DEBUG is off.
module qcldpc_dbg_cnt #(
  parameter bit ENABLE = 1'b1
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        clear,   // synchronous clear (CTRL.DBG_CLEAR)
  input  logic        inc,
  output logic [31:0] value
);
  if (ENABLE) begin : g_cnt
    always_ff @(posedge clk) begin
      if (!rst_n || clear)       value <= '0;
      else if (inc && ~&value)   value <= value + 32'd1;
    end
  end else begin : g_off
    assign value = '0;
    logic unused;
    assign unused = &{1'b0, clk, rst_n, clear, inc};
  end
endmodule
