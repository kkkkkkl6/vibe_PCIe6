// Reset synchronizer: asserts asynchronously, deasserts synchronously to clk.
module p6_rst_sync (
    input  logic clk,
    input  logic rst_n_i,  // asynchronous reset in
    output logic rst_n_o   // reset for logic in clk's domain
);

  // q[1] is the reset of other flops (async) and also flopped here (sync): that is what a reset
  // synchronizer is.
  /* verilator lint_off SYNCASYNCNET */
  logic [1:0] q;
  /* verilator lint_on SYNCASYNCNET */

  always_ff @(posedge clk or negedge rst_n_i) begin
    if (!rst_n_i) q <= 2'b00;
    else q <= {q[0], 1'b1};
  end

  assign rst_n_o = q[1];

endmodule
