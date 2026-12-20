// Two-flop synchronizer for single-bit (or Gray-coded) signals crossing into clk's domain.
// Each bit is synchronized on its own: only use WIDTH > 1 for values where at most one bit
// changes at a time (Gray code) or bits that are independent.
module p6_sync_2ff #(
    parameter int unsigned WIDTH = 1,
    parameter logic [WIDTH-1:0] RESET_VALUE = '0
) (
    input  logic             clk,
    input  logic             rst_n,
    input  logic [WIDTH-1:0] d_i,
    output logic [WIDTH-1:0] q_o,
    output logic [WIDTH-1:0] meta_o  // first stage, for formal proofs and debug only
);

  logic [WIDTH-1:0] meta_q, sync_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      meta_q <= RESET_VALUE;
      sync_q <= RESET_VALUE;
    end else begin
      meta_q <= d_i;
      sync_q <= meta_q;
    end
  end

  assign q_o = sync_q;
  assign meta_o = meta_q;

endmodule
