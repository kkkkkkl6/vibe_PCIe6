// Toolchain smoke test design (M0). Not part of the IP.
// A wrapping counter used to check that lint, simulation, formal and
// synthesis all run end to end.
module smoke_counter #(
    parameter int unsigned WIDTH = 8,
    parameter int unsigned MAX   = 199   // counts 0..MAX, then wraps to 0
) (
    input  logic             clk,
    input  logic             rst_n,
    input  logic             en,
    output logic [WIDTH-1:0] count,
    output logic             wrap
);

  logic [WIDTH-1:0] count_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      count_q <= '0;
    end else if (en) begin
      count_q <= (count_q == WIDTH'(MAX)) ? '0 : count_q + 1'b1;
    end
  end

  assign count = count_q;
  assign wrap  = en && (count_q == WIDTH'(MAX));

`ifdef FORMAL
  // Assumption: the design starts in reset (flops have no known value before that).
  initial assume (!rst_n);

  // The counter never goes past MAX (proven with k-induction).
  always_comb begin
    if (rst_n) assert (count_q <= WIDTH'(MAX));
  end
`endif

endmodule
