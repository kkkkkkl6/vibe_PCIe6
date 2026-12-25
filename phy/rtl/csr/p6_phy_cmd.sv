// Commands on their way to another clock, register side (see p6_phy_snapshot and p6_phy_lane_csr).
//   A command (pulse) flips its bit; the other side makes a pulse from the change and sends the bit back (echo_i). A
//   command given before that waits (more of the same kind then become one). open_o: not arrived, or the echo is not
//   back yet.
module p6_phy_cmd #(
    parameter int unsigned N = 1
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic [N-1:0] cmd_i,
    input  logic [N-1:0] echo_i,
    output logic [N-1:0] flip_o,
    output logic [N-1:0] open_o
);

  logic [N-1:0] wait_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      flip_o <= '0;
      wait_q <= '0;
    end else begin
      for (int i = 0; i < int'(N); i++) begin
        if (flip_o[i] == echo_i[i]) begin
          flip_o[i] <= flip_o[i] ^ (cmd_i[i] | wait_q[i]);
          wait_q[i] <= 1'b0;
        end else begin
          wait_q[i] <= wait_q[i] | cmd_i[i];
        end
      end
    end
  end

  assign open_o = (flip_o ^ echo_i) | wait_q | cmd_i;

endmodule
