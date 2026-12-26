// Commands on their way to another clock, register side (see p6_phy_snapshot and p6_phy_lane_csr).
//   A command (pulse) flips its bit; the other side makes a pulse from the change and sends the bit back (echo_i). A
//   command given before that waits (more of the same kind then become one). open_o: not arrived, or the echo is not
//   back yet.
//   down_i: the other side has been reset alone and has not taken a word since, so echo_i means nothing. A command that
//   was not confirmed before is given again afterwards; it may then arrive twice, never not at all.
module p6_phy_cmd #(
    parameter int unsigned N = 1
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic [N-1:0] cmd_i,
    input  logic [N-1:0] echo_i,
    input  logic         down_i,
    output logic [N-1:0] flip_o,
    output logic [N-1:0] open_o
);

  logic [N-1:0] wait_q, echo_q, echo;      // echo: the last one that counts
  assign echo = down_i ? echo_q : echo_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      flip_o <= '0;
      wait_q <= '0;
      echo_q <= '0;
    end else if (down_i) begin
      wait_q <= wait_q | cmd_i | (flip_o ^ echo);
    end else begin
      echo_q <= echo_i;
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

  assign open_o = (flip_o ^ echo) | wait_q | cmd_i;

endmodule
