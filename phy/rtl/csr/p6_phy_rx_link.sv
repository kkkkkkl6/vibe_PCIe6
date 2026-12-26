// The way of the settings and commands of one Lane from the register clock to the receiver clock, and of the status back
// (docs/design/phy_csr.md §3). It does not look into settings and status.
//   cmd_i    pulses: [0] load, [1] eye_start, [2] any write. Each one flips a bit that goes over in one snapshot with the
//            settings of that moment. The receiver side makes a pulse from the change and sends the bit back
//   open_o   the command has not arrived, or the answer is not back yet
//   After a reset of the receiver alone (rate change) the first snapshot taken after it gives one load. Nothing from
//   before the reset is used: until then set_o is 0. A command that has not arrived before that reset is given again.
module p6_phy_rx_link #(
    parameter int unsigned SET_W = 8,
    parameter int unsigned STS_W = 8
) (
    input  logic             clk,           // register clock
    input  logic             rst_n,
    input  logic [2:0]       cmd_i,
    output logic [2:0]       open_o,
    input  logic [SET_W-1:0] set_i,
    output logic [STS_W-1:0] sts_o,

    input  logic             rx_clk,        // RX DSP clock
    input  logic             rx_rst_n,
    output logic [SET_W-1:0] set_o,
    output logic             load_o,        // pulses, together with set_o
    output logic             eye_start_o,
    input  logic [STS_W-1:0] sts_i
);

  logic [2:0] flip, echo, flip_rx;
  logic up;                                 // 0 from a reset of the receiver to its first snapshot
  logic set_new;

  p6_phy_cmd #(
      .N(3)
  ) u_cmd (
      .clk   (clk),
      .rst_n (rst_n),
      .cmd_i (cmd_i),
      .echo_i(echo),
      .down_i(!up),
      .flip_o(flip),
      .open_o(open_o)
  );

  p6_phy_snapshot #(
      .WIDTH     (3 + SET_W),
      .SKIP_FIRST(1'b1)
  ) u_to_rx (
      .src_clk  (clk),
      .src_rst_n(rst_n),
      .d_i      ({flip, set_i}),
      .dst_clk  (rx_clk),
      .dst_rst_n(rx_rst_n),
      .q_o      ({flip_rx, set_o}),
      .new_o    (set_new)
  );

  logic [2:0] seen_q;
  logic first_q;                            // no snapshot since the reset
  always_ff @(posedge rx_clk or negedge rx_rst_n) begin
    if (!rx_rst_n) begin
      seen_q  <= '0;
      first_q <= 1'b1;
    end else begin
      if (!first_q || set_new) seen_q <= flip_rx;
      if (set_new) first_q <= 1'b0;
    end
  end
  assign load_o      = first_q ? set_new : flip_rx[0] != seen_q[0];
  assign eye_start_o = !first_q && flip_rx[1] != seen_q[1];

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_snapshot #(
      .WIDTH(4 + STS_W)
  ) u_from_rx (
      .src_clk  (rx_clk),
      .src_rst_n(rx_rst_n),
      .d_i      ({!first_q, seen_q, sts_i}),
      .dst_clk  (clk),
      .dst_rst_n(rst_n),
      .q_o      ({up, echo, sts_o}),
      .new_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

endmodule
