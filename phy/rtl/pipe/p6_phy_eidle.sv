// Electrical Idle at the receiver, one Lane: filters the output of the squelch detector (PIPE 7.1 RxElecIdle).
//   sig_i is asynchronous: 1 = the detector sees a signal. RxElecIdle rises after HOLD PCLKs without a signal and falls
//   as soon as a signal is seen. In P2 there is no PCLK: raw_i = 1 passes the detector straight through.
module p6_phy_eidle #(
    parameter int unsigned HOLD = 4
) (
    input  logic clk,             // PCLK
    input  logic rst_n,
    input  logic sig_i,
    input  logic raw_i,
    output logic idle_o,          // RxElecIdle
    output logic idle_pclk_o      // the same, in PCLK
);

  logic sig;
  logic [$clog2(HOLD+1)-1:0] cnt_q;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_sync_2ff #(
      .WIDTH(1)
  ) u_sync (
      .clk   (clk),
      .rst_n (rst_n),
      .d_i   (sig_i),
      .q_o   (sig),
      .meta_o()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) cnt_q <= '1;
    else if (sig) cnt_q <= '0;
    else if (32'(cnt_q) < HOLD) cnt_q <= cnt_q + 1'b1;
  end

  assign idle_pclk_o = 32'(cnt_q) >= HOLD;
  assign idle_o = raw_i ? !sig_i : idle_pclk_o;

endmodule
