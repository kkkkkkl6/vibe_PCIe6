// Requests of the MAC to the firmware, one Lane, PCLK side (docs/design/phy_csr.md §4).
//   cal_req_o, train_req_o    1 from the request until the firmware says it is done
//   eval_seq_o, train_seq_o   number of the evaluation and of the training (modulo 4096). An answer counts only with the
//                             number of the one that is open: the answer to one that has ended is dropped
//   abort_i                   ends an open training, and the MAC still gets its train_done (PIPE 7.1 Table 6-5). A training
//                             that starts in the same clock is a new one and stays open
//   Commands come as bits that flip, with their values in the same snapshot; the bits go back as echo_o.
module p6_phy_events (
    input  logic       clk,             // PCLK
    input  logic       rst_n,
    input  logic       cal_go_i,        // pulses from p6_phy_ctrl and p6_phy_pipe_regs
    input  logic       train_start_i,
    input  logic       eval_start_i,
    input  logic       abort_i,
    input  logic [2:0] flip_i,          // {cal_done, train_done, fom}
    input  logic [7:0] fom_i,
    input  logic [11:0] fom_seq_i,
    input  logic [11:0] train_seq_i,
    output logic [2:0] echo_o,
    output logic       cal_req_o,
    output logic       train_req_o,
    output logic [11:0] eval_seq_o,
    output logic [11:0] train_seq_o,
    output logic       cal_done_o,      // pulses
    output logic       train_done_o,
    output logic       fom_valid_o,
    output logic [7:0] fom_o
);

  logic [2:0] cmd;
  assign cmd = flip_i ^ echo_o;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      echo_o      <= '0;
      cal_req_o   <= 1'b0;
      train_req_o <= 1'b0;
      eval_seq_o  <= '0;
      train_seq_o <= '0;
    end else begin
      echo_o <= flip_i;
      if (cal_go_i) cal_req_o <= 1'b1;
      else if (cmd[2]) cal_req_o <= 1'b0;
      if (train_start_i) train_req_o <= 1'b1;
      else if (train_done_o) train_req_o <= 1'b0;
      if (eval_start_i) eval_seq_o <= eval_seq_o + 12'd1;
      if (train_start_i) train_seq_o <= train_seq_o + 12'd1;
    end
  end

  assign cal_done_o   = cmd[2] && cal_req_o;
  assign train_done_o = train_req_o && (abort_i || (cmd[1] && train_seq_i == train_seq_o));
  assign fom_valid_o  = cmd[0] && fom_seq_i == eval_seq_o && !eval_start_i;
  assign fom_o        = fom_i;

endmodule
