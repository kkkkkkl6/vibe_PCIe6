// 8b/10b decoder for one Lane, NSYM symbols per clock (PCIe 6.0 §4.2.1.1, Appendix B).
// Symbol 0 is first in time and sits in the low bits. One clock of latency.
//   code_err_o: the 10-bit pattern is not a valid symbol for either disparity
//   disp_err_o: the pattern is valid, but only for the other running disparity
// After any symbol the running disparity follows the received sub-blocks, so the decoder resyncs
// on its own (for example on the first COM after electrical idle). rd_set_i forces a value.
module p6_dec_8b10b
  import p6_8b10b_pkg::*;
#(
    parameter int unsigned NSYM = 1
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               valid_i,
    input  logic [10*NSYM-1:0] code_i,
    input  logic               rd_set_i,    // load rd_val_i as the running disparity (before this clock's symbols)
    input  logic               rd_val_i,
    output logic               valid_o,
    output logic [ 8*NSYM-1:0] data_o,
    output logic [   NSYM-1:0] k_o,
    output logic [   NSYM-1:0] code_err_o,
    output logic [   NSYM-1:0] disp_err_o,
    output logic               rd_o
);

  logic [8*NSYM-1:0] data_d;
  logic [NSYM-1:0] k_d, code_err_d, disp_err_d;
  logic rd_q, rd_d;

  always_comb begin
    dec_t d;
    /* verilator lint_off UNUSEDSIGNAL */
    dec_t d_other;  // only used to tell a disparity error from a code error (.rd not needed)
    /* verilator lint_on UNUSEDSIGNAL */
    rd_d = rd_set_i ? rd_val_i : rd_q;
    for (int i = 0; i < int'(NSYM); i++) begin
      d = decode(code_i[10*i+:10], rd_d);
      d_other = decode(code_i[10*i+:10], !rd_d);
      data_d[8*i+:8] = d.valid ? d.data : d_other.data;
      k_d[i] = d.valid ? d.k : d_other.k;
      code_err_d[i] = !d.valid && !d_other.valid;
      disp_err_d[i] = !d.valid && d_other.valid;
      rd_d = d.rd;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_q       <= 1'b0;
      valid_o    <= 1'b0;
      data_o     <= '0;
      k_o        <= '0;
      code_err_o <= '0;
      disp_err_o <= '0;
    end else begin
      valid_o <= valid_i;
      if (rd_set_i && !valid_i) rd_q <= rd_val_i;
      if (valid_i) begin
        rd_q       <= rd_d;
        data_o     <= data_d;
        k_o        <= k_d;
        code_err_o <= code_err_d;
        disp_err_o <= disp_err_d;
      end
    end
  end

  assign rd_o = rd_q;

endmodule
