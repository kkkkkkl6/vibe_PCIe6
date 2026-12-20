// 8b/10b encoder for one Lane, NSYM symbols per clock (2.5 / 5.0 GT/s, PCIe 6.0 §4.2.1.1).
// Symbol 0 is first in time and sits in the low bits of the buses. One clock of latency.
// The running disparity is chained through the NSYM symbols and kept between clocks.
module p6_enc_8b10b
  import p6_8b10b_pkg::*;
#(
    parameter int unsigned NSYM = 1
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               valid_i,
    input  logic [ 8*NSYM-1:0] data_i,
    input  logic [   NSYM-1:0] k_i,      // 1 = special symbol (Kx.y)
    output logic               valid_o,
    output logic [10*NSYM-1:0] code_o,   // code[10*i] = bit 'a' of symbol i (sent first)
    output logic               rd_o      // running disparity after the last symbol (1 = RD+)
);

  logic [10*NSYM-1:0] code_d;
  logic rd_q, rd_d;

  always_comb begin
    enc_t e;
    rd_d = rd_q;
    for (int i = 0; i < int'(NSYM); i++) begin
      e = encode(data_i[8*i+:8], k_i[i], rd_d);
      code_d[10*i+:10] = e.code;
      rd_d = e.rd;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_q    <= 1'b0;  // RD- after reset
      valid_o <= 1'b0;
      code_o  <= '0;
    end else begin
      valid_o <= valid_i;
      if (valid_i) begin
        rd_q   <= rd_d;
        code_o <= code_d;
      end
    end
  end

  assign rd_o = rd_q;

endmodule
