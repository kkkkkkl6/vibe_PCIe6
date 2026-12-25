// Sign-sign correlation over 8 symbols: sum of sign(e[n]) * sign(r[n]) (phy_model.md §4). Combinational.
//   e is given as "not zero" and "negative"; r (a sample or a decision) is never zero, only its sign is given.
module p6_phy_lms_grad8 (
    input  logic        [7:0] e_nz_i,
    input  logic        [7:0] e_neg_i,
    input  logic        [7:0] r_neg_i,
    output logic signed [4:0] sum_o
);

  always_comb begin
    sum_o = '0;
    for (int n = 0; n < 8; n++) begin
      if (e_nz_i[n]) sum_o = (e_neg_i[n] ^ r_neg_i[n]) ? sum_o - 5'sd1 : sum_o + 5'sd1;
    end
  end

endmodule
