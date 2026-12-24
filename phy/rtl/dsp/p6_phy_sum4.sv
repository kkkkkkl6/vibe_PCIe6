// Sum of four signed numbers, combinational. Larger sums are trees of this module (HIER_UNITS in the Makefile).
module p6_phy_sum4 #(
    parameter int unsigned W = 15
) (
    input  logic signed [3:0][W-1:0] a_i,
    output logic signed [W+1:0]      sum_o
);

  assign sum_o = ((W+2)'($signed(a_i[0])) + (W+2)'($signed(a_i[1])))
               + ((W+2)'($signed(a_i[2])) + (W+2)'($signed(a_i[3])));

endmodule
