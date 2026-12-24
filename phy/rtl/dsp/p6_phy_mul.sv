// Signed multiplier, combinational. A module of its own so that synthesis maps it once (HIER_UNITS in the Makefile).
module p6_phy_mul #(
    parameter int unsigned AW = 8,
    parameter int unsigned BW = 7
) (
    input  logic signed [AW-1:0]    a_i,
    input  logic signed [BW-1:0]    b_i,
    output logic signed [AW+BW-1:0] p_o
);

  assign p_o = a_i * b_i;

endmodule
