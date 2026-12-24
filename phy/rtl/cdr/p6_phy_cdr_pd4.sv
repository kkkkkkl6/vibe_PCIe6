// Phase detector sums over 4 symbols (phy_model.md §5). Index 0 is the symbol before the group. Combinational;
// p6_phy_cdr has 8 of them.
//   mm_o = sum of x[n] * s[n-1] - x[n-1] * s[n]
//   xs_o = sum of x[n] * s[n]
//   ss_o = sum of sign(e[n]) * sign(s[n-1]) - sign(e[n-1]) * sign(s[n])
module p6_phy_cdr_pd4 (
    input  logic        [4:0][ 1:0] level_i,
    input  logic signed [4:0][ 6:0] x_i,
    input  logic signed [4:0][10:0] e_i,
    output logic signed [11:0]      mm_o,
    output logic signed [11:0]      xs_o,
    output logic signed [ 4:0]      ss_o
);

  function automatic logic signed [8:0] mul(input logic signed [6:0] x, input logic [1:0] level);  // x * s
    logic signed [8:0] x1, x3;
    x1 = 9'(x);
    x3 = x1 + (x1 <<< 1);
    unique case (level)
      2'd0: mul = -x3;
      2'd1: mul = -x1;
      2'd2: mul = x1;
      default: mul = x3;
    endcase
  endfunction

  function automatic logic signed [1:0] sgn(input logic signed [10:0] e, input logic neg);  // sign(e), negated
    sgn = e == '0 ? 2'sd0 : (e[10] ^ neg) ? -2'sd1 : 2'sd1;
  endfunction

  always_comb begin
    mm_o = '0;
    xs_o = '0;
    ss_o = '0;
    for (int n = 1; n < 5; n++) begin
      mm_o = mm_o + 12'(mul(x_i[n], level_i[n-1])) - 12'(mul(x_i[n-1], level_i[n]));
      xs_o = xs_o + 12'(mul(x_i[n], level_i[n]));
      ss_o = ss_o + 5'(sgn(e_i[n], !level_i[n-1][1])) - 5'(sgn(e_i[n-1], !level_i[n][1]));
    end
  end

endmodule
