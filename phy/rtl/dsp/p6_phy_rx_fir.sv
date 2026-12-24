// RX FFE for one symbol: y = (sum over k = 0..11 of tap[k] * x[k] + 8) >> 4, limited to 10 bits (phy_model.md §4).
// x_i[0] is the newest sample (3 pre-cursor taps come first). The products are
// registered: y_o belongs to the inputs one clock before. p6_phy_rx_dsp has 32 of them.
module p6_phy_rx_fir (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic signed [11:0][7:0] taps_i,
    input  logic signed [11:0][6:0] x_i,
    output logic signed [ 9:0]      y_o
);

  logic signed [11:0][14:0] prod, prod_q;
  logic signed [2:0][16:0] part;
  logic signed [18:0] acc, y;

  for (genvar k = 0; k < 12; k++) begin : g_mul
    p6_phy_mul #(
        .AW(8),
        .BW(7)
    ) u_mul (
        .a_i(taps_i[k]),
        .b_i(x_i[k]),
        .p_o(prod[k])
    );
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) prod_q <= '0;
    else prod_q <= prod;
  end

  for (genvar g = 0; g < 3; g++) begin : g_part
    p6_phy_sum4 #(
        .W(15)
    ) u_sum (
        .a_i  (prod_q[4*g+:4]),
        .sum_o(part[g])
    );
  end

  // the fourth operand is the rounding constant
  p6_phy_sum4 #(
      .W(17)
  ) u_total (
      .a_i  ({17'sd8, part}),
      .sum_o(acc)
  );

  always_comb begin
    y = acc >>> 4;
    y_o = y > 19'sd511 ? 10'sd511 : y < -19'sd512 ? -10'sd512 : y[9:0];
  end

endmodule
