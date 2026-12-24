// DFE and slicer for one symbol, for each of the four possible decisions before it (phy_model.md §4):
//   map_o[p] = level number of y - d1 * s(p),  s(p) = 2 * p - 3
// Levels are at +/-32 and +/-96, thresholds at 0 and +/-64; NRZ uses the sign only. Combinational.
module p6_phy_rx_slice4 (
    input  logic                  pam4_i,
    input  logic signed [5:0]     d1_i,
    input  logic signed [9:0]     y_i,
    output logic        [3:0][1:0] map_o
);

  logic signed [10:0] z;

  always_comb begin
    for (int p = 0; p < 4; p++) begin
      z = 11'(y_i) - 11'(d1_i) * 11'(2 * p - 3);
      if (z >= 0) map_o[p] = (!pam4_i || z >= 11'sd64) ? 2'd3 : 2'd2;
      else map_o[p] = (!pam4_i || z < -11'sd64) ? 2'd0 : 2'd1;
    end
  end

endmodule
