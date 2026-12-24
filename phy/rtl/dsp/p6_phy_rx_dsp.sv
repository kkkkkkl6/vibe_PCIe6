// RX data path of one Lane: FFE, DFE and slicer, 32 symbols per clock (phy_model.md §4). Fixed taps from inputs.
//   x = 2 * code + 1;  y[n] = (sum over k = -3..8 of tap[k] * x[n-k] + 8) >> 4, limited to 10 bits
//   z[n] = y[n] - d1 * s[n-1];  s = nearest of -3, -1, +1, +3 times T = 32 (NRZ: the sign)
// taps_i[0] is k = -3 (newest sample), taps_i[3] the main tap.
//
// The DFE needs the decision before each symbol. All four cases are sliced in parallel, which gives a map
// "decision before -> decision" per symbol; the maps are then combined in 5 levels (parallel prefix).
//
// The ADC codes come from flops in the ADC. Timing of one block:
//   clock 0: codes_i   clock 1: products in the FIRs   clock 2: y_q   clock 3: level_o, z_o, e_o, x_o
// The outputs belong together and to the symbols 3 before the block of codes (pre-cursor taps).
module p6_phy_rx_dsp (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    pam4_i,
    input  logic signed [11:0][7:0] taps_i,
    input  logic signed [ 5:0]      d1_i,      // -17 .. +17 (|d1| < 0.55 T, PCIe 6.0 §8.4.1.10)
    input  logic signed [31:0][5:0] codes_i,

    output logic        [31:0][ 1:0] level_o,
    output logic signed [31:0][10:0] z_o,      // slicer input
    output logic signed [31:0][10:0] e_o,      // z - T * s
    output logic signed [31:0][ 6:0] x_o       // samples at the main tap
);

  localparam int unsigned HIST = 11;

  // ---------------- FFE ----------------
  logic signed [HIST-1:0][5:0] hist_q;          // last codes of the blocks before, newest in [HIST-1]
  logic signed [HIST+31:0][6:0] win;            // x, oldest in [0]
  logic signed [31:0][9:0] y_d, y_q;
  logic signed [31:0][6:0] x0_q, x_q;
  logic signed [5:0] d1_0q, d1_q;
  logic pam4_0q, pam4_q;

  always_comb begin
    for (int i = 0; i < 32 + int'(HIST); i++) begin
      win[i] = i < int'(HIST) ? {hist_q[i], 1'b1} : {codes_i[i-int'(HIST)], 1'b1};
    end
  end

  for (genvar n = 0; n < 32; n++) begin : g_fir
    logic signed [11:0][6:0] x;
    always_comb for (int k = 0; k < 12; k++) x[k] = win[n+int'(HIST)-k];
    p6_phy_rx_fir u_fir (
        .clk   (clk),
        .rst_n (rst_n),
        .taps_i(taps_i),
        .x_i   (x),
        .y_o   (y_d[n])
    );
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      hist_q <= '0;
      y_q    <= '0;
      x0_q    <= '0;
      x_q     <= '0;
      d1_0q   <= '0;
      d1_q    <= '0;
      pam4_0q <= 1'b0;
      pam4_q  <= 1'b0;
    end else begin
      for (int i = 0; i < int'(HIST); i++) hist_q[i] <= codes_i[32-int'(HIST)+i];
      y_q <= y_d;
      for (int n = 0; n < 32; n++) x0_q[n] <= win[n+int'(HIST)-3];
      d1_0q   <= d1_i;                           // one block uses taps, d1 and mode of the same clock
      pam4_0q <= pam4_i;
      x_q     <= x0_q;
      d1_q    <= d1_0q;
      pam4_q  <= pam4_0q;
    end
  end

  // ---------------- DFE and slicer ----------------
  // d1 * s for level numbers 0..3: s = 2 * level - 3
  function automatic logic signed [7:0] fb(input logic signed [5:0] d1, input logic [1:0] level);
    logic signed [7:0] x1, x3;
    x1 = 8'(d1);
    x3 = x1 + (x1 <<< 1);
    unique case (level)
      2'd0: fb = -x3;
      2'd1: fb = -x1;
      2'd2: fb = x1;
      default: fb = x3;
    endcase
  endfunction

  // map[l][n][p]: decision of symbol n if the one before its group of 2^l symbols was p
  logic [31:0][3:0][1:0] map0, map[6];
  logic [31:0][1:0] level_d, level_q;
  logic [1:0] prev_q, prev2_q;                  // last decision of the block before; and the one of the block in z
  logic signed [31:0][9:0] y2_q;
  logic signed [31:0][6:0] x2_q;
  logic signed [5:0] d1_2q;

  for (genvar n = 0; n < 32; n++) begin : g_slice
    p6_phy_rx_slice4 u_slice (
        .pam4_i(pam4_q),
        .d1_i  (d1_q),
        .y_i   (y_q[n]),
        .map_o (map0[n])
    );
  end

  always_comb begin
    map[0] = map0;
    for (int l = 0; l < 5; l++) begin
      for (int n = 0; n < 32; n++) begin
        for (int p = 0; p < 4; p++) begin
          // groups of 2^l symbols: the upper half takes the last decision of the lower half
          map[l+1][n][p] = n[l] ? map[l][n][map[l][((n>>l)<<l)-1][p]] : map[l][n][p];
        end
      end
    end
    for (int n = 0; n < 32; n++) level_d[n] = map[5][n][prev_q];
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_q  <= 2'd1;
      prev2_q <= 2'd1;
      level_q <= '0;
      y2_q    <= '0;
      x2_q    <= '0;
      d1_2q   <= '0;
    end else begin
      prev_q  <= level_d[31];
      prev2_q <= prev_q;
      level_q <= level_d;
      y2_q    <= y_q;
      x2_q    <= x_q;
      d1_2q   <= d1_q;
    end
  end

  assign level_o = level_q;
  assign x_o = x2_q;
  always_comb begin
    for (int n = 0; n < 32; n++) begin
      z_o[n] = 11'($signed(y2_q[n])) - 11'(fb(d1_2q, n == 0 ? prev2_q : level_q[(n+31)%32]));
      e_o[n] = z_o[n] - signed'({3'b0, level_q[n], 6'b0}) + 11'sd96;     // T * s = 64 * level - 96
    end
  end

endmodule
