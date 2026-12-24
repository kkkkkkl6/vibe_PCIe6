// Receive path of one Lane: ADC codes -> FFE, DFE, slicer -> PIPE RxData; clock recovery -> phase code for the
// interpolator that makes the ADC clock (phy_arch.md §8). All settings are inputs; they come from registers in PH4.
module p6_phy_rx (
    input logic                     clk,           // RX DSP clock, from the interpolator
    input logic                     rst_n,
    input logic        [ 3:0]       rate_i,        // PIPE Rate: 0, 4 or 5
    input logic                     pam4_i,        // 0 at 64 GT/s while only levels 0 and 3 are sent (TS0)
    input logic signed [11:0][7:0]  taps_i,
    input logic signed [ 5:0]       d1_i,
    input logic        [ 1:0]       det_i,
    input logic signed [ 4:0]       beta_i,
    input logic        [ 3:0]       kp_i,
    input logic        [ 3:0]       ki_i,
    input logic                     stable_i,

    input logic signed [31:0][5:0]  codes_i,
    input logic        [31:0]       edge_neg_i,

    output logic        [ 5:0]      phase_code_o,
    output logic signed [26:0]      integ_o,
    output logic [31:0][1:0]        level_o,
    output logic signed [31:0][10:0] z_o,
    output logic                    rx_clk_o,
    output logic [79:0]             rx_data_o,
    output logic                    rx_valid_o
);

  logic signed [31:0][10:0] e;
  logic signed [31:0][6:0] x;
  logic [31:0] code_neg;

  always_comb for (int n = 0; n < 32; n++) code_neg[n] = codes_i[n][5];

  p6_phy_rx_dsp u_dsp (
      .clk    (clk),
      .rst_n  (rst_n),
      .pam4_i (pam4_i),
      .taps_i (taps_i),
      .d1_i   (d1_i),
      .codes_i(codes_i),
      .level_o(level_o),
      .z_o    (z_o),
      .e_o    (e),
      .x_o    (x)
  );

  p6_phy_cdr u_cdr (
      .clk         (clk),
      .rst_n       (rst_n),
      .det_i       (det_i),
      .beta_i      (beta_i),
      .kp_i        (kp_i),
      .ki_i        (ki_i),
      .code_neg_i  (code_neg),
      .edge_neg_i  (edge_neg_i),
      .level_i     (level_o),
      .x_i         (x),
      .e_i         (e),
      .phase_code_o(phase_code_o),
      .integ_o     (integ_o)
  );

  p6_phy_rx_gearbox u_gearbox (
      .clk       (clk),
      .rst_n     (rst_n),
      .rate_i    (rate_i),
      .level_i   (level_o),
      .stable_i  (stable_i),
      .rx_clk_o  (rx_clk_o),
      .rx_data_o (rx_data_o),
      .rx_valid_o(rx_valid_o)
  );

endmodule
