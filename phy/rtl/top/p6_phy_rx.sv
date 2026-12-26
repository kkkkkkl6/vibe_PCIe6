// Receive path of one Lane: ADC codes -> FFE, DFE, slicer -> PIPE RxData; clock recovery -> phase code for the
// interpolator that makes the ADC clock; tap adaptation, VGA gain loop and eye monitor (phy_arch.md §8). All settings
// are inputs; they come from registers.
module p6_phy_rx (
    input logic                     clk,           // RX DSP clock, from the interpolator
    input logic                     rst_n,
    input logic        [ 3:0]       rate_i,        // PIPE Rate: 0, 4 or 5
    input logic                     pam4_i,        // 0 at 64 GT/s while only levels 0 and 3 are sent (TS0)
    input logic                     load_i,        // take taps_i, d1_i, vga_i and freq_i
    input logic signed [11:0][7:0]  taps_i,
    input logic signed [ 5:0]       d1_i,
    input logic        [ 5:0]       vga_i,
    input logic signed [26:0]       freq_i,
    input logic                     run_ffe_i,     // adapt the FFE taps, the DFE tap, the gain
    input logic                     run_dfe_i,
    input logic                     run_agc_i,
    input logic        [ 3:0]       mu_i,
    input logic        [17:0]       agc_hi_i,
    input logic        [17:0]       agc_lo_i,
    input logic                     eye_start_i,
    input logic        [ 3:0]       eye_len_i,
    input logic        [ 6:0]       eye_off_i,
    input logic        [ 1:0]       det_i,
    input logic signed [ 4:0]       beta_i,
    input logic        [ 3:0]       kp_i,
    input logic        [ 3:0]       ki_i,
    input logic                     stable_i,

    input logic signed [31:0][5:0]  codes_i,
    input logic        [31:0]       edge_neg_i,

    output logic signed [11:0][7:0] taps_o,
    output logic signed [ 5:0]      d1_o,
    output logic        [ 5:0]      vga_o,
    output logic        [17:0]      agc_level_o,
    output logic                    agc_settled_o,
    output logic                    eye_done_o,
    output logic        [ 2:0][9:0] eye_up_o,
    output logic        [ 2:0][9:0] eye_down_o,
    output logic        [33:0]      eye_mse_o,
    output logic signed [27:0]      eye_sum_o,
    output logic        [20:0]      eye_near_o,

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
      .taps_i (taps_o),
      .d1_i   (d1_o),
      .codes_i(codes_i),
      .level_o(level_o),
      .z_o    (z_o),
      .e_o    (e),
      .x_o    (x)
  );

  p6_phy_adapt u_adapt (
      .clk        (clk),
      .rst_n      (rst_n),
      .run_ffe_i  (run_ffe_i),
      .run_dfe_i  (run_dfe_i),
      .mu_i       (mu_i),
      .load_i     (load_i),
      .load_taps_i(taps_i),
      .load_d1_i  (d1_i),
      .code_neg_i (code_neg),
      .level_i    (level_o),
      .e_i        (e),
      .taps_o     (taps_o),
      .d1_o       (d1_o)
  );

  p6_phy_agc u_agc (
      .clk       (clk),
      .rst_n     (rst_n),
      .run_i     (run_agc_i),
      .load_i    (load_i),
      .load_vga_i(vga_i),
      .hi_i      (agc_hi_i),
      .lo_i      (agc_lo_i),
      .codes_i   (codes_i),
      .vga_o     (vga_o),
      .level_o   (agc_level_o),
      .settled_o (agc_settled_o)
  );

  p6_phy_eye_mon u_eye_mon (
      .clk    (clk),
      .rst_n  (rst_n),
      .start_i(eye_start_i),
      .len_i  (eye_len_i),
      .pam4_i (pam4_i),
      .off_i  (eye_off_i),
      .level_i(level_o),
      .z_i    (z_o),
      .e_i    (e),
      .done_o (eye_done_o),
      .up_o   (eye_up_o),
      .down_o (eye_down_o),
      .mse_o  (eye_mse_o),
      .sum_o  (eye_sum_o),
      .near_o (eye_near_o)
  );

  p6_phy_cdr u_cdr (
      .clk         (clk),
      .rst_n       (rst_n),
      .det_i       (det_i),
      .beta_i      (beta_i),
      .kp_i        (kp_i),
      .ki_i        (ki_i),
      .load_i      (load_i),
      .load_integ_i(freq_i),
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
