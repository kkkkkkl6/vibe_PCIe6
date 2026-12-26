// One Lane of the PHY: transmit path, receive path with adaptation, PIPE registers, Lane registers (phy_arch.md §8).
// Clocks: PCLK, TX DSP clock (PLL), RX DSP clock (phase interpolator of this Lane), register clock.
// p6_phy_ctrl gives the rate in effect and holds the data path in reset (dp_rst_n_i) while the clocks change.
module p6_phy_lane (
    input logic       pclk,
    input logic       prst_n,
    input logic       dp_rst_n_i,             // PCLK
    input logic [3:0] rate_i,
    input logic       p0_i,
    input logic       p2_i,
    input logic       new_rate_i,
    input logic       limits_go_i,
    input logic       cal_go_i,
    input logic       abort_i,
    output logic      cal_done_o,
    output logic      bus_busy_o,
    output logic      err_o,                  // pulse: message bus error, gearbox overflow

    // PIPE
    input  logic [79:0] tx_data_i,
    input  logic        tx_data_valid_i,
    input  logic [ 3:0] tx_elec_idle_i,
    input  logic        rx_standby_i,
    input  logic [ 7:0] m2p_i,
    output logic [ 7:0] p2m_o,
    output logic        rx_clk_o,
    output logic [79:0] rx_data_o,
    output logic        rx_valid_o,
    output logic        rx_elec_idle_o,

    // analog side
    input  logic                    tx_clk,    // TX DSP clock
    output logic signed [31:0][7:0] tx_code_o,
    input  logic                    rx_dsp_clk,
    input  logic signed [31:0][5:0] rx_codes_i,
    input  logic        [31:0]      rx_edge_neg_i,
    input  logic                    rx_sig_i,  // squelch detector, asynchronous
    output logic                    rx_en_o,   // the interpolator runs
    output logic        [ 5:0]      rx_phase_o,
    output logic        [ 5:0]      rx_vga_o,
    output logic        [ 3:0]      rx_ctle_o,
    output logic signed [ 7:0]      rx_offset_o,

    // registers
    input  logic        csr_clk,
    input  logic        csr_rst_n,
    input  logic        csr_req_i,
    input  logic        csr_wr_i,
    input  logic [ 6:0] csr_addr_i,
    input  logic [31:0] csr_wdata_i,
    output logic        csr_ack_o,
    output logic [31:0] csr_rdata_o
);

  logic tx_rst_n, rx_rst_n;
  p6_rst_sync u_tx_rst (
      .clk    (tx_clk),
      .rst_n_i(dp_rst_n_i),
      .rst_n_o(tx_rst_n)
  );
  p6_rst_sync u_rx_rst (
      .clk    (rx_dsp_clk),
      .rst_n_i(dp_rst_n_i),
      .rst_n_o(rx_rst_n)
  );
  assign rx_en_o = dp_rst_n_i;

  // ---------------- transmit ----------------
  typedef struct packed {
    logic [5:0] cm2;
    logic [5:0] cm1;
    logic [5:0] c0;
    logic [5:0] cp1;
  } coef_t;
  coef_t coef_pclk, coef_tx;
  logic over, bus_err;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_snapshot #(
      .WIDTH(24),
      .RESET({6'd0, 6'd0, 6'd20, 6'd4})             // -3.5 dB
  ) u_coef (
      .src_clk  (pclk),
      .src_rst_n(prst_n),
      .d_i      (coef_pclk),
      .dst_clk  (tx_clk),
      .dst_rst_n(tx_rst_n),
      .q_o      (coef_tx),
      .new_o    ()
  );

  // Without PCLK words (P1, P2) the gearbox runs empty: normal, and the output is Electrical Idle.
  p6_phy_tx u_tx (
      .pclk           (pclk),
      .prst_n         (dp_rst_n_i),
      .rate_i         (rate_i),
      .tx_data_i      (tx_data_i),
      .tx_data_valid_i(tx_data_valid_i && p0_i),
      .tx_elec_idle_i (tx_elec_idle_i),
      .overflow_o     (over),
      .dsp_clk        (tx_clk),
      .dsp_rst_n      (tx_rst_n),
      .cm2_i          (coef_tx.cm2),
      .cm1_i          (coef_tx.cm1),
      .c0_i           (coef_tx.c0),
      .cp1_i          (coef_tx.cp1),
      .code_o         (tx_code_o),
      .underflow_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---------------- PIPE registers ----------------
  logic in_progress;
  logic eval, eval_start, invalid, restricted, train_start, train_done, fom_valid;
  logic [7:0] fom;
  logic [5:0] far_fs, far_lf;
  p6_phy_pipe_regs u_pipe (
      .clk          (pclk),
      .rst_n        (prst_n),
      .rate_i       (rate_i),
      .new_rate_i   (new_rate_i),
      .limits_go_i  (limits_go_i),
      .busy_o       (bus_busy_o),
      .err_o        (bus_err),
      .m2p_i        (m2p_i),
      .p2m_o        (p2m_o),
      .cm2_o        (coef_pclk.cm2),
      .cm1_o        (coef_pclk.cm1),
      .c0_o         (coef_pclk.c0),
      .cp1_o        (coef_pclk.cp1),
      .restricted_o (restricted),
      .far_fs_o     (far_fs),
      .far_lf_o     (far_lf),
      .eval_o       (eval),
      .eval_start_o (eval_start),
      .invalid_o    (invalid),
      .in_progress_o(in_progress),
      .abort_i      (abort_i),
      .fom_valid_i  (fom_valid),
      .fom_i        (fom),
      .train_start_o(train_start),
      .train_done_i (train_done)
  );
  assign err_o = bus_err || over;

  logic idle_pclk;
  p6_phy_eidle u_eidle (
      .clk        (pclk),
      .rst_n      (prst_n),
      .sig_i      (rx_sig_i),
      .raw_i      (p2_i),
      .idle_o     (rx_elec_idle_o),
      .idle_pclk_o(idle_pclk)
  );

  // ---------------- receive ----------------
  logic [1:0] det;
  logic pam4, run_ffe, run_dfe, run_agc, stable, load, eye_start, eye_done, agc_settled;
  logic [3:0] mu, kp, ki, eye_len;
  logic signed [4:0] beta;
  logic signed [11:0][7:0] taps, taps_now;
  logic signed [5:0] d1, d1_now;
  logic [5:0] vga;
  logic [17:0] agc_hi, agc_lo, agc_level;
  logic [6:0] eye_off;
  logic signed [26:0] integ, freq;
  logic [2:0][9:0] eye_up, eye_down;
  logic [33:0] eye_mse;
  logic signed [27:0] eye_sum;
  logic [20:0] eye_near;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_rx u_rx (
      .clk          (rx_dsp_clk),
      .rst_n        (rx_rst_n),
      .rate_i       (rate_i),
      .pam4_i       (pam4),
      .load_i       (load),
      .taps_i       (taps),
      .d1_i         (d1),
      .vga_i        (vga),
      .freq_i       (freq),
      .run_ffe_i    (run_ffe),
      .run_dfe_i    (run_dfe),
      .run_agc_i    (run_agc),
      .mu_i         (mu),
      .agc_hi_i     (agc_hi),
      .agc_lo_i     (agc_lo),
      .eye_start_i  (eye_start),
      .eye_len_i    (eye_len),
      .eye_off_i    (eye_off),
      .det_i        (det),
      .beta_i       (beta),
      .kp_i         (kp),
      .ki_i         (ki),
      .stable_i     (stable),
      .codes_i      (rx_codes_i),
      .edge_neg_i   (rx_edge_neg_i),
      .taps_o       (taps_now),
      .d1_o         (d1_now),
      .vga_o        (rx_vga_o),
      .agc_level_o  (agc_level),
      .agc_settled_o(agc_settled),
      .eye_done_o   (eye_done),
      .eye_up_o     (eye_up),
      .eye_down_o   (eye_down),
      .eye_mse_o    (eye_mse),
      .eye_sum_o    (eye_sum),
      .eye_near_o   (eye_near),
      .phase_code_o (rx_phase_o),
      .integ_o      (integ),
      .level_o      (),
      .z_o          (),
      .rx_clk_o     (rx_clk_o),
      .rx_data_o    (rx_data_o),
      .rx_valid_o   (rx_valid_o)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  p6_phy_lane_csr u_csr (
      .clk          (csr_clk),
      .rst_n        (csr_rst_n),
      .req_i        (csr_req_i),
      .wr_i         (csr_wr_i),
      .addr_i       (csr_addr_i),
      .wdata_i      (csr_wdata_i),
      .ack_o        (csr_ack_o),
      .rdata_o      (csr_rdata_o),
      .rx_clk       (rx_dsp_clk),
      .rx_rst_n     (rx_rst_n),
      .det_o        (det),
      .pam4_o       (pam4),
      .run_ffe_o    (run_ffe),
      .run_dfe_o    (run_dfe),
      .run_agc_o    (run_agc),
      .stable_o     (stable),
      .mu_o         (mu),
      .kp_o         (kp),
      .ki_o         (ki),
      .beta_o       (beta),
      .load_o       (load),
      .taps_o       (taps),
      .d1_o         (d1),
      .vga_o        (vga),
      .freq_o       (freq),
      .ctle_o       (rx_ctle_o),
      .offset_o     (rx_offset_o),
      .agc_hi_o     (agc_hi),
      .agc_lo_o     (agc_lo),
      .eye_start_o  (eye_start),
      .eye_len_o    (eye_len),
      .eye_off_o    (eye_off),
      .eye_done_i   (eye_done),
      .agc_settled_i(agc_settled),
      .taps_i       (taps_now),
      .d1_i         (d1_now),
      .vga_i        (rx_vga_o),
      .phase_i      (rx_phase_o),
      .agc_level_i  (agc_level),
      .integ_i      (integ),
      .eye_up_i     (eye_up),
      .eye_down_i   (eye_down),
      .eye_mse_i    (eye_mse),
      .eye_sum_i    (eye_sum),
      .eye_near_i   (eye_near),
      .pclk         (pclk),
      .prst_n       (prst_n),
      .cal_go_i     (cal_go_i),
      .train_start_i(train_start),
      .eval_start_i (eval_start),
      .abort_i      (abort_i),
      .eval_i       (eval),
      .invalid_i    (invalid),
      .in_progress_i(in_progress),
      .restricted_i (restricted),
      .p0_i         (p0_i),
      .standby_i    (rx_standby_i),
      .rx_idle_i    (idle_pclk),
      .rate_i       (rate_i),
      .far_fs_i     (far_fs),
      .far_lf_i     (far_lf),
      .cal_done_o   (cal_done_o),
      .train_done_o (train_done),
      .fom_valid_o  (fom_valid),
      .fom_o        (fom)
  );

endmodule
