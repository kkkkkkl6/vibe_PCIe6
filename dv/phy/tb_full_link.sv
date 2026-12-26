// Full link (PH6): Downstream Port (end 0) and Upstream Port (end 1), each controller + PHY, NL Lanes, two wires per Lane
// with loss, noise, jitter, skew and polarity; Lane reversal at end 1. Each Port has its own reference clock.
module tb_full_link
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 1,
    localparam int unsigned LW = NL > 1 ? $clog2(NL) : 1
) (
    input  logic          csr_clk,
    input  logic          rst_n,
    input  int unsigned   seed_i,
    input  real           ppm0_i,
    input  real           ppm1_i,
    input  int unsigned   channel_i,             // 0 none, 1 short, 2 medium, 3 long
    input  real           noise_i,
    input  real           rj_i,
    input  real           dj_i,
    input  real           skew_i,                // UI from one Lane to the next
    input  logic [NL-1:0] invert_i,              // polarity of the wires into end 1; the others: the opposite order
    input  logic          reverse_i,             // Lane l of end 0 is Lane NL-1-l of end 1
    input  real           adc_off_i,             // largest ADC offset, volts; each Lane has its own part of it
    input  logic [1:0]    speed_req_i,
    input  logic [1:0]    retrain_req_i,
    input  int unsigned   tlp_goal_i,
    input  logic [1:0]    csr_req_i,
    input  logic [1:0]    csr_wr_i,
    input  logic [LW+6:0] csr_addr_i [2],
    input  logic [31:0]   csr_wdata_i[2],
    output logic [1:0]    csr_ack_o,
    output logic [31:0]   csr_rdata_o[2],
    output logic [1:0]    pclk_o,
    output ltssm_t        ltssm_o     [2],
    output logic [3:0]    rate_o      [2],
    output logic [4:0]    width_o     [2],
    output logic [1:0]    eq_phase_o  [2],
    output logic [3:0]    rx_o        [2],
    output logic [2:0]    dl_state_o  [2],
    output logic [1:0]    err_o,
    output int unsigned   tlp_tx_o    [2],
    output int unsigned   tlp_rx_o    [2],
    output int unsigned   tlp_bad_o   [2],
    output int unsigned   flits_o     [2],
    output int unsigned   fixed_o     [2],
    output int unsigned   invalid_o   [2],
    output int unsigned   replays_o   [2],
    output int unsigned   naks_o      [2],
    output int unsigned   timeouts_o  [2],
    output int unsigned   recoveries_o[2]
);
  real ppm[2], adc_off[2][NL], tx_v[2][NL][32], rx_t[2][NL][64], rx_v[2][NL][64], start[2][NL], no_xt[64];
  logic [1:0] tx_clk;
  logic [NL-1:0] run[2], rx_dsp_clk[2], far_same[2];
  logic [NL-1:0][3:0] ctle[2];
  longint tx_n[2][NL];
  int unsigned table_no[2][NL];

  assign ppm[0] = ppm0_i;
  assign ppm[1] = ppm1_i;
  always_comb for (int i = 0; i < 64; i++) no_xt[i] = 0.0;

  for (genvar e = 0; e < 2; e++) begin : g_end
    p6_full_end #(
        .NL    (NL),
        .IS_DSP(e == 0)
    ) u_end (
        .rst_n        (rst_n),
        .ppm_i        (ppm[e]),
        .far_ppm_i    (ppm[1-e]),
        .adc_off_i    (adc_off[e]),
        .speed_req_i  (speed_req_i[e]),
        .retrain_req_i(retrain_req_i[e]),
        .tlp_goal_i   (tlp_goal_i),
        .tlp_seed_i   (seed_i + 32'(e)),
        .far_seed_i   (seed_i + 32'(1 - e)),
        .tlp_tx_o     (tlp_tx_o[e]),
        .tlp_rx_o     (tlp_rx_o[e]),
        .tlp_bad_o    (tlp_bad_o[e]),
        .ltssm_o      (ltssm_o[e]),
        .rate_o       (rate_o[e]),
        .width_o      (width_o[e]),
        .eq_phase_o   (eq_phase_o[e]),
        .rx_o         (rx_o[e]),
        .dl_state_o   (dl_state_o[e]),
        .err_o        (err_o[e]),
        .flits_o      (flits_o[e]),
        .fixed_o      (fixed_o[e]),
        .invalid_o    (invalid_o[e]),
        .replays_o    (replays_o[e]),
        .naks_o       (naks_o[e]),
        .timeouts_o   (timeouts_o[e]),
        .recoveries_o (recoveries_o[e]),
        .csr_clk      (csr_clk),
        .csr_req_i    (csr_req_i[e]),
        .csr_wr_i     (csr_wr_i[e]),
        .csr_addr_i   (csr_addr_i[e]),
        .csr_wdata_i  (csr_wdata_i[e]),
        .csr_ack_o    (csr_ack_o[e]),
        .csr_rdata_o  (csr_rdata_o[e]),
        .pclk_o       (pclk_o[e]),
        .tx_clk_o     (tx_clk[e]),
        .tx_v_o       (tx_v[e]),
        .rx_run_o     (run[e]),
        .rx_dsp_clk_o (rx_dsp_clk[e]),
        .rx_t_o       (rx_t[e]),
        .rx_v_i       (rx_v[e]),
        .start_i      (start[e]),
        .far_same_i   (far_same[e]),
        .ctle_o       (ctle[e])
    );

    for (genvar l = 0; l < int'(NL); l++) begin : g_wire          // into Lane l of end e
      logic [LW-1:0] far;
      real far_v[32];
      assign far = reverse_i ? LW'(int'(NL) - 1 - l) : LW'(l);
      always_comb for (int s = 0; s < 32; s++) far_v[s] = tx_v[1-e][far][s];
      assign adc_off[e][l] = adc_off_i * (real'((seed_i * 7 + 32'(5 * l + 3 * e)) % 21) / 10.0 - 1.0);
      assign far_same[e][l] = rate_o[0] == rate_o[1] && run[e][l] && run[1-e][far];
      assign table_no[e][l] = ((rate_o[1-e] == 4'd0 ? 0 : rate_o[1-e] == 4'd4 ? 1 : 2) * 4 + channel_i) * 16
                              + (rate_o[e] == 4'd0 ? 0 : 32'(ctle[e][l]));
      assign start[e][l] = real'(tx_n[e][l]) - 256.0;
      /* verilator lint_off PINCONNECTEMPTY */
      p6_phy_channel #(
          .RX_SAMPLES(64)
      ) u_wire (
          .tx_clk   (tx_clk[1-e]),
          .rst_n    (rst_n),
          .tx_v_i   (far_v),
          .rx_clk   (rx_dsp_clk[e][l]),
          .rx_t_i   (rx_t[e][l]),
          .rx_v_o   (rx_v[e][l]),
          .clean_v_o(),
          .seed_i   (seed_i * 64 + 32'(2 * l + e)),
          .table_i  (table_no[e][l]),
          .noise_i  (noise_i),
          .rj_i     (rj_i),
          .dj_i     (dj_i),
          .sj_amp_i (0.0),
          .sj_freq_i(0.0),
          .skew_i   (skew_i * real'(l)),
          .invert_i (e == 1 ? invert_i[l] : invert_i[int'(NL)-1-l]),
          .loss_i   (1'b0),
          .burst_i  (1'b0),
          .xt_i     (0.0),
          .xt_v_i   (no_xt),
          .tx_n_o   (tx_n[e][l])
      );
      /* verilator lint_on PINCONNECTEMPTY */
    end
  end

endmodule
