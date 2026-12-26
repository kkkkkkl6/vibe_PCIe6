// Testbench: one end of a link: p6_phy (one Lane) with the models of its analog parts and a data source and check on
// PIPE. The commands of the MAC and the registers are pins, driven by the test. The wire is outside.
module p6_phy_end (
    input  logic        reset_n_i,
    input  real         ppm_i,
    // PIPE commands
    input  logic [ 3:0] power_down_i,
    input  logic [ 3:0] rate_i,
    input  logic [ 4:0] pclk_rate_i,
    input  logic [ 4:0] pclk_sel_i,
    output logic [ 4:0] pclk_cur_o,
    input  logic        tx_detect_rx_i,
    input  logic        pclk_change_ack_i,
    input  logic        rx_standby_i,
    input  logic        tx_idle_i,
    output logic        pclk_o,
    output logic        pclk_change_ok_o,
    output logic        phy_status_o,
    output logic [ 2:0] rx_status_o,
    output logic        rx_elec_idle_o,
    output logic        rx_valid_o,
    input  logic [ 7:0] m2p_i,
    output logic [ 7:0] p2m_o,
    output logic        err_o,
    // data
    input  logic [ 4:0] order_i,
    input  logic        levels03_i,
    input  logic        chk_en_i,
    output logic        locked_o,
    output longint      bits_o,
    output longint      errors_o,
    output int          lost_o,
    // registers
    input  logic        csr_clk,
    input  logic        csr_req_i,
    input  logic        csr_wr_i,
    input  logic [ 6:0] csr_addr_i,
    input  logic [31:0] csr_wdata_i,
    output logic        csr_ack_o,
    output logic [31:0] csr_rdata_o,
    // the wire
    output logic        tx_clk_o,
    output real         tx_v_o   [32],
    output logic [ 3:0] rate_o,
    output logic        rx_run_o,            // the data path is out of reset
    output logic        rx_dsp_clk_o,
    output real         rx_t_o   [64],
    input  real         rx_v_i   [64],
    input  real         start_i,             // sampling time a safe distance behind the transmitter
    input  logic        far_same_i,          // the far end sends at our rate
    input  real         far_ppm_i,
    output logic [ 3:0] ctle_o,
    input  real         adc_off_i,           // volts
    input  logic        receiver_i           // a receiver is on the wire (receiver detection)
);

  logic lock, tx_data_valid, prst_seen_q;
  logic [79:0] gen_data, tx_data, rx_data;
  logic signed [31:0][7:0] code;
  logic signed [31:0][5:0] codes;
  logic [31:0] edge_neg;
  logic [5:0] phase_code, vga;
  logic signed [7:0] offset;
  logic rx_clk, sig, det_go, det_done_q;
  logic [4:0] det_cnt_q;
  real ui_ps;
  /* verilator lint_off UNUSEDSIGNAL */
  logic stby_status;
  real phase;
  /* verilator lint_on UNUSEDSIGNAL */

  p6_phy_pll u_pll (
      .ppm_i     (ppm_i),
      .rate_i    (rate_o),
      .pclk_sel_i(pclk_sel_i),
      .tx_clk_o  (tx_clk_o),
      .pclk_o    (pclk_o),
      .pclk_cur_o(pclk_cur_o),
      .lock_o    (lock)
  );

  // The data source runs on the rate PCLK has now.
  always_ff @(posedge pclk_o or negedge reset_n_i) prst_seen_q <= !reset_n_i ? 1'b0 : 1'b1;
  p6_prbs_gen u_gen (
      .pclk           (pclk_o),
      .rst_n          (prst_seen_q),
      .rate_i         (rate_o),
      .order_i        (order_i),
      .tx_data_o      (gen_data),
      .tx_data_valid_o(tx_data_valid)
  );
  always_comb begin
    tx_data = gen_data;
    if (levels03_i) for (int i = 0; i < 80; i += 2) if (i % 10 < 8) tx_data[i] = gen_data[i+1];
  end

  // Receiver detection: answer after 20 PCLKs
  always_ff @(posedge pclk_o or negedge reset_n_i) begin
    if (!reset_n_i) begin
      det_cnt_q  <= '0;
      det_done_q <= 1'b0;
    end else begin
      det_cnt_q  <= det_go ? 5'd20 : det_cnt_q == '0 ? '0 : det_cnt_q - 5'd1;
      det_done_q <= det_cnt_q == 5'd1;
    end
  end

  p6_phy #(
      .NL(1)
  ) u_phy (
      .pclk               (pclk_o),
      .reset_n_i          (reset_n_i),
      .power_down_i       (power_down_i),
      .rate_i             (rate_i),
      .pclk_rate_i        (pclk_rate_i),
      .tx_detect_rx_i     (tx_detect_rx_i),
      .pclk_change_ack_i  (pclk_change_ack_i),
      .pclk_change_ok_o   (pclk_change_ok_o),
      .phy_status_o       (phy_status_o),
      .tx_data_i          (tx_data),
      .tx_data_valid_i    (tx_data_valid),
      .tx_elec_idle_i     ({4{tx_idle_i}}),
      .rx_standby_i       (rx_standby_i),
      .m2p_i              (m2p_i),
      .p2m_o              (p2m_o),
      .rx_clk_o           (rx_clk),
      .rx_data_o          (rx_data),
      .rx_valid_o         (rx_valid_o),
      .rx_elec_idle_o     (rx_elec_idle_o),
      .rx_status_o        (rx_status_o),
      .rx_standby_status_o(stby_status),
      .tx_clk             (tx_clk_o),
      .pll_lock_i         (lock),
      .rate_o             (rate_o),
      .rxdet_go_o         (det_go),
      .rxdet_done_i       (det_done_q),
      .rxdet_i            (receiver_i),
      .tx_code_o          (code),
      .rx_dsp_clk         (rx_dsp_clk_o),
      .rx_codes_i         (codes),
      .rx_edge_neg_i      (edge_neg),
      .rx_sig_i           (sig),
      .rx_en_o            (rx_run_o),
      .rx_phase_o         (phase_code),
      .rx_vga_o           (vga),
      .rx_ctle_o          (ctle_o),
      .rx_offset_o        (offset),
      .csr_clk            (csr_clk),
      .csr_req_i          (csr_req_i),
      .csr_wr_i           (csr_wr_i),
      .csr_addr_i         ({1'b0, csr_addr_i}),
      .csr_wdata_i        (csr_wdata_i),
      .csr_ack_o          (csr_ack_o),
      .csr_rdata_o        (csr_rdata_o),
      .err_o              (err_o)
  );

  p6_phy_tx_drv u_drv (
      .code_i(code),
      .rlm_i (1.0),
      .v_o   (tx_v_o)
  );

  assign ui_ps = (rate_o == 4'd0 ? 400.0 : 31.25) * (1.0 + far_ppm_i * 1.0e-6);

  p6_phy_rx_afe u_afe (
      .en_i        (1'b1),
      .track_i     (far_same_i),
      .ui_ps_i     (ui_ps),
      .ppm_i       (ppm_i - far_ppm_i),
      .start_i     (start_i),
      .phase_code_i(phase_code),
      .vga_i       (vga),
      .off_i       (adc_off_i),
      .trim_i      (offset),
      .clk_o       (rx_dsp_clk_o),
      .t_o         (rx_t_o),
      .v_i         (rx_v_i),
      .codes_o     (codes),
      .edge_neg_o  (edge_neg),
      .sig_o       (sig),
      .phase_o     (phase)
  );

  p6_prbs_pipe_chk u_chk (
      .rx_clk    (rx_clk),
      .rst_n     (reset_n_i),
      .en_i      (chk_en_i),
      .rate_i    (rate_o),
      .order_i   (order_i),
      .rx_data_i (rx_data),
      .rx_valid_i(rx_valid_o),
      .locked_o  (locked_o),
      .bits_o    (bits_o),
      .errors_o  (errors_o),
      .lost_o    (lost_o)
  );

endmodule
