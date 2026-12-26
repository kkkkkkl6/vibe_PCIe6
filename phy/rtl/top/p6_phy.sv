// PHY top: NL Lanes and the shared PIPE handshakes. The analog parts (PLL, phase interpolators, drivers, front ends,
// squelch and receiver detection) are outside: models in simulation (phy/model).
// Registers: one bus for all Lanes, Lane number in csr_addr_i[7 +: ...], register in csr_addr_i[6:0].
module p6_phy #(
    parameter int unsigned NL = 1,
    localparam int unsigned LW = NL > 1 ? $clog2(NL) : 1
) (
    // PIPE, shared
    input  logic            pclk,
    input  logic            reset_n_i,                  // Reset#, asynchronous
    input  logic [3:0]      power_down_i,
    input  logic [3:0]      rate_i,
    input  logic [4:0]      pclk_rate_i,
    input  logic            tx_detect_rx_i,
    input  logic            pclk_change_ack_i,
    output logic            pclk_change_ok_o,
    output logic            phy_status_o,
    // PIPE, per Lane
    input  logic [NL-1:0][79:0] tx_data_i,
    input  logic [NL-1:0]       tx_data_valid_i,
    input  logic [NL-1:0][3:0]  tx_elec_idle_i,
    input  logic [NL-1:0]       rx_standby_i,
    input  logic [NL-1:0][7:0]  m2p_i,
    output logic [NL-1:0][7:0]  p2m_o,
    output logic [NL-1:0]       rx_clk_o,
    output logic [NL-1:0][79:0] rx_data_o,
    output logic [NL-1:0]       rx_valid_o,
    output logic [NL-1:0]       rx_elec_idle_o,
    output logic [NL-1:0][2:0]  rx_status_o,
    output logic [NL-1:0]       rx_standby_status_o,

    // analog, shared
    input  logic            tx_clk,                     // TX DSP clock for rate_o
    input  logic            pll_lock_i,
    output logic [3:0]      rate_o,                     // the rate in effect
    output logic            rxdet_go_o,
    input  logic            rxdet_done_i,
    input  logic [NL-1:0]   rxdet_i,
    // analog, per Lane
    output logic signed [NL-1:0][31:0][7:0] tx_code_o,
    input  logic        [NL-1:0]            rx_dsp_clk,
    input  logic signed [NL-1:0][31:0][5:0] rx_codes_i,
    input  logic        [NL-1:0][31:0]      rx_edge_neg_i,
    input  logic        [NL-1:0]            rx_sig_i,
    output logic        [NL-1:0]            rx_en_o,
    output logic        [NL-1:0][5:0]       rx_phase_o,
    output logic        [NL-1:0][5:0]       rx_vga_o,
    output logic        [NL-1:0][3:0]       rx_ctle_o,
    output logic signed [NL-1:0][7:0]       rx_offset_o,

    // registers
    input  logic            csr_clk,
    input  logic            csr_req_i,
    input  logic            csr_wr_i,
    input  logic [LW+6:0]   csr_addr_i,
    input  logic [31:0]     csr_wdata_i,
    output logic            csr_ack_o,
    output logic [31:0]     csr_rdata_o,

    output logic            err_o                       // pulse: the MAC broke a rule of the PIPE interface
);

  logic prst_n, csr_rst_n, dp_rst_n, p0, new_rate, limits_go, cal_go, ctl_err, p2;
  logic [NL-1:0] abort;
  logic [NL-1:0] bus_busy, cal_done, cal_got_q, lane_err, csr_ack;
  logic [NL-1:0][31:0] csr_rdata;
  logic all_cal, waiting_q;

  p6_rst_sync u_prst (
      .clk    (pclk),
      .rst_n_i(reset_n_i),
      .rst_n_o(prst_n)
  );
  p6_rst_sync u_csr_rst (
      .clk    (csr_clk),
      .rst_n_i(reset_n_i),
      .rst_n_o(csr_rst_n)
  );

  // The calibration has ended when every Lane has said so.
  assign all_cal = waiting_q && (cal_got_q | cal_done) == '1;
  always_ff @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      cal_got_q <= '0;
      waiting_q <= 1'b0;
    end else begin
      waiting_q <= cal_go || (waiting_q && !all_cal);
      cal_got_q <= cal_go || all_cal ? '0 : cal_got_q | cal_done;
    end
  end

  p6_phy_ctrl #(
      .NL(NL)
  ) u_ctrl (
      .clk                (pclk),
      .rst_n              (prst_n),
      .power_down_i       (power_down_i),
      .rate_i             (rate_i),
      .pclk_rate_i        (pclk_rate_i),
      .tx_detect_rx_i     (tx_detect_rx_i),
      .rx_standby_i       (rx_standby_i),
      .pclk_change_ack_i  (pclk_change_ack_i),
      .phy_status_o       (phy_status_o),
      .rx_status_o        (rx_status_o),
      .pclk_change_ok_o   (pclk_change_ok_o),
      .rx_standby_status_o(rx_standby_status_o),
      .rate_o             (rate_o),
      .p0_o               (p0),
      .dp_rst_n_o         (dp_rst_n),
      .new_rate_o         (new_rate),
      .limits_go_o        (limits_go),
      .bus_busy_i         (|bus_busy),
      .cal_go_o           (cal_go),
      .cal_done_i         (all_cal),
      .pll_lock_i         (pll_lock_i),
      .rxdet_go_o         (rxdet_go_o),
      .rxdet_done_i       (rxdet_done_i),
      .rxdet_i            (rxdet_i),
      .abort_o            (abort),
      .err_o              (ctl_err)
  );
  assign p2 = power_down_i == 4'd3;

  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    logic sel;
    if (NL > 1) begin : g_sel
      assign sel = csr_addr_i[7+:LW] == LW'(l);
    end else begin : g_one
      assign sel = !csr_addr_i[7];
    end
    p6_phy_lane u_lane (
        .pclk           (pclk),
        .prst_n         (prst_n),
        .dp_rst_n_i     (dp_rst_n),
        .rate_i         (rate_o),
        .p0_i           (p0),
        .p2_i           (p2),
        .new_rate_i     (new_rate),
        .limits_go_i    (limits_go),
        .cal_go_i       (cal_go),
        .abort_i        (abort[l]),
        .cal_done_o     (cal_done[l]),
        .bus_busy_o     (bus_busy[l]),
        .err_o          (lane_err[l]),
        .tx_data_i      (tx_data_i[l]),
        .tx_data_valid_i(tx_data_valid_i[l]),
        .tx_elec_idle_i (tx_elec_idle_i[l]),
        .rx_standby_i   (rx_standby_i[l]),
        .m2p_i          (m2p_i[l]),
        .p2m_o          (p2m_o[l]),
        .rx_clk_o       (rx_clk_o[l]),
        .rx_data_o      (rx_data_o[l]),
        .rx_valid_o     (rx_valid_o[l]),
        .rx_elec_idle_o (rx_elec_idle_o[l]),
        .tx_clk         (tx_clk),
        .tx_code_o      (tx_code_o[l]),
        .rx_dsp_clk     (rx_dsp_clk[l]),
        .rx_codes_i     (rx_codes_i[l]),
        .rx_edge_neg_i  (rx_edge_neg_i[l]),
        .rx_sig_i       (rx_sig_i[l]),
        .rx_en_o        (rx_en_o[l]),
        .rx_phase_o     (rx_phase_o[l]),
        .rx_vga_o       (rx_vga_o[l]),
        .rx_ctle_o      (rx_ctle_o[l]),
        .rx_offset_o    (rx_offset_o[l]),
        .csr_clk        (csr_clk),
        .csr_rst_n      (csr_rst_n),
        .csr_req_i      (csr_req_i && sel),
        .csr_wr_i       (csr_wr_i),
        .csr_addr_i     (csr_addr_i[6:0]),
        .csr_wdata_i    (csr_wdata_i),
        .csr_ack_o      (csr_ack[l]),
        .csr_rdata_o    (csr_rdata[l])
    );
  end

  assign csr_ack_o = |csr_ack;
  always_comb begin
    csr_rdata_o = '0;
    for (int l = 0; l < int'(NL); l++) if (csr_ack[l]) csr_rdata_o = csr_rdata_o | csr_rdata[l];
  end
  assign err_o = ctl_err || (|lane_err);

endmodule
