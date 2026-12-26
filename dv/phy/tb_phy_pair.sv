// Two PHYs, one Lane, connected by two wires. Each end has its own reference clock (ppm_i), its own MAC commands and its
// own registers. Array index e = the end; wire e goes from end e to end 1 - e, and its CTLE is that of the receiver.
module tb_phy_pair (
    input  logic        csr_clk,
    input  logic        rst_n,               // wires only
    input  logic [ 1:0] reset_n_i,
    input  real         ppm0_i,              // one input per end: cocotb cannot write one element of a real array
    input  real         ppm1_i,
    input  logic [ 3:0] power_down_i[2],
    input  logic [ 3:0] rate_i      [2],
    input  logic [ 4:0] pclk_rate_i [2],
    input  logic [ 4:0] pclk_sel_i  [2],
    output logic [ 4:0] pclk_cur_o  [2],
    input  logic [ 1:0] tx_detect_rx_i,
    input  logic [ 1:0] pclk_change_ack_i,
    input  logic [ 1:0] rx_standby_i,
    input  logic [ 1:0] tx_idle_i,
    output logic [ 1:0] pclk_o,
    output logic [ 1:0] pclk_change_ok_o,
    output logic [ 1:0] phy_status_o,
    output logic [ 2:0] rx_status_o [2],
    output logic [ 1:0] rx_elec_idle_o,
    output logic [ 1:0] rx_valid_o,
    input  logic [ 7:0] m2p_i       [2],
    output logic [ 7:0] p2m_o       [2],
    output logic [ 1:0] err_o,
    input  logic [ 4:0] order_i,
    input  logic [ 1:0] levels03_i,
    input  logic [ 1:0] chk_en_i,
    output logic [ 1:0] locked_o,
    output longint      bits_o      [2],
    output longint      errors_o    [2],
    output int          lost_o      [2],
    input  logic [ 1:0] csr_req_i,
    input  logic [ 1:0] csr_wr_i,
    input  logic [ 6:0] csr_addr_i  [2],
    input  logic [31:0] csr_wdata_i [2],
    output logic [ 1:0] csr_ack_o,
    output logic [31:0] csr_rdata_o [2],
    // the wires
    input  int unsigned seed_i,
    input  int unsigned channel_i,           // 0 none, 1 short, 2 medium, 3 long
    input  real         noise_i,
    input  real         rj_i,
    input  real         dj_i,
    input  real         adc_off0_i,          // offset of the ADC of each end, volts
    input  real         adc_off1_i,
    input  logic [ 1:0] receiver_i,          // a receiver at the far end of the transmitter of end e
    output logic [ 1:0] rx_dsp_clk_o
);

  real ppm[2], adc_off[2];
  assign adc_off[0] = adc_off0_i;
  assign adc_off[1] = adc_off1_i;
  assign ppm[0] = ppm0_i;
  assign ppm[1] = ppm1_i;

  logic [1:0] tx_clk, run;
  logic [3:0] rate[2], ctle[2];
  real tx_v[2][32], rx_t[2][64], rx_v[2][64], start[2], no_xt[64];
  longint tx_n[2];
  int unsigned table_no[2];

  always_comb for (int i = 0; i < 64; i++) no_xt[i] = 0.0;

  for (genvar e = 0; e < 2; e++) begin : g_end
    p6_phy_end u_end (
        .reset_n_i        (reset_n_i[e]),
        .ppm_i            (ppm[e]),
        .power_down_i     (power_down_i[e]),
        .rate_i           (rate_i[e]),
        .pclk_rate_i      (pclk_rate_i[e]),
        .pclk_sel_i       (pclk_sel_i[e]),
        .pclk_cur_o       (pclk_cur_o[e]),
        .tx_detect_rx_i   (tx_detect_rx_i[e]),
        .pclk_change_ack_i(pclk_change_ack_i[e]),
        .rx_standby_i     (rx_standby_i[e]),
        .tx_idle_i        (tx_idle_i[e]),
        .pclk_o           (pclk_o[e]),
        .pclk_change_ok_o (pclk_change_ok_o[e]),
        .phy_status_o     (phy_status_o[e]),
        .rx_status_o      (rx_status_o[e]),
        .rx_elec_idle_o   (rx_elec_idle_o[e]),
        .rx_valid_o       (rx_valid_o[e]),
        .m2p_i            (m2p_i[e]),
        .p2m_o            (p2m_o[e]),
        .err_o            (err_o[e]),
        .order_i          (order_i),
        .levels03_i       (levels03_i[e]),
        .chk_en_i         (chk_en_i[e]),
        .locked_o         (locked_o[e]),
        .bits_o           (bits_o[e]),
        .errors_o         (errors_o[e]),
        .lost_o           (lost_o[e]),
        .csr_clk          (csr_clk),
        .csr_req_i        (csr_req_i[e]),
        .csr_wr_i         (csr_wr_i[e]),
        .csr_addr_i       (csr_addr_i[e]),
        .csr_wdata_i      (csr_wdata_i[e]),
        .csr_ack_o        (csr_ack_o[e]),
        .csr_rdata_o      (csr_rdata_o[e]),
        .tx_clk_o         (tx_clk[e]),
        .tx_v_o           (tx_v[e]),
        .rate_o           (rate[e]),
        .rx_run_o         (run[e]),
        .rx_dsp_clk_o     (rx_dsp_clk_o[e]),
        .rx_t_o           (rx_t[e]),
        .rx_v_i           (rx_v[e]),
        .start_i          (start[e]),
        .far_same_i       (rate[e] == rate[1-e] && run == 2'b11),
        .far_ppm_i        (ppm[1-e]),
        .ctle_o           (ctle[e]),
        .adc_off_i        (adc_off[e]),
        .receiver_i       (receiver_i[e])
    );

    // The wire into end e: rate and level history of the far transmitter, CTLE of this receiver
    assign table_no[e] = ((rate[1-e] == 4'd0 ? 0 : rate[1-e] == 4'd4 ? 1 : 2) * 4 + channel_i) * 16
                         + (rate[e] == 4'd0 ? 0 : 32'(ctle[e]));
    assign start[e] = real'(tx_n[e]) - 256.0;
    /* verilator lint_off PINCONNECTEMPTY */
    p6_phy_channel #(
        .RX_SAMPLES(64)
    ) u_wire (
        .tx_clk   (tx_clk[1-e]),
        .rst_n    (rst_n),
        .tx_v_i   (tx_v[1-e]),
        .rx_clk   (rx_dsp_clk_o[e]),
        .rx_t_i   (rx_t[e]),
        .rx_v_o   (rx_v[e]),
        .clean_v_o(),
        .seed_i   (seed_i + 32'(e)),
        .table_i  (table_no[e]),
        .noise_i  (noise_i),
        .rj_i     (rj_i),
        .dj_i     (dj_i),
        .sj_amp_i (0.0),
        .sj_freq_i(0.0),
        .skew_i   (0.0),
        .invert_i (1'b0),
        .loss_i   (1'b0),
        .burst_i  (1'b0),
        .xt_i     (0.0),
        .xt_v_i   (no_xt),
        .tx_n_o   (tx_n[e])
    );
    /* verilator lint_on PINCONNECTEMPTY */
  end

endmodule
