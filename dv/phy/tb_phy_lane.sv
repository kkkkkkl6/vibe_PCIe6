// Lane bench, two Lanes: PRBS -> p6_phy_tx -> driver model -> channel model -> ideal receiver -> PRBS checker.
// The ideal receiver samples at a set phase, 128 UI behind the transmitter, and slices at a set level spacing. It has
// no equalizer and no CDR. All knobs are inputs, driven by the cocotb test. Lane 1 carries the same pattern as Lane 0,
// started later, and is the crosstalk source of Lane 0 (and the other way round).
// With dump_i the volts of Lane 0 go to the file +phy_dump: "T <32 volts sent>" and "R <first time> <32 volts>".
module tb_phy_lane (
    input logic       pclk,
    input logic       dsp_clk,
    input logic       rst_n,
    input logic [1:0] lane_rst_n,
    input logic [3:0] rate_i,
    input logic [4:0] order_i,
    input logic [3:0] tx_elec_idle_i,
    input logic [5:0] cm2_i,
    input logic [5:0] cm1_i,
    input logic [5:0] c0_i,
    input logic [5:0] cp1_i,

    input int unsigned seed_i,
    input int unsigned table_i,
    input real         rlm_i,
    input real         noise_i,
    input real         rj_i,
    input real         dj_i,
    input real         sj_amp_i,
    input real         sj_freq_i,
    input real         skew1_i,        // Lane 1 only
    input real         xt_i,
    input logic  [1:0] invert_i,
    input logic  [1:0] loss_i,
    input logic  [1:0] burst_i,
    input logic        swap_i,         // Lane reversal: receiver 0 is connected to Lane 1

    input real  phase_i,               // sampling time within the UI
    input real  ppm_i,                 // receiver period against transmitter period (the phase then drifts away)
    input real  unit_i,                // volts per symbol unit at the slicer
    input logic clear_i,
    input logic dump_i,
    input logic flush_i,               // any change writes the dump to disk

    output logic   [1:0] locked_o,
    output longint       symbols_o   [2],
    output longint       errors_o    [2],
    output longint       bit_errors_o[2],
    output int           lost_o      [2],
    output int           flow_errors_o       // gearbox overflow or underflow, both Lanes
);

  real tx_v[2][32], rx_t[2][32], rx_v[2][32], clean_v[2][32];
  longint tx_n[2];
  logic [63:0] level[2];
  logic [1:0] over, under;
  logic pam4;
  real drift_q;                         // phase from ppm_i

  assign pam4 = rate_i == 4'd5;

  for (genvar l = 0; l < 2; l++) begin : g_lane
    logic [79:0] tx_data;
    logic tx_data_valid;
    logic signed [31:0][7:0] code;

    p6_prbs_gen u_gen (
        .pclk           (pclk),
        .rst_n          (lane_rst_n[l]),
        .rate_i         (rate_i),
        .order_i        (order_i),
        .tx_data_o      (tx_data),
        .tx_data_valid_o(tx_data_valid)
    );

    p6_phy_tx u_tx (
        .pclk           (pclk),
        .prst_n         (rst_n),
        .rate_i         (rate_i),
        .tx_data_i      (tx_data),
        .tx_data_valid_i(tx_data_valid),
        .tx_elec_idle_i (tx_elec_idle_i),
        .overflow_o     (over[l]),
        .dsp_clk        (dsp_clk),
        .dsp_rst_n      (rst_n),
        .cm2_i          (cm2_i),
        .cm1_i          (cm1_i),
        .c0_i           (c0_i),
        .cp1_i          (cp1_i),
        .code_o         (code),
        .underflow_o    (under[l])
    );

    p6_phy_tx_drv u_drv (
        .code_i(code),
        .rlm_i (rlm_i),
        .v_o   (tx_v[l])
    );

    p6_phy_channel u_channel (
        .tx_clk   (dsp_clk),
        .rst_n    (rst_n),
        .tx_v_i   (tx_v[l]),
        .rx_clk   (dsp_clk),
        .rx_t_i   (rx_t[l]),
        .rx_v_o   (rx_v[l]),
        .clean_v_o(clean_v[l]),
        .seed_i   (seed_i + 32'(l)),
        .table_i  (table_i),
        .noise_i  (noise_i),
        .rj_i     (rj_i),
        .dj_i     (dj_i),
        .sj_amp_i (sj_amp_i),
        .sj_freq_i(sj_freq_i),
        .skew_i   (l == 0 ? 0.0 : skew1_i),
        .invert_i (invert_i[l]),
        .loss_i   (loss_i[l]),
        .burst_i  (burst_i[l]),
        .xt_i     (xt_i),
        .xt_v_i   (clean_v[1-l]),
        .tx_n_o   (tx_n[l])
    );

    always_comb begin
      for (int s = 0; s < 32; s++) begin
        rx_t[l][s] = real'(tx_n[l]) - 128.0 + phase_i + drift_q + real'(s) * (1.0 + ppm_i * 1.0e-6);
      end
    end

    // Slicer on the Lane this receiver is connected to
    always_comb begin
      real v;
      for (int s = 0; s < 32; s++) begin
        v = swap_i ? rx_v[1-l][s] : rx_v[l][s];
        if (!pam4) level[l][2*s+:2] = v >= 0.0 ? 2'd3 : 2'd0;
        else if (v >= 0.0) level[l][2*s+:2] = v >= 2.0 * unit_i ? 2'd3 : 2'd2;
        else level[l][2*s+:2] = v >= -2.0 * unit_i ? 2'd1 : 2'd0;
      end
    end

    p6_prbs_chk u_chk (
        .clk         (dsp_clk),
        .rst_n       (rst_n),
        .clear_i     (clear_i),
        .pam4_i      (pam4),
        .order_i     (order_i),
        .level_i     (level[l]),
        .locked_o    (locked_o[l]),
        .symbols_o   (symbols_o[l]),
        .errors_o    (errors_o[l]),
        .bit_errors_o(bit_errors_o[l]),
        .lost_o      (lost_o[l])
    );
  end

  always_ff @(posedge dsp_clk or negedge rst_n) begin
    if (!rst_n) flow_errors_o <= 0;
    else flow_errors_o <= flow_errors_o + $countones({over, under});
  end

  always_ff @(posedge dsp_clk or negedge rst_n) begin
    if (!rst_n) drift_q <= 0.0;
    else drift_q <= drift_q + 32.0 * ppm_i * 1.0e-6;
  end

  // ---------------- dump ----------------
  int fd;
  real t_q;
  initial begin
    string file;
    fd = 0;
    if ($value$plusargs("phy_dump=%s", file)) fd = $fopen(file, "w");
  end
  always @(flush_i) if (fd != 0) $fflush(fd);
  always @(posedge dsp_clk) t_q <= rx_t[0][0];
  always @(negedge dsp_clk) begin
    if (dump_i && fd != 0) begin
      $fwrite(fd, "T %0d", tx_n[0]);
      for (int s = 0; s < 32; s++) $fwrite(fd, " %.10e", tx_v[0][s]);
      $fwrite(fd, "\nR %.10f", t_q);
      for (int s = 0; s < 32; s++) $fwrite(fd, " %.10e", rx_v[0][s]);
      $fwrite(fd, "\n");
    end
  end

endmodule
