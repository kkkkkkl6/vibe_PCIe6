// Receiver lane bench, one Lane with two clocks: PRBS -> p6_phy_tx -> driver -> channel -> front end model -> p6_phy_rx
// -> PRBS checkers on the decisions and on the PIPE RxData. The receiver runs on the clock its own CDR makes.
// levels03_i: the generator sends each pair as 00 or 11 (levels 0 and 3 only, like TS0) for the first lock.
// With dump_i each block goes to the file +phy_dump, one line per RX clock:
//   "<phase code> <integ> <codes, hex> <edge signs, hex> <levels, hex> <z, hex> <time of the next block, UI> <det beta kp ki pam4>"
module tb_phy_rx_lane (
    input logic       pclk,
    input logic       dsp_clk,
    input logic       rst_n,
    input logic       rx_rst_n,
    input logic       rx_en_i,
    input logic [3:0] rate_i,
    input logic [4:0] order_i,
    input logic       levels03_i,
    input logic [5:0] cm2_i,
    input logic [5:0] cm1_i,
    input logic [5:0] c0_i,
    input logic [5:0] cp1_i,

    input int unsigned seed_i,
    input int unsigned table_i,
    input real         ui_ps_i,
    input real         ppm_i,
    input real         noise_i,
    input real         rj_i,
    input real         dj_i,
    input real         sj_amp_i,
    input real         sj_freq_i,
    input logic        loss_i,

    input logic        [ 5:0]      vga_i,
    input logic                    pam4_i,
    input logic signed [11:0][7:0] taps_i,
    input logic signed [ 5:0]      d1_i,
    input logic        [ 1:0]      det_i,
    input logic signed [ 4:0]      beta_i,
    input logic        [ 3:0]      kp_i,
    input logic        [ 3:0]      ki_i,
    input logic                    stable_i,

    input logic clear_i,
    input logic dump_i,
    input logic flush_i,

    output logic                    rx_dsp_clk_o,
    output logic                    rx_clk_o,
    output logic [79:0]             rx_data_o,
    output logic                    rx_valid_o,
    output logic                    locked_o,
    output longint                  symbols_o,
    output longint                  errors_o,
    output longint                  bit_errors_o,
    output int                      lost_o,
    output logic                    pipe_locked_o,
    output longint                  pipe_bits_o,
    output longint                  pipe_errors_o,
    output logic signed [26:0]      integ_o,
    output real                     phase_o,
    output int                      flow_errors_o
);

  logic [79:0] gen_data, tx_data;
  logic tx_data_valid, over, under;
  logic signed [31:0][7:0] code;
  real tx_v[32], rx_t[64], rx_v[64], no_xt[64], start;
  longint tx_n;
  logic signed [31:0][5:0] codes;
  logic [31:0] edge_neg;
  logic [5:0] phase_code;
  logic [31:0][1:0] level;
  logic signed [31:0][10:0] z;

  p6_prbs_gen u_gen (
      .pclk           (pclk),
      .rst_n          (rst_n),
      .rate_i         (rate_i),
      .order_i        (order_i),
      .tx_data_o      (gen_data),
      .tx_data_valid_o(tx_data_valid)
  );

  always_comb begin
    tx_data = gen_data;
    if (levels03_i) for (int i = 0; i < 80; i += 2) if (i % 10 < 8) tx_data[i] = gen_data[i+1];
    for (int i = 0; i < 64; i++) no_xt[i] = 0.0;
  end

  p6_phy_tx u_tx (
      .pclk           (pclk),
      .prst_n         (rst_n),
      .rate_i         (rate_i),
      .tx_data_i      (tx_data),
      .tx_data_valid_i(tx_data_valid),
      .tx_elec_idle_i (4'd0),
      .overflow_o     (over),
      .dsp_clk        (dsp_clk),
      .dsp_rst_n      (rst_n),
      .cm2_i          (cm2_i),
      .cm1_i          (cm1_i),
      .c0_i           (c0_i),
      .cp1_i          (cp1_i),
      .code_o         (code),
      .underflow_o    (under)
  );

  p6_phy_tx_drv u_drv (
      .code_i(code),
      .rlm_i (1.0),
      .v_o   (tx_v)
  );

  p6_phy_channel #(
      .RX_SAMPLES(64)
  ) u_channel (
      .tx_clk   (dsp_clk),
      .rst_n    (rst_n),
      .tx_v_i   (tx_v),
      .rx_clk   (rx_dsp_clk_o),
      .rx_t_i   (rx_t),
      .rx_v_o   (rx_v),
      /* verilator lint_off PINCONNECTEMPTY */
      .clean_v_o(),
      /* verilator lint_on PINCONNECTEMPTY */
      .seed_i   (seed_i),
      .table_i  (table_i),
      .noise_i  (noise_i),
      .rj_i     (rj_i),
      .dj_i     (dj_i),
      .sj_amp_i (sj_amp_i),
      .sj_freq_i(sj_freq_i),
      .skew_i   (0.0),
      .invert_i (1'b0),
      .loss_i   (loss_i),
      .burst_i  (1'b0),
      .xt_i     (0.0),
      .xt_v_i   (no_xt),
      .tx_n_o   (tx_n)
  );

  assign start = real'(tx_n) - 256.0;

  p6_phy_rx_afe u_afe (
      .en_i        (rx_en_i),
      .ui_ps_i     (ui_ps_i),
      .ppm_i       (ppm_i),
      .start_i     (start),
      .phase_code_i(phase_code),
      .vga_i       (vga_i),
      .off_i       (0.0),
      .clk_o       (rx_dsp_clk_o),
      .t_o         (rx_t),
      .v_i         (rx_v),
      .codes_o     (codes),
      .edge_neg_o  (edge_neg),
      .phase_o     (phase_o)
  );

  p6_phy_rx u_rx (
      .clk         (rx_dsp_clk_o),
      .rst_n       (rx_rst_n),
      .rate_i      (rate_i),
      .pam4_i      (pam4_i),
      .taps_i      (taps_i),
      .d1_i        (d1_i),
      .det_i       (det_i),
      .beta_i      (beta_i),
      .kp_i        (kp_i),
      .ki_i        (ki_i),
      .stable_i    (stable_i),
      .codes_i     (codes),
      .edge_neg_i  (edge_neg),
      .phase_code_o(phase_code),
      .integ_o     (integ_o),
      .level_o     (level),
      .z_o         (z),
      .rx_clk_o    (rx_clk_o),
      .rx_data_o   (rx_data_o),
      .rx_valid_o  (rx_valid_o)
  );

  p6_prbs_chk u_chk (
      .clk         (rx_dsp_clk_o),
      .rst_n       (rx_rst_n),
      .clear_i     (clear_i),
      .pam4_i      (pam4_i),
      .order_i     (order_i),
      .level_i     (level),
      .locked_o    (locked_o),
      .symbols_o   (symbols_o),
      .errors_o    (errors_o),
      .bit_errors_o(bit_errors_o),
      .lost_o      (lost_o)
  );

  // ---------------- what the MAC sees: PRBS check on RxData ----------------
  logic [30:0] h_q, h_d;
  int perr, good_q;
  always_comb begin
    logic want;
    h_d = h_q;
    perr = 0;
    want = 1'b0;
    for (int i = 0; i < 80; i++) begin
      if (rate_i == 4'd0 || i % 10 < 8) begin
        want = order_i == 5'd7 ? h_d[6] ^ h_d[5] : order_i == 5'd15 ? h_d[14] ^ h_d[13] : h_d[30] ^ h_d[27];
        if (want != rx_data_o[i]) perr = perr + 1;
        h_d = {h_d[29:0], pipe_locked_o ? want : rx_data_o[i]};
      end else if (rx_data_o[i]) begin
        perr = perr + 1;                       // reserved bits are 0
      end
    end
  end
  always_ff @(posedge rx_clk_o or negedge rx_rst_n) begin
    if (!rx_rst_n) begin
      h_q <= '0;
      good_q <= 0;
      pipe_locked_o <= 1'b0;
      pipe_bits_o <= 0;
      pipe_errors_o <= 0;
    end else if (!rx_valid_o || levels03_i) begin
      pipe_locked_o <= 1'b0;
      good_q <= 0;
    end else begin
      h_q <= h_d;
      good_q <= perr == 0 && h_d != '0 ? good_q + 1 : 0;
      if (good_q >= 8) pipe_locked_o <= 1'b1;
      if (pipe_locked_o) begin
        pipe_bits_o <= pipe_bits_o + (rate_i == 4'd0 ? 80 : 64);
        pipe_errors_o <= pipe_errors_o + longint'(perr);
      end
    end
  end

  always_ff @(posedge dsp_clk or negedge rst_n) begin
    if (!rst_n) flow_errors_o <= 0;
    else flow_errors_o <= flow_errors_o + $countones({over, under});
  end

  // ---------------- dump ----------------
  int fd;
  initial begin
    string file;
    fd = 0;
    if ($value$plusargs("phy_dump=%s", file)) fd = $fopen(file, "w");
  end
  always @(flush_i) if (fd != 0) $fflush(fd);
  always @(negedge rx_dsp_clk_o) begin
    if (dump_i && fd != 0) begin
      $fwrite(fd, "%0d %0d %048x %08x %016x %088x %.9f", phase_code, integ_o, codes, edge_neg, level, z, rx_t[0]);
      $fwrite(fd, " %0d %0d %0d %0d %0d\n", det_i, beta_i, kp_i, ki_i, pam4_i);
    end
  end

endmodule
