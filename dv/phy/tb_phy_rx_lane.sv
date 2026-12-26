// Receiver lane bench, one Lane with two clocks: PRBS -> p6_phy_tx -> driver -> channel -> front end model -> p6_phy_rx
// -> PRBS checkers on the decisions and on the PIPE RxData. The receiver runs on the clock its own CDR makes.
// levels03_i: the generator sends each pair as 00 or 11 (levels 0 and 3 only, like TS0) for the first lock.
// With dump_i each block goes to the file +phy_dump, one line per RX clock:
//   "<phase code> <integ> <codes, hex> <edge signs, hex> <levels, hex> <z, hex> <time of the next block, UI> <det beta kp ki pam4>
//    <taps, hex> <d1> <vga> <run_ffe run_dfe mu>"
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
    input logic                    load_i,
    input logic                    run_ffe_i,
    input logic                    run_dfe_i,
    input logic                    run_agc_i,
    input logic        [ 3:0]      mu_i,
    input logic        [17:0]      agc_hi_i,
    input logic        [17:0]      agc_lo_i,
    input logic                    eye_start_i,
    input logic        [ 3:0]      eye_len_i,
    input logic        [ 6:0]      eye_off_i,
    input logic        [ 1:0]      det_i,
    input logic signed [ 4:0]      beta_i,
    input logic        [ 3:0]      kp_i,
    input logic        [ 3:0]      ki_i,
    input logic                    stable_i,

    input  logic        use_csr_i,
    input  logic        csr_clk,
    input  logic        csr_req_i,
    input  logic        csr_wr_i,
    input  logic [ 6:0] csr_addr_i,
    input  logic [31:0] csr_wdata_i,
    output logic        csr_ack_o,
    output logic [31:0] csr_rdata_o,

    input logic clear_i,
    input logic dump_i,
    input logic flush_i,

    output logic                    rx_dsp_clk_o,
    output logic                    rx_clk_o,
    output logic [79:0]             rx_data_o,
    output logic                    rx_valid_o,
    output logic signed [11:0][7:0] taps_o,
    output logic signed [ 5:0]      d1_o,
    output logic        [ 5:0]      vga_o,
    output logic        [17:0]      agc_level_o,
    output logic                    agc_settled_o,
    output logic                    eye_done_o,
    output logic        [ 2:0][9:0] eye_up_o,
    output logic        [ 2:0][9:0] eye_down_o,
    output logic        [33:0]      eye_mse_o,
    output logic        [20:0]      eye_near_o,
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

  // Settings of the receiver: from the inputs of the bench, or from the registers (use_csr_i)
  logic pam4, csr_pam4;
  logic load, csr_load;
  logic signed [11:0][7:0] taps, csr_taps;
  logic signed [5:0] d1, csr_d1;
  logic [5:0] vga, csr_vga;
  logic run_ffe, csr_run_ffe;
  logic run_dfe, csr_run_dfe;
  logic run_agc, csr_run_agc;
  logic [3:0] mu, csr_mu;
  logic [17:0] agc_hi, csr_agc_hi;
  logic [17:0] agc_lo, csr_agc_lo;
  logic eye_start, csr_eye_start;
  logic [3:0] eye_len, csr_eye_len;
  logic [6:0] eye_off, csr_eye_off;
  logic [1:0] det, csr_det;
  logic signed [4:0] beta, csr_beta;
  logic [3:0] kp, csr_kp;
  logic [3:0] ki, csr_ki;
  logic stable, csr_stable;
  logic [3:0] csr_ctle;
  logic signed [7:0] csr_offset;
  logic signed [27:0] eye_sum;
  logic signed [26:0] csr_freq;
  assign pam4 = use_csr_i ? csr_pam4 : pam4_i;
  assign load = use_csr_i ? csr_load : load_i;
  assign taps = use_csr_i ? csr_taps : taps_i;
  assign d1 = use_csr_i ? csr_d1 : d1_i;
  assign vga = use_csr_i ? csr_vga : vga_i;
  assign run_ffe = use_csr_i ? csr_run_ffe : run_ffe_i;
  assign run_dfe = use_csr_i ? csr_run_dfe : run_dfe_i;
  assign run_agc = use_csr_i ? csr_run_agc : run_agc_i;
  assign mu = use_csr_i ? csr_mu : mu_i;
  assign agc_hi = use_csr_i ? csr_agc_hi : agc_hi_i;
  assign agc_lo = use_csr_i ? csr_agc_lo : agc_lo_i;
  assign eye_start = use_csr_i ? csr_eye_start : eye_start_i;
  assign eye_len = use_csr_i ? csr_eye_len : eye_len_i;
  assign eye_off = use_csr_i ? csr_eye_off : eye_off_i;
  assign det = use_csr_i ? csr_det : det_i;
  assign beta = use_csr_i ? csr_beta : beta_i;
  assign kp = use_csr_i ? csr_kp : kp_i;
  assign ki = use_csr_i ? csr_ki : ki_i;
  assign stable = use_csr_i ? csr_stable : stable_i;
  // The CTLE setting is part of the table number: the last 4 bits of a table of a channel with CTLE
  int unsigned table_no;
  assign table_no = use_csr_i ? {table_i[31:4], csr_ctle} : table_i;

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
      .table_i  (table_no),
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
      .track_i     (1'b1),
      .ui_ps_i     (ui_ps_i),
      .ppm_i       (ppm_i),
      .start_i     (start),
      .phase_code_i(phase_code),
      .vga_i       (vga_o),
      .off_i       (0.0),
      .trim_i      (csr_offset),
      .clk_o       (rx_dsp_clk_o),
      .t_o         (rx_t),
      .v_i         (rx_v),
      .codes_o     (codes),
      .edge_neg_o  (edge_neg),
      /* verilator lint_off PINCONNECTEMPTY */
      .sig_o       (),
      /* verilator lint_on PINCONNECTEMPTY */
      .phase_o     (phase_o)
  );

  p6_phy_lane_csr u_csr (
      .clk          (csr_clk),
      .rst_n        (rst_n),
      .req_i        (csr_req_i),
      .wr_i         (csr_wr_i),
      .addr_i       (csr_addr_i),
      .wdata_i      (csr_wdata_i),
      .ack_o        (csr_ack_o),
      .rdata_o      (csr_rdata_o),
      .rx_clk       (rx_dsp_clk_o),
      .rx_rst_n     (rx_rst_n),
      .pam4_o(csr_pam4),
      .load_o(csr_load),
      .taps_o(csr_taps),
      .d1_o(csr_d1),
      .vga_o(csr_vga),
      .run_ffe_o(csr_run_ffe),
      .run_dfe_o(csr_run_dfe),
      .run_agc_o(csr_run_agc),
      .mu_o(csr_mu),
      .agc_hi_o(csr_agc_hi),
      .agc_lo_o(csr_agc_lo),
      .eye_start_o(csr_eye_start),
      .eye_len_o(csr_eye_len),
      .eye_off_o(csr_eye_off),
      .det_o(csr_det),
      .beta_o(csr_beta),
      .kp_o(csr_kp),
      .ki_o(csr_ki),
      .stable_o(csr_stable),
      .ctle_o(csr_ctle),
      .offset_o(csr_offset),
      .freq_o(csr_freq),
      .eye_done_i   (eye_done_o),
      .agc_settled_i(agc_settled_o),
      .taps_i       (taps_o),
      .d1_i         (d1_o),
      .vga_i        (vga_o),
      .phase_i      (phase_code),
      .agc_level_i  (agc_level_o),
      .integ_i      (integ_o),
      .eye_up_i     (eye_up_o),
      .eye_down_i   (eye_down_o),
      .eye_mse_i    (eye_mse_o),
      .eye_sum_i    (eye_sum),
      .eye_near_i   (eye_near_o),
      .pclk         (pclk),                    // the PIPE side is not used in this bench
      .prst_n       (rst_n),
      .cal_go_i     (1'b0),
      .train_start_i(1'b0),
      .eval_start_i (1'b0),
      .abort_i      (1'b0),
      .eval_i       (1'b0),
      .invalid_i    (1'b0),
      .in_progress_i(1'b0),
      .restricted_i (1'b0),
      .p0_i         (1'b0),
      .standby_i    (1'b0),
      .rx_idle_i    (1'b0),
      .rate_i       (4'd0),
      .far_fs_i     (6'd0),
      .far_lf_i     (6'd0),
      /* verilator lint_off PINCONNECTEMPTY */
      .cal_done_o   (),
      .train_done_o (),
      .fom_valid_o  (),
      .fom_o        ()
      /* verilator lint_on PINCONNECTEMPTY */
  );

  p6_phy_rx u_rx (
      .clk         (rx_dsp_clk_o),
      .rst_n       (rx_rst_n),
      .rate_i      (rate_i),
      .pam4_i      (pam4),
      .taps_i      (taps),
      .d1_i        (d1),
      .load_i      (load),
      .freq_i      (use_csr_i ? csr_freq : 27'sd0),
      .vga_i       (vga),
      .run_ffe_i   (run_ffe),
      .run_dfe_i   (run_dfe),
      .run_agc_i   (run_agc),
      .mu_i        (mu),
      .agc_hi_i    (agc_hi),
      .agc_lo_i    (agc_lo),
      .eye_start_i (eye_start),
      .eye_len_i   (eye_len),
      .eye_off_i   (eye_off),
      .taps_o      (taps_o),
      .d1_o        (d1_o),
      .vga_o       (vga_o),
      .agc_level_o (agc_level_o),
      .agc_settled_o(agc_settled_o),
      .eye_done_o  (eye_done_o),
      .eye_up_o    (eye_up_o),
      .eye_down_o  (eye_down_o),
      .eye_mse_o   (eye_mse_o),
      .eye_sum_o   (eye_sum),
      .eye_near_o  (eye_near_o),
      .det_i       (det),
      .beta_i      (beta),
      .kp_i        (kp),
      .ki_i        (ki),
      .stable_i    (stable),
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
      .pam4_i      (pam4),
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
      $fwrite(fd, " %0d %0d %0d %0d %0d", det, beta, kp, ki, pam4);
      $fwrite(fd, " %024x %0d %0d %0d %0d %0d\n", taps_o, d1_o, vga_o, run_ffe, run_dfe, mu);
    end
  end

endmodule
