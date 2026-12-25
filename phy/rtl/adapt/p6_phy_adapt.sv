// Tap adaptation of one Lane: sign-sign LMS for the 12 FFE taps and the DFE tap (phy_model.md §4).
//   tap[k] -= 2^-mu * sum over the block of sign(e[n]) * sign(x[n-k])       (limited to 8 bits)
//   d1     += 2^-mu * sum over the block of sign(e[n]) * sign(s[n-1])       (limited to +/-17)
// The taps live here, with 14 fraction bits. load_i puts in new values (start values, or taps kept from before).
// run_ffe_i and run_dfe_i start and freeze the two parts. They and mu_i travel with each result, so after a change the
// two results still in the pipeline end with the old setting. Wait 2 clocks between a freeze and load_i.
//
// Delay: the errors of block b change the taps for block b + 5 (RxDsp.latency = 4 in the Python model).
module p6_phy_adapt (
    input logic               clk,
    input logic               rst_n,
    input logic               run_ffe_i,
    input logic               run_dfe_i,
    input logic        [ 3:0] mu_i,                // 0 .. 14
    input logic               load_i,
    input logic signed [11:0][7:0] load_taps_i,
    input logic signed [ 5:0]      load_d1_i,

    input logic [31:0]              code_neg_i,    // sign of the ADC codes, 3 clocks before the decisions
    input logic [31:0][1:0]         level_i,       // from p6_phy_rx_dsp
    input logic signed [31:0][10:0] e_i,

    output logic signed [11:0][7:0] taps_o,
    output logic signed [ 5:0]      d1_o
);

  localparam int unsigned FRAC = 14;
  localparam logic signed [5:0] D1_MAX = 6'sd17;

  // ---------------- signs, lined up with the decisions ----------------
  logic [31:0] neg0_q, neg1_q, neg2_q;
  logic [10:0] neg_hist_q;                         // last 11 samples of the block before
  logic s_neg_last_q;
  logic [42:0] x_neg;                              // oldest in [0]; symbol n has its newest sample at [n + 11]
  logic [31:0] e_nz, e_neg, s1_neg;

  assign x_neg = {neg2_q, neg_hist_q};
  always_comb begin
    for (int n = 0; n < 32; n++) begin
      e_nz[n]   = e_i[n] != '0;
      e_neg[n]  = e_i[n][10];
      s1_neg[n] = n == 0 ? s_neg_last_q : !level_i[(n+31)%32][1];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      neg0_q       <= '0;
      neg1_q       <= '0;
      neg2_q       <= '0;
      neg_hist_q   <= '0;
      s_neg_last_q <= 1'b1;
    end else begin
      neg0_q       <= code_neg_i;
      neg1_q       <= neg0_q;
      neg2_q       <= neg1_q;
      neg_hist_q   <= neg2_q[31:21];
      s_neg_last_q <= !level_i[31][1];
    end
  end

  // ---------------- 13 correlations, in 4 groups of 8 symbols: [12] is the DFE tap ----------------
  logic signed [12:0][3:0][4:0] part, part_q;
  logic run_ffe_q, run_dfe_q;
  logic [3:0] mu_q;
  for (genvar k = 0; k < 13; k++) begin : g_tap
    logic [31:0] r_neg;
    if (k < 12) begin : g_ffe
      assign r_neg = x_neg[42-k-:32];
    end else begin : g_dfe
      assign r_neg = s1_neg;
    end
    for (genvar g = 0; g < 4; g++) begin : g_part
      p6_phy_lms_grad8 u_grad (
          .e_nz_i (e_nz[8*g+:8]),
          .e_neg_i(e_neg[8*g+:8]),
          .r_neg_i(r_neg[8*g+:8]),
          .sum_o  (part[k][g])
      );
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      part_q    <= '0;
      run_ffe_q <= 1'b0;
      run_dfe_q <= 1'b0;
      mu_q      <= '0;
    end else begin
      part_q    <= part;
      run_ffe_q <= run_ffe_i;
      run_dfe_q <= run_dfe_i;
      mu_q      <= mu_i;
    end
  end

  // ---------------- accumulators ----------------
  logic signed [12:0][21:0] acc_q, acc_d;
  always_comb begin
    logic signed [6:0] g;
    logic signed [21:0] step;
    logic signed [22:0] next;
    for (int k = 0; k < 13; k++) begin
      g = (7'($signed(part_q[k][0])) + 7'($signed(part_q[k][1])))
        + (7'($signed(part_q[k][2])) + 7'($signed(part_q[k][3])));
      step = (22'(g) <<< FRAC) >>> mu_q;           // exact: mu <= 14
      if (k < 12) begin
        next = 23'($signed(acc_q[k])) - 23'(step);
        acc_d[k] = next[22] != next[21] ? {next[22], {21{!next[22]}}} : next[21:0];
        if (!run_ffe_q) acc_d[k] = acc_q[k];
        if (load_i) acc_d[k] = {load_taps_i[k], 14'd0};
      end else begin
        next = 23'($signed(acc_q[k])) + 23'(step);
        if ($signed(next[22:FRAC]) > 9'(D1_MAX)) acc_d[k] = {8'(D1_MAX), 14'h3FFF};
        else if ($signed(next[22:FRAC]) < -9'(D1_MAX)) acc_d[k] = {-8'(D1_MAX), 14'd0};
        else acc_d[k] = next[21:0];
        if (!run_dfe_q) acc_d[k] = acc_q[k];
        if (load_i) begin
          acc_d[k] = {load_d1_i > D1_MAX ? 8'(D1_MAX) : load_d1_i < -D1_MAX ? -8'(D1_MAX) : 8'(load_d1_i), 14'd0};
        end
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      acc_q    <= '0;
      acc_q[3] <= {8'sd64, 14'd0};                 // main tap 1.0, all others 0
    end else begin
      acc_q <= acc_d;
    end
  end

  always_comb begin
    for (int k = 0; k < 12; k++) taps_o[k] = acc_q[k][21:14];
    d1_o = acc_q[12][19:14];
  end

endmodule
