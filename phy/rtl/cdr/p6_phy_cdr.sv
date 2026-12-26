// Clock recovery of one Lane: phase detectors, loop filter, phase code (phy_model.md §5). One update per clock.
//   det_i 0  off: no new phase information, the loop keeps the frequency it has learned
//         1  bang-bang: signs of the data samples and of the edge samples half a UI before them (NRZ levels)
//         2  Mueller-Müller: sum of x[n] * s[n-1] - x[n-1] * s[n], minus beta/16 * sum of x[n] * s[n]
//         3  sign-sign: sum of sign(e[n]) * sign(s[n-1]) - sign(e[n-1]) * sign(s[n]); only with frozen taps
//   A positive result means "sample later".
//   integ += pd << ki (limited);  phase += (pd << kp) + (integ >> 8);  one step of 1/64 UI is 2^16
// The gains are taken together with each result, so a change of detector and gains never mixes old results with new
// gains. codes_i and edge_neg_i come from the ADC, the other samples from p6_phy_rx_dsp three clocks later.
// Loop delay: codes of clock b change phase_code_o in clock b + 6, seen by the ADC in block b + 7.
module p6_phy_cdr (
    input logic               clk,
    input logic               rst_n,
    input logic        [ 1:0] det_i,
    input logic signed [ 4:0] beta_i,
    input logic        [ 3:0] kp_i,
    input logic        [ 3:0] ki_i,
    input logic               load_i,            // take load_integ_i: a frequency learned before
    input logic signed [26:0] load_integ_i,

    input logic [31:0]             code_neg_i,   // sign of the ADC codes
    input logic [31:0]             edge_neg_i,   // sign of the edge samples
    input logic [31:0][1:0]        level_i,
    input logic signed [31:0][6:0]  x_i,
    input logic signed [31:0][10:0] e_i,

    output logic        [ 5:0] phase_code_o,
    output logic signed [26:0] integ_o           // frequency offset: 2^24 = 1 step per block = 488 ppm
);

  localparam logic signed [26:0] INTEG_MAX = 27'sh3FF_FFFF;

  // ---------------- bang-bang, delayed to line up with the decisions ----------------
  logic neg_last_q;
  logic signed [6:0] bb_d, bb_q, bb2_q, bb3_q;
  always_comb begin
    logic prev;
    bb_d = '0;
    prev = neg_last_q;
    for (int n = 0; n < 32; n++) begin
      if (code_neg_i[n] != prev) bb_d = edge_neg_i[n] == code_neg_i[n] ? bb_d - 7'sd1 : bb_d + 7'sd1;
      prev = code_neg_i[n];
    end
  end

  // ---------------- Mueller-Müller and sign-sign ----------------
  logic signed [6:0] x_last_q;
  logic signed [10:0] e_last_q;
  logic [1:0] level_last_q;
  logic signed [14:0] mm, xs;
  logic signed [7:0] ss;
  logic signed [19:0] bias;
  logic [32:0][1:0] level_w;                    // with the last symbol of the block before in [0]
  logic signed [32:0][6:0] x_w;
  logic signed [32:0][10:0] e_w;
  logic signed [7:0][11:0] mm4, xs4, mm4_q, xs4_q;
  logic signed [7:0][4:0] ss4, ss4_q;
  assign level_w = {level_i, level_last_q};
  assign x_w = {x_i, x_last_q};
  assign e_w = {e_i, e_last_q};

  for (genvar g = 0; g < 8; g++) begin : g_pd
    p6_phy_cdr_pd4 u_pd4 (
        .level_i(level_w[4*g+:5]),
        .x_i    (x_w[4*g+:5]),
        .e_i    (e_w[4*g+:5]),
        .mm_o   (mm4[g]),
        .xs_o   (xs4[g]),
        .ss_o   (ss4[g])
    );
  end

  // Pipeline stage: the partial sums with the settings of their clock
  logic signed [6:0] bb_s;
  logic [1:0] det_s;
  logic signed [4:0] beta_s;
  logic [3:0] kp_s, ki_s;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mm4_q  <= '0;
      xs4_q  <= '0;
      ss4_q  <= '0;
      bb_s   <= '0;
      det_s  <= '0;
      beta_s <= '0;
      kp_s   <= '0;
      ki_s   <= '0;
    end else begin
      mm4_q  <= mm4;
      xs4_q  <= xs4;
      ss4_q  <= ss4;
      bb_s   <= bb3_q;
      det_s  <= det_i;
      beta_s <= beta_i;
      kp_s   <= kp_i;
      ki_s   <= ki_i;
    end
  end

  // Sums of the 8 groups, as trees of 4 and 2
  logic signed [1:0][13:0] mm16, xs16;
  logic signed [1:0][6:0] ss16;
  for (genvar h = 0; h < 2; h++) begin : g_sum
    p6_phy_sum4 #(
        .W(12)
    ) u_mm (
        .a_i  (mm4_q[4*h+:4]),
        .sum_o(mm16[h])
    );
    p6_phy_sum4 #(
        .W(12)
    ) u_xs (
        .a_i  (xs4_q[4*h+:4]),
        .sum_o(xs16[h])
    );
    p6_phy_sum4 #(
        .W(5)
    ) u_ss (
        .a_i  (ss4_q[4*h+:4]),
        .sum_o(ss16[h])
    );
  end
  assign mm = 15'($signed(mm16[0])) + 15'($signed(mm16[1]));
  assign xs = 15'($signed(xs16[0])) + 15'($signed(xs16[1]));
  assign ss = 8'($signed(ss16[0])) + 8'($signed(ss16[1]));

  p6_phy_mul #(
      .AW(15),
      .BW(5)
  ) u_bias (
      .a_i(xs),
      .b_i(beta_s),
      .p_o(bias)
  );

  // ---------------- detector result with its gains ----------------
  logic signed [15:0] pd_d, pd_q;
  logic [3:0] kp_q, ki_q;
  always_comb begin
    unique case (det_s)
      2'd0: pd_d = '0;
      2'd1: pd_d = 16'(bb_s);
      2'd2: pd_d = 16'(mm) - 16'(bias >>> 4);
      default: pd_d = 16'(ss);
    endcase
  end

  // ---------------- loop filter ----------------
  /* verilator lint_off UNUSEDSIGNAL */  // the phase counts modulo 1 UI
  logic signed [31:0] kp_term;
  /* verilator lint_on UNUSEDSIGNAL */
  logic signed [31:0] ki_term, integ_sum;
  logic signed [26:0] integ_q, integ_d;
  logic [21:0] phase_q, phase_d;
  assign kp_term   = 32'(pd_q) <<< kp_q;
  assign ki_term   = 32'(pd_q) <<< ki_q;
  assign integ_sum = 32'(integ_q) + ki_term;
  assign integ_d   = integ_sum > 32'(INTEG_MAX) ? INTEG_MAX :
                     integ_sum < -32'(INTEG_MAX) - 32'sd1 ? -INTEG_MAX - 27'sd1 : integ_sum[26:0];
  assign phase_d   = phase_q + kp_term[21:0] + 22'(integ_d >>> 8);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      neg_last_q   <= 1'b0;
      bb_q         <= '0;
      bb2_q        <= '0;
      bb3_q        <= '0;
      x_last_q     <= 7'sd1;
      e_last_q     <= 11'sd1;
      level_last_q <= 2'd2;
      pd_q         <= '0;
      kp_q         <= '0;
      ki_q         <= '0;
      integ_q      <= '0;
      phase_q      <= '0;
    end else begin
      neg_last_q   <= code_neg_i[31];
      bb_q         <= bb_d;
      bb2_q        <= bb_q;
      bb3_q        <= bb2_q;
      x_last_q     <= x_i[31];
      e_last_q     <= e_i[31];
      level_last_q <= level_i[31];
      pd_q         <= pd_d;
      kp_q         <= kp_s;
      ki_q         <= ki_s;
      integ_q      <= load_i ? load_integ_i : integ_d;
      phase_q      <= phase_d;
    end
  end

  assign phase_code_o = phase_q[21:16];
  assign integ_o = integ_q;

`ifdef P6_CHECKS
  // The interpolator turns by the shorter way, so one update must stay below half a turn.
  logic signed [31:0] move;
  assign move = kp_term + 32'(integ_d >>> 8);
  a_move : assert property (@(posedge clk) disable iff (!rst_n) move < 32'sd31 * 65536 && move > -32'sd31 * 65536);
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_cdr.sby); the phase detector sums (p6_phy_cdr_pd4) are free inputs ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // Two clocks of history of the settings; f_age: clocks since the reset, up to 3
  logic [1:0] f_age;
  logic [1:0] f_det1, f_det2;
  logic [3:0] f_kp1, f_kp2, f_ki1, f_ki2;
  logic f_load;
  logic signed [26:0] f_load_integ, f_integ;
  logic [21:0] f_phase;
  logic signed [15:0] f_pd;
  logic [3:0] f_kp, f_ki;
  logic signed [14:0] f_mm;
  logic signed [19:0] f_bias;
  logic signed [6:0] f_bb;
  logic signed [7:0] f_ss;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_age <= '0;
    else if (f_age != '1) f_age <= f_age + 2'd1;
  end
  always_ff @(posedge clk) begin
    {f_det2, f_det1} <= {f_det1, det_i};
    {f_kp2, f_kp1}   <= {f_kp1, kp_i};
    {f_ki2, f_ki1}   <= {f_ki1, ki_i};
    f_load       <= load_i;
    f_load_integ <= load_integ_i;
    {f_integ, f_phase} <= {integ_q, phase_q};
    {f_pd, f_kp, f_ki} <= {pd_q, kp_q, ki_q};
    {f_mm, f_bias, f_bb, f_ss} <= {mm, bias, bb_s, ss};
  end

  // Exact arithmetic, wide enough for everything
  logic signed [47:0] f_want, f_move;
  always_comb begin
    f_want = 48'(f_integ) + (48'(f_pd) <<< f_ki);
    if (f_want > 48'sd67108863) f_want = 48'sd67108863;            // 2^26 - 1
    if (f_want < -48'sd67108864) f_want = -48'sd67108864;
    f_move = 48'(f_phase) + (48'(f_pd) <<< f_kp) + (f_want >>> 8);
  end

  always_comb begin
    if (rst_n && f_age != '0) begin
      // the frequency is limited, never wraps; a load wins over the update
      assert (integ_o == (f_load ? f_load_integ : f_want[26:0]));
      // the phase is the exact sum modulo 1 UI (64 steps of 2^16)
      assert (phase_q == f_move[21:0] && phase_code_o == f_move[21:16]);
    end
    if (rst_n && f_age >= 2'd2) begin
      // a result travels with the gains and the detector of its clock
      assert (kp_q == f_kp2 && ki_q == f_ki2);
      if (f_det2 == 2'd0) assert (pd_q == '0);
      if (f_det2 == 2'd1) assert (pd_q == 16'(f_bb));
      if (f_det2 == 2'd3) assert (pd_q == 16'(f_ss));
      if (f_det2 == 2'd2) assert (32'(pd_q) == 32'(f_mm) - (32'(f_bias) >>> 4));    // no overflow for any beta
    end
    if (rst_n && f_age == 2'd1) assert (kp_q == '0 && ki_q == '0);
  end
  // Detector off: the frequency learned before stays, and the phase goes on with it
  logic f_off;
  always_ff @(posedge clk) f_off <= f_age >= 2'd2 && f_det2 == 2'd0 && !load_i;
  always_comb begin
    if (rst_n && f_age == 2'd3 && f_off) assert (integ_o == f_integ && phase_q == f_phase + 22'(f_integ >>> 8));
    if (rst_n && f_age >= 2'd1) assert (det_s == f_det1 && kp_s == f_kp1 && ki_s == f_ki1);
  end

  always_ff @(posedge clk) begin
    if (rst_n && f_age == 2'd3) begin
      cover (integ_o == 27'sh3FF_FFFF && !f_load && f_integ != integ_o);
      cover (f_off && integ_o != '0);
      cover (f_phase[21:16] == 6'd63 && phase_code_o == 6'd0);
    end
  end

  // The sums over the block, from the results of the 8 groups
  logic signed [31:0] f_smm, f_sxs, f_sss;
  always_comb begin
    {f_smm, f_sxs, f_sss} = '0;
    for (int g = 0; g < 8; g++) begin
      f_smm = f_smm + 32'($signed(mm4_q[g]));
      f_sxs = f_sxs + 32'($signed(xs4_q[g]));
      f_sss = f_sss + 32'($signed(ss4_q[g]));
    end
    if (rst_n) assert (32'(mm) == f_smm && 32'(xs) == f_sxs && 32'(ss) == f_sss);
    if (rst_n) assert (32'(bias) == 32'(xs) * 32'(beta_s));
  end
`endif

endmodule
