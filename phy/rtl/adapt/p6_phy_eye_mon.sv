// Eye monitor of one Lane (phy_model.md §8). Over 2^len_i blocks of 32 symbols it finds, from the slicer input z:
//   up_o[i]    smallest distance of a sample above threshold i to that threshold  (i = 0..2: -64, 0, +64)
//   down_o[i]  smallest distance of a sample below it (z = threshold - 1 gives 1)
//              eye height i = up + down, as long as the decisions are right; NRZ uses only i = 1
//   mse_o      sum of e^2, e limited to +/-127
//   sum_o      sum of e, limited in the same way: its mean shows an offset of the ADC
//   near_o     number of samples closer than off_i to the nearest used threshold (a point of the error curve)
// start_i starts a measurement (again, if one is running); done_o is 1 from its end to the next start.
// A sample counts for the eye it is next to: levels 0 and 1 for eye 0, 1 and 2 for eye 1, 2 and 3 for eye 2.
module p6_phy_eye_mon (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     start_i,
    input  logic        [ 3:0]       len_i,       // 0 .. 15
    input  logic                     pam4_i,
    input  logic        [ 6:0]       off_i,
    input  logic        [31:0][ 1:0] level_i,
    input  logic signed [31:0][10:0] z_i,
    input  logic signed [31:0][10:0] e_i,
    output logic                     done_o,
    output logic        [ 2:0][ 9:0] up_o,
    output logic        [ 2:0][ 9:0] down_o,
    output logic        [33:0]       mse_o,
    output logic signed [27:0]       sum_o,
    output logic        [20:0]       near_o
);

  // ---------------- 4 groups of 8 symbols, registered ----------------
  logic [3:0][2:0][9:0] up8, up8_q, down8, down8_q;
  logic [3:0][16:0] sq8, sq8_q;
  logic [3:0][3:0] near8, near8_q;
  logic signed [3:0][10:0] sum8, sum8_q;
  logic run_q, valid_q, last_q;
  logic [15:0] cnt_q;

  for (genvar g = 0; g < 4; g++) begin : g_grp
    p6_phy_eye8 u_eye8 (
        .pam4_i (pam4_i),
        .off_i  (off_i),
        .level_i(level_i[8*g+:8]),
        .z_i    (z_i[8*g+:8]),
        .e_i    (e_i[8*g+:8]),
        .up_o   (up8[g]),
        .down_o (down8[g]),
        .sq_o   (sq8[g]),
        .sum_o  (sum8[g]),
        .near_o (near8[g])
    );
  end

  function automatic logic [9:0] min2(input logic [9:0] a, input logic [9:0] b);
    min2 = a < b ? a : b;
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      up8_q   <= '1;
      down8_q <= '1;
      sq8_q   <= '0;
      near8_q <= '0;
      sum8_q  <= '0;
      run_q   <= 1'b0;
      valid_q <= 1'b0;
      last_q  <= 1'b0;
      cnt_q   <= '0;
      done_o  <= 1'b0;
      up_o    <= '1;
      down_o  <= '1;
      mse_o   <= '0;
      sum_o   <= '0;
      near_o  <= '0;
    end else begin
      up8_q   <= up8;
      down8_q <= down8;
      sq8_q   <= sq8;
      near8_q <= near8;
      sum8_q  <= sum8;
      valid_q <= run_q && !start_i;
      last_q  <= run_q && cnt_q == '0;
      if (start_i) begin
        run_q  <= 1'b1;
        cnt_q  <= (16'd1 << len_i) - 16'd1;
        done_o <= 1'b0;
        up_o   <= '1;
        down_o <= '1;
        mse_o  <= '0;
        sum_o  <= '0;
        near_o <= '0;
      end else begin
        if (run_q) begin
          cnt_q <= cnt_q - 1'b1;
          run_q <= cnt_q != '0;
        end
        if (valid_q) begin
          for (int i = 0; i < 3; i++) begin
            up_o[i]   <= min2(up_o[i], min2(min2(up8_q[0][i], up8_q[1][i]), min2(up8_q[2][i], up8_q[3][i])));
            down_o[i] <= min2(down_o[i], min2(min2(down8_q[0][i], down8_q[1][i]), min2(down8_q[2][i], down8_q[3][i])));
          end
          mse_o  <= mse_o + ((34'(sq8_q[0]) + 34'(sq8_q[1])) + (34'(sq8_q[2]) + 34'(sq8_q[3])));
          sum_o  <= sum_o + ((28'($signed(sum8_q[0])) + 28'($signed(sum8_q[1])))
                              + (28'($signed(sum8_q[2])) + 28'($signed(sum8_q[3]))));
          near_o <= near_o + ((21'(near8_q[0]) + 21'(near8_q[1])) + (21'(near8_q[2]) + 21'(near8_q[3])));
          done_o <= last_q;
        end
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_eye_mon.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // f_n blocks are in the sums, of the 2^f_len that were asked for
  logic [15:0] f_n;
  logic [3:0] f_len;
  logic f_meas;                                   // a measurement was started since the reset
  logic [16:0] f_all;
  assign f_all = 17'd1 << f_len;
  // one block of the measurement, chosen freely (number f_pick), with its distances and errors
  logic [15:0] f_pick;
  always_ff @(posedge clk) f_pick <= f_pick;
  logic f_has;
  logic [2:0][9:0] f_up, f_down;
  function automatic logic [9:0] f_min4(input logic [3:0][2:0][9:0] x, input int i);
    f_min4 = x[0][i];
    for (int g = 1; g < 4; g++) if (x[g][i] < f_min4) f_min4 = x[g][i];
  endfunction
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_n    <= '0;
      f_len  <= '0;
      f_meas <= 1'b0;
      f_has  <= 1'b0;
      f_up   <= '1;
      f_down <= '1;
    end else if (start_i) begin
      f_n    <= '0;
      f_len  <= len_i;
      f_meas <= 1'b1;
      f_has  <= 1'b0;
    end else if (valid_q) begin
      f_n <= f_n + 16'd1;
      if (f_n == f_pick) begin
        f_has <= 1'b1;
        for (int i = 0; i < 3; i++) begin
          f_up[i]   <= f_min4(up8_q, i);
          f_down[i] <= f_min4(down8_q, i);
        end
      end
    end
  end

  // The results do not change after done_o, until the next start
  logic f_done, f_start, f_rst;
  logic [2:0][9:0] f_upq, f_downq;
  logic [33:0] f_mse;
  logic signed [27:0] f_sum;
  logic [20:0] f_near;
  always_ff @(posedge clk) begin
    f_rst   <= rst_n;
    f_done  <= done_o;
    f_start <= start_i;
    {f_upq, f_downq, f_mse, f_sum, f_near} <= {up_o, down_o, mse_o, sum_o, near_o};
  end

  always_comb begin
    if (rst_n) begin
      // exactly 2^len blocks, then done
      if (done_o) assert (f_meas && 17'(f_n) == f_all && !run_q && !valid_q);
      if (run_q) assert (f_meas && 17'(f_n) + 17'(valid_q) + 17'(cnt_q) + 17'd1 == f_all);
      if (valid_q) assert (f_meas && !done_o && last_q == !run_q);
      if (valid_q && !run_q) assert (17'(f_n) + 17'd1 == f_all);
      if (f_meas && !run_q && !valid_q) assert (done_o);          // it always ends
      if (!f_meas) assert (!run_q && !valid_q && !done_o);
      // no sum can overflow, for any length: at most 32 * 2^15 samples
      assert (17'(f_n) <= f_all);
      assert (36'(mse_o) <= 36'(f_n) * 36'd516128);               // 32 * 127^2 a block
      assert (33'($signed(sum_o)) <= $signed(33'(f_n) * 33'd4064)
              && 33'($signed(sum_o)) >= -$signed(33'(f_n) * 33'd4064));
      assert (near_o <= {f_n, 5'd0});
      for (int g = 0; g < 4; g++) begin
        assert (sq8_q[g] <= 17'd129032 && near8_q[g] <= 4'd8);
        assert ($signed(sum8_q[g]) <= 11'sd1016 && $signed(sum8_q[g]) >= -11'sd1016);
      end
      // every block counts for the smallest distances
      if (f_meas && f_n > f_pick) assert (f_has);
      if (f_has) for (int i = 0; i < 3; i++) assert (up_o[i] <= f_up[i] && down_o[i] <= f_down[i]);
    end
    if (rst_n && f_rst && f_past) begin
      if (f_start) assert (!done_o);
      if (f_done && !f_start) begin
        assert (done_o && up_o == f_upq && down_o == f_downq && mse_o == f_mse && sum_o == f_sum && near_o == f_near);
      end
    end
  end

  logic f_again;                                  // started again while one was running
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_again <= 1'b0;
    else if (start_i && run_q) f_again <= 1'b1;
  end
  always_ff @(posedge clk) if (rst_n && f_past) cover (done_o && f_again && f_len == 4'd2 && mse_o != '0 && f_has);

  // The sums and minima of exactly these blocks (from the results of the 4 groups)
  logic [39:0] f_tmse, f_tnear;
  logic signed [39:0] f_tsum;
  logic [2:0][9:0] f_mup, f_mdown;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      {f_tmse, f_tnear, f_tsum} <= '0;
      f_mup   <= '1;
      f_mdown <= '1;
    end else if (start_i) begin
      {f_tmse, f_tnear, f_tsum} <= '0;
      f_mup   <= '1;
      f_mdown <= '1;
    end else if (valid_q) begin
      f_tmse  <= f_tmse + 40'(sq8_q[0]) + 40'(sq8_q[1]) + 40'(sq8_q[2]) + 40'(sq8_q[3]);
      f_tnear <= f_tnear + 40'(near8_q[0]) + 40'(near8_q[1]) + 40'(near8_q[2]) + 40'(near8_q[3]);
      f_tsum  <= f_tsum + 40'($signed(sum8_q[0])) + 40'($signed(sum8_q[1]))
                 + 40'($signed(sum8_q[2])) + 40'($signed(sum8_q[3]));
      for (int i = 0; i < 3; i++) begin
        if (f_min4(up8_q, i) < f_mup[i]) f_mup[i] <= f_min4(up8_q, i);
        if (f_min4(down8_q, i) < f_mdown[i]) f_mdown[i] <= f_min4(down8_q, i);
      end
    end
  end
  always_comb begin
    if (rst_n) begin
      assert (40'(mse_o) == f_tmse && 40'(near_o) == f_tnear && 40'($signed(sum_o)) == f_tsum);
      assert (up_o == f_mup && down_o == f_mdown);
    end
  end
`endif

endmodule
