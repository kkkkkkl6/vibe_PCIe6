// Eye monitor of one Lane (phy_model.md §8). Over 2^len_i blocks of 32 symbols it finds, from the slicer input z:
//   up_o[i]    smallest distance of a sample above threshold i to that threshold  (i = 0..2: -64, 0, +64)
//   down_o[i]  smallest distance of a sample below it (z = threshold - 1 gives 1)
//              eye height i = up + down, as long as the decisions are right; NRZ uses only i = 1
//   mse_o      sum of e^2, e limited to +/-127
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
    output logic        [20:0]       near_o
);

  // ---------------- 4 groups of 8 symbols, registered ----------------
  logic [3:0][2:0][9:0] up8, up8_q, down8, down8_q;
  logic [3:0][16:0] sq8, sq8_q;
  logic [3:0][3:0] near8, near8_q;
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
      run_q   <= 1'b0;
      valid_q <= 1'b0;
      last_q  <= 1'b0;
      cnt_q   <= '0;
      done_o  <= 1'b0;
      up_o    <= '1;
      down_o  <= '1;
      mse_o   <= '0;
      near_o  <= '0;
    end else begin
      up8_q   <= up8;
      down8_q <= down8;
      sq8_q   <= sq8;
      near8_q <= near8;
      valid_q <= run_q && !start_i;
      last_q  <= run_q && cnt_q == '0;
      if (start_i) begin
        run_q  <= 1'b1;
        cnt_q  <= (16'd1 << len_i) - 16'd1;
        done_o <= 1'b0;
        up_o   <= '1;
        down_o <= '1;
        mse_o  <= '0;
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
          near_o <= near_o + ((21'(near8_q[0]) + 21'(near8_q[1])) + (21'(near8_q[2]) + 21'(near8_q[3])));
          done_o <= last_q;
        end
      end
    end
  end

endmodule
