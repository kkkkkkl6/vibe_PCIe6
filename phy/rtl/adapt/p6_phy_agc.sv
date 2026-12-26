// VGA gain loop of one Lane (phy_model.md §6). Measures the sum of |x| over WINDOW blocks; above hi_i the gain goes one
// code down, below lo_i one code up (0.5 dB per code). After a step one block group is left out, so that samples taken
// with the old gain do not count. settled_o: the last window needed no step.
//   run_i = 0 holds the code. load_i sets it.
module p6_phy_agc #(
    parameter int unsigned WINDOW = 64
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    run_i,
    input  logic                    load_i,
    input  logic        [ 5:0]      load_vga_i,
    input  logic        [17:0]      hi_i,
    input  logic        [17:0]      lo_i,
    input  logic signed [31:0][5:0] codes_i,
    output logic        [ 5:0]      vga_o,
    output logic        [17:0]      level_o,      // sum of the last window
    output logic                    settled_o
);

  localparam int unsigned CW = $clog2(WINDOW);

  // |x| = |2 * code + 1| = 2 * m + 1 with m = code or ~code (5 bits): sum over 32 = 2 * sum(m) + 32
  logic [3:0][7:0] part_q;
  logic [9:0] m_sum;
  logic [17:0] acc_q, acc_d;
  logic [CW-1:0] cnt_q;
  logic skip_q;

  assign m_sum = 10'(part_q[0]) + 10'(part_q[1]) + 10'(part_q[2]) + 10'(part_q[3]);
  assign acc_d = acc_q + {7'd0, m_sum, 1'b0} + 18'd32;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      part_q    <= '0;
      acc_q     <= '0;
      cnt_q     <= '0;
      skip_q    <= 1'b1;
      vga_o     <= '0;
      level_o   <= '0;
      settled_o <= 1'b0;
    end else begin
      for (int g = 0; g < 4; g++) part_q[g] <= sum8(codes_i[8*g+:8]);
      if (load_i) vga_o <= load_vga_i;
      if (!run_i || load_i) begin
        acc_q     <= '0;
        cnt_q     <= '0;
        skip_q    <= 1'b1;
        settled_o <= settled_o && !load_i;
      end else begin
        cnt_q <= cnt_q + 1'b1;
        acc_q <= acc_d;
        if (cnt_q == CW'(WINDOW - 1)) begin
          acc_q  <= '0;
          skip_q <= 1'b0;
          if (!skip_q) begin
            level_o   <= acc_d;
            settled_o <= 1'b1;
            if (acc_d > hi_i && vga_o != 6'd0) begin
              vga_o     <= vga_o - 1'b1;
              settled_o <= 1'b0;
              skip_q    <= 1'b1;
            end else if (acc_d < lo_i && vga_o != 6'd63) begin
              vga_o     <= vga_o + 1'b1;
              settled_o <= 1'b0;
              skip_q    <= 1'b1;
            end
          end
        end
      end
    end
  end

  function automatic logic [7:0] sum8(input logic signed [7:0][5:0] c);
    sum8 = '0;
    for (int n = 0; n < 8; n++) sum8 = sum8 + 8'(c[n][4:0] ^ {5{c[n][5]}});
  endfunction

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_agc.sby) ---
  logic f_past = 1'b0;
  logic f_run, f_load, f_rst;
  logic [5:0] f_vga, f_load_vga;
  logic [8:0] f_age, f_age_q;          // clocks since the last step or load, up to 511
  always_ff @(posedge clk) begin
    f_past     <= 1'b1;
    f_rst      <= rst_n;
    f_run      <= run_i;
    f_load     <= load_i;
    f_vga      <= vga_o;
    f_load_vga <= load_vga_i;
    f_age_q    <= f_age;
  end
  always_comb if (!f_past) assume (!rst_n);
  logic [17:0] f_lo, f_hi;
  always_ff @(posedge clk) begin
    f_lo <= lo_i;
    f_hi <= hi_i;
  end
  logic f_step;                        // vga_o changed at the last clock, not by a load
  assign f_step = f_past && f_rst && rst_n && !f_load && vga_o != f_vga;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_age <= '0;
    else if (load_i) f_age <= '0;
    else if (f_step) f_age <= 9'd1;
    else if (f_age != '1) f_age <= f_age + 9'd1;
  end

  always_comb begin
    if (rst_n) begin
      // the sums cannot overflow: a clock adds 32 * 63 = 2016 at most
      for (int g = 0; g < 4; g++) assert (part_q[g] <= 8'd248);
      assert (32'(acc_q) <= 32'(cnt_q) * 2016);
      assert (32'(level_o) <= WINDOW * 2016);
    end
    if (rst_n && f_past && f_rst) begin
      if (f_load) assert (vga_o == f_load_vga);
      // one code at a time, never over the end (0 and 63), only while running
      if (f_step) begin
        assert (f_run);
        assert ((vga_o > f_vga) ? vga_o - f_vga == 6'd1 : f_vga - vga_o == 6'd1);
        assert (!settled_o);
        // the sum that led to it holds no sample of the clocks right after the last step: a whole window is left out
        assert (32'(f_age_q) >= 2 * WINDOW - 1);
        assert (vga_o > f_vga ? level_o < f_lo : level_o > f_hi);
      end
    end
    if (rst_n) begin                   // invariant
      if (!f_step) assert (32'(f_age) >= 32'(cnt_q) + (skip_q ? 0 : WINDOW) || f_age == '1);
      else assert (cnt_q == '0 && skip_q);
    end
  end

  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_step && vga_o > f_vga);
      cover (f_step && vga_o < f_vga);
      cover (settled_o);
    end
  end

  // The measurement: level_o is the sum of |2 * code + 1| over the window, and a sum outside the limits always gives a step
  logic [3:0][8:0] f_part;                       // the same for 8 codes, straight from the definition
  logic [17:0] f_sum, f_blk;
  logic f_end, f_down, f_up;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int g = 0; g < 4; g++) f_part[g] <= 9'd8;
      f_sum <= '0;
      f_end <= 1'b0;
    end else begin
      for (int g = 0; g < 4; g++) f_part[g] <= f_abs8(codes_i[8*g+:8]);
      f_end <= run_i && !load_i && cnt_q == CW'(WINDOW - 1) && !skip_q;
      f_sum <= run_i && !load_i && cnt_q != CW'(WINDOW - 1) ? f_sum + f_blk : '0;
    end
  end
  assign f_blk = 18'(f_part[0]) + 18'(f_part[1]) + 18'(f_part[2]) + 18'(f_part[3]);
  logic [17:0] f_tot;
  always_ff @(posedge clk) f_tot <= f_sum + f_blk;
  assign f_down = f_tot > f_hi && f_vga != 6'd0;
  assign f_up = !f_down && f_tot < f_lo && f_vga != 6'd63;
  always_comb begin
    if (rst_n && f_past) begin
      for (int g = 0; g < 4; g++) assert (f_part[g] == {part_q[g], 1'b0} + 9'd8);
      assert (acc_q == f_sum);
      if (f_end) begin
        assert (level_o == f_tot);
        assert (vga_o == (f_down ? f_vga - 6'd1 : f_up ? f_vga + 6'd1 : f_vga));
        assert (settled_o == !(f_down || f_up));
      end
    end
  end
  function automatic logic [8:0] f_abs8(input logic signed [7:0][5:0] c);
    logic signed [7:0] x;
    f_abs8 = '0;
    for (int n = 0; n < 8; n++) begin
      x = 8'($signed(c[n])) * 8'sd2 + 8'sd1;
      f_abs8 = f_abs8 + 9'(x < 0 ? -x : x);
    end
  endfunction
`endif

endmodule
