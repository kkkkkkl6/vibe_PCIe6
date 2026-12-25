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

endmodule
