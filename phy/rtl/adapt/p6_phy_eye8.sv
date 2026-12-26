// Eye monitor, 8 symbols (see p6_phy_eye_mon). Combinational. Distances start at 3FFh (none seen).
module p6_phy_eye8 (
    input  logic                    pam4_i,
    input  logic        [ 6:0]      off_i,
    input  logic        [7:0][ 1:0] level_i,
    input  logic signed [7:0][10:0] z_i,
    input  logic signed [7:0][10:0] e_i,
    output logic        [2:0][ 9:0] up_o,
    output logic        [2:0][ 9:0] down_o,
    output logic        [16:0]      sq_o,
    output logic signed [10:0]      sum_o,
    output logic        [ 3:0]      near_o
);

  logic signed [7:0][7:0] es;                      // e limited to +/-127
  logic [7:0][15:0] sq;
  always_comb begin
    for (int n = 0; n < 8; n++) begin
      // $signed: an element of a packed array is unsigned in an expression
      if ($signed(e_i[n]) > 11'sd127) es[n] = 8'sd127;
      else if ($signed(e_i[n]) < -11'sd127) es[n] = -8'sd127;
      else es[n] = e_i[n][7:0];
    end
  end
  for (genvar n = 0; n < 8; n++) begin : g_sq
    p6_phy_mul #(
        .AW(8),
        .BW(8)
    ) u_sq (
        .a_i(es[n]),
        .b_i(es[n]),
        .p_o(sq[n])
    );
  end

  always_comb begin
    logic signed [10:0] d;
    logic [9:0] gap, close;
    up_o   = '1;
    down_o = '1;
    sq_o   = '0;
    sum_o  = '0;
    near_o = '0;
    d = '0;
    gap = '0;
    for (int n = 0; n < 8; n++) begin
      close = '1;
      for (int i = 0; i < 3; i++) begin
        if (pam4_i ? (level_i[n] == 2'(i) || level_i[n] == 2'(i + 1)) : i == 1) begin
          d = z_i[n] - 11'(64 * i - 64);
          gap = d[10] ? 10'(-d) : d[9:0];
          if (d[10] ? 1'b0 : gap < up_o[i]) up_o[i] = gap;
          if (d[10] ? gap < down_o[i] : 1'b0) down_o[i] = gap;
          if (gap < close) close = gap;
        end
      end
      if (close < 10'(off_i)) near_o = near_o + 1'b1;
      sq_o = sq_o + 17'(sq[n]);
      sum_o = sum_o + 11'($signed(es[n]));
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_eye_mon.sby, task eye8): the ranges p6_phy_eye_mon counts on ---
  always_comb begin
    for (int n = 0; n < 8; n++) assert (sq[n] <= 16'd16129);                       // 127 * 127
    assert (sq_o <= 17'd129032);                                                   // 8 of them
    assert ($signed(sum_o) <= 11'sd1016 && $signed(sum_o) >= -11'sd1016);
    assert (near_o <= 4'd8);
  end
`endif

endmodule
