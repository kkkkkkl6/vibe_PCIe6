// MODEL (simulation only): PLL of the PHY and the PCLK divider of the MAC, on one reference clock.
//   tx_clk_o   TX DSP clock: 78.125 MHz at 2.5 GT/s, 1 GHz at 32 and 64 GT/s (32 symbols per clock)
//   pclk_o     62.5 MHz, 500 MHz or 1 GHz, by PCLK Rate (0, 3, 4). A change of pclk_sel_i takes effect at the end of a
//              low phase, without a short pulse; pclk_cur_o then shows it
// ppm_i moves both. Edges are rounded to 1 ps, the rest is carried, so the average is exact.
module p6_phy_pll #(
    parameter int unsigned LOCK_NS = 200
) (
    input  real        ppm_i,
    input  logic [3:0] rate_i,
    input  logic [4:0] pclk_sel_i,
    output logic       tx_clk_o,
    output logic       pclk_o,
    output logic [4:0] pclk_cur_o,
    output logic       lock_o
);

  /* verilator lint_off BLKSEQ */
  /* verilator lint_off ZERODLY */  // every wait is some 100 ps or more
  real tx_rest, pc_rest;

  function automatic int whole(input real ps, input real rest);
    return $rtoi(ps + rest);
  endfunction

  initial begin
    lock_o = 1'b0;
    #(real'(LOCK_NS)) lock_o = 1'b1;
  end

  initial begin
    real half;
    int n;
    tx_clk_o = 1'b0;
    tx_rest = 0.0;
    forever begin
      half = (rate_i == 4'd0 ? 6400.0 : 500.0) * (1.0 + ppm_i * 1.0e-6);
      n = whole(half, tx_rest);
      tx_rest = tx_rest + half - real'(n);
      #(real'(n) / 1000.0) tx_clk_o = !tx_clk_o;
    end
  end

  initial begin
    real half;
    int n;
    pclk_o = 1'b0;
    pclk_cur_o = 5'd0;
    pc_rest = 0.0;
    #0.3;
    forever begin
      half = (pclk_cur_o == 5'd0 ? 8000.0 : pclk_cur_o == 5'd3 ? 1000.0 : 500.0) * (1.0 + ppm_i * 1.0e-6);
      n = whole(half, pc_rest);
      pc_rest = pc_rest + half - real'(n);
      #(real'(n) / 1000.0);
      if (!pclk_o) pclk_cur_o = pclk_sel_i;      // for the period that starts now
      pclk_o = !pclk_o;
    end
  end
  /* verilator lint_on ZERODLY */
  /* verilator lint_on BLKSEQ */

endmodule
