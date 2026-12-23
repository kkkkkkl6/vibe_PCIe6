// MODEL (simulation only): TX driver of one Lane, DAC codes to differential volts.
//   Code 72 = level 3 without equalization = +400 mV (PCIe 6.0 Figure 4-24).
//   Level mismatch: v = 0.4 * (u + k * (u - u^3)), u = code / 72. RLM (Equation 8-8) sets k: 1.0 = linear.
module p6_phy_tx_drv (
    input  logic signed [31:0][7:0] code_i,
    input  real                     rlm_i,
    output real                     v_o   [32]
);

  always_comb begin
    real u, k;
    k = (1.0 - rlm_i) * 9.0 / 8.0;     // levels 1 and 2 at (2 - RLM) / 3 of the outer levels
    for (int s = 0; s < 32; s++) begin
      u = real'($signed(code_i[s])) / 72.0;
      v_o[s] = 0.4 * (u + k * (u - u * u * u));
    end
  end

endmodule
