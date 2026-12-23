// Transmit path of one Lane: PIPE TxData -> gearbox -> level map -> FFE -> DAC codes (phy_arch.md §8).
// The driver (DAC codes to volts) is a model: phy/model/p6_phy_tx_drv.sv.
module p6_phy_tx (
    input  logic        pclk,
    input  logic        prst_n,
    input  logic [ 3:0] rate_i,
    input  logic [79:0] tx_data_i,
    input  logic        tx_data_valid_i,
    input  logic [ 3:0] tx_elec_idle_i,
    output logic        overflow_o,

    input  logic                    dsp_clk,
    input  logic                    dsp_rst_n,
    input  logic [ 5:0]             cm2_i,      // coefficient magnitudes, DSP clock
    input  logic [ 5:0]             cm1_i,
    input  logic [ 5:0]             c0_i,
    input  logic [ 5:0]             cp1_i,
    output logic signed [31:0][7:0] code_o,
    output logic                    underflow_o
);

  logic [63:0] bits, level;
  logic [31:0] idle;
  /* verilator lint_off UNUSEDSIGNAL */  // without a block, idle is set for every symbol
  logic valid;
  /* verilator lint_on UNUSEDSIGNAL */

  p6_phy_tx_gearbox u_gearbox (
      .pclk           (pclk),
      .prst_n         (prst_n),
      .rate_i         (rate_i),
      .tx_data_i      (tx_data_i),
      .tx_data_valid_i(tx_data_valid_i),
      .tx_elec_idle_i (tx_elec_idle_i),
      .overflow_o     (overflow_o),
      .dsp_clk        (dsp_clk),
      .dsp_rst_n      (dsp_rst_n),
      .valid_o        (valid),
      .bits_o         (bits),
      .idle_o         (idle),
      .underflow_o    (underflow_o)
  );

  p6_phy_pcs_tx u_pcs (
      .pam4_i (rate_i == 4'd5),
      .bits_i (bits),
      .level_o(level)
  );

  p6_phy_tx_ffe u_ffe (
      .clk    (dsp_clk),
      .rst_n  (dsp_rst_n),
      .cm2_i  (cm2_i),
      .cm1_i  (cm1_i),
      .c0_i   (c0_i),
      .cp1_i  (cp1_i),
      .level_i(level),
      .idle_i (idle),
      .code_o (code_o)
  );

endmodule
