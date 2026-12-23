// TX gearbox of one Lane: PIPE TxData (80 bits, PCLK) to blocks of 32 symbols in the TX DSP clock.
//
//   Rate       PCLK      word per TxDataValid                 DSP clock     symbols
//   2.5 GT/s   62.5 MHz  80 bits, every second PCLK           78.125 MHz    32 NRZ
//   32 GT/s    500 MHz   64 bits (bits [7:0] of each slice)   1000 MHz      32 NRZ
//   64 GT/s    1000 MHz  64 bits (bits [7:0] of each slice)   1000 MHz      32 PAM4
// (phy_arch.md §4, PIPE 7.1 Tables 6-1 and 6-5.) The clocks come from one PLL with any phase between them.
//
// TxElecIdle: 1 bit per 2 slices at 2.5 and 32 GT/s, 1 bit per 4 slices at 64 GT/s (bits [1:0]) (PIPE Table 6-5).
// rate_i may change only while both resets are active. overflow_o (PCLK) and underflow_o (DSP clock) are errors:
// the clocks do not have the ratio of the table, or TxDataValid stopped.
module p6_phy_tx_gearbox (
    input  logic        pclk,
    input  logic        prst_n,
    input  logic [ 3:0] rate_i,            // PIPE Rate: 0, 4 or 5
    /* verilator lint_off UNUSEDSIGNAL */  // bits [9:8] of each slice are reserved at 32 and 64 GT/s
    input  logic [79:0] tx_data_i,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic        tx_data_valid_i,
    input  logic [ 3:0] tx_elec_idle_i,
    output logic        overflow_o,

    input  logic        dsp_clk,
    input  logic        dsp_rst_n,
    output logic        valid_o,
    output logic [63:0] bits_o,
    output logic [31:0] idle_o,
    output logic        underflow_o
);

  logic r2g5, pam4;
  logic [79:0] word;
  logic [19:0] word_idle;
  logic wr_ready, rd_valid, rd_ready;
  logic [99:0] rd_data;

  assign r2g5 = rate_i == 4'd0;
  assign pam4 = rate_i == 4'd5;

  always_comb begin
    word = '0;
    word_idle = '0;
    if (r2g5) begin
      word = tx_data_i;
      for (int n = 0; n < 20; n++) word_idle[n] = tx_elec_idle_i[n/5];   // 20 bits per flag
    end else begin
      for (int b = 0; b < 8; b++) word[8*b+:8] = tx_data_i[10*b+:8];
      for (int n = 0; n < 16; n++) word_idle[n] = pam4 ? tx_elec_idle_i[n/8] : tx_elec_idle_i[n/4];
    end
  end

  p6_fifo_async #(
      .WIDTH(100),
      .DEPTH(8)
  ) u_fifo (
      .wr_clk    (pclk),
      .wr_rst_n  (prst_n),
      .wr_valid_i(tx_data_valid_i),
      .wr_ready_o(wr_ready),
      .wr_data_i ({word_idle, word}),
      .rd_clk    (dsp_clk),
      .rd_rst_n  (dsp_rst_n),
      .rd_valid_o(rd_valid),
      .rd_ready_i(rd_ready),
      .rd_data_o (rd_data)
  );

  always_ff @(posedge pclk or negedge prst_n) begin
    if (!prst_n) overflow_o <= 1'b0;
    else overflow_o <= tx_data_valid_i && !wr_ready;
  end

  p6_phy_tx_unpack u_unpack (
      .clk         (dsp_clk),
      .rst_n       (dsp_rst_n),
      .pam4_i      (pam4),
      .five_i      (r2g5),
      .word_valid_i(rd_valid),
      .word_ready_o(rd_ready),
      .word_i      (rd_data[79:0]),
      .word_idle_i (rd_data[99:80]),
      .valid_o     (valid_o),
      .bits_o      (bits_o),
      .idle_o      (idle_o),
      .underflow_o (underflow_o)
  );

endmodule
