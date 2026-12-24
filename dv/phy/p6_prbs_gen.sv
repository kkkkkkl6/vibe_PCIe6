// Testbench: PRBS7 / 15 / 31 generator with a PIPE TxData output (80 bits, SerDes architecture).
//   b[i] = b[i - ORDER] ^ b[i - TAP]: x^7+x^6+1, x^15+x^14+1, x^31+x^28+1 (ITU-T O.150)
//   Rate 0: 80 bits every second PCLK. Rates 4 and 5: 64 bits every PCLK, 8 per 10-bit slice.
module p6_prbs_gen (
    input  logic        pclk,
    input  logic        rst_n,
    input  logic [ 3:0] rate_i,
    input  logic [ 4:0] order_i,      // 7, 15 or 31
    output logic [79:0] tx_data_o,
    output logic        tx_data_valid_o
);

  // A mixed start value. From all ones, PRBS31 has a stretch about 2^18 bits later in which neighboring symbols are
  // strongly alike (10 sigma), which moves the clock recovery: not a property of scrambled data.
  localparam logic [30:0] START = 31'd123456789;

  logic [30:0] h_q, h_d;       // last 31 bits, newest in [0]
  logic [79:0] data_d;
  logic phase_q, send;

  assign send = rate_i != 4'd0 || phase_q;

  always_comb begin
    logic b;
    b = 1'b0;
    h_d = h_q;
    data_d = '0;
    for (int i = 0; i < 80; i++) begin
      if (rate_i == 4'd0 || i % 10 < 8) begin
        b = order_i == 5'd7 ? h_d[6] ^ h_d[5] : order_i == 5'd15 ? h_d[14] ^ h_d[13] : h_d[30] ^ h_d[27];
        h_d = {h_d[29:0], b};
        data_d[i] = b;
      end
    end
  end

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      h_q <= START;
      phase_q <= 1'b0;
      tx_data_o <= '0;
      tx_data_valid_o <= 1'b0;
    end else begin
      phase_q <= !phase_q;
      tx_data_valid_o <= send;
      if (send) begin
        h_q <= h_d;
        tx_data_o <= data_d;
      end
    end
  end

endmodule
