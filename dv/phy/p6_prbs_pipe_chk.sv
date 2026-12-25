// Testbench: PRBS check on PIPE RxData (80 bits per RxCLK), at any bit alignment. Locks after 8 words without an error,
// then runs on its own sequence. lost_o counts how often it had to start again (more than 25 % wrong bits, 8 words).
module p6_prbs_pipe_chk (
    input  logic        rx_clk,
    input  logic        rst_n,
    input  logic        en_i,             // 0: start again
    input  logic [ 3:0] rate_i,
    input  logic [ 4:0] order_i,
    input  logic [79:0] rx_data_i,
    input  logic        rx_valid_i,
    output logic        locked_o,
    output longint      bits_o,
    output longint      errors_o,
    output int          lost_o
);

  logic [30:0] h_q, h_d;
  int err, good_q, bad_q;

  always_comb begin
    logic want;
    h_d = h_q;
    err = 0;
    want = 1'b0;
    for (int i = 0; i < 80; i++) begin
      if (rate_i == 4'd0 || i % 10 < 8) begin
        want = order_i == 5'd7 ? h_d[6] ^ h_d[5] : order_i == 5'd15 ? h_d[14] ^ h_d[13] : h_d[30] ^ h_d[27];
        if (want != rx_data_i[i]) err = err + 1;
        h_d = {h_d[29:0], locked_o ? want : rx_data_i[i]};
      end else if (rx_data_i[i]) begin
        err = err + 1;                    // reserved bits are 0
      end
    end
  end

  always_ff @(posedge rx_clk or negedge rst_n) begin
    if (!rst_n) begin
      h_q <= '0;
      good_q <= 0;
      bad_q <= 0;
      locked_o <= 1'b0;
      bits_o <= 0;
      errors_o <= 0;
      lost_o <= 0;
    end else if (!en_i || !rx_valid_i) begin
      locked_o <= 1'b0;
      good_q <= 0;
      bad_q <= 0;
    end else begin
      h_q <= h_d;
      good_q <= err == 0 && h_d != '0 ? good_q + 1 : 0;
      if (!locked_o) begin
        locked_o <= good_q >= 8;
        bad_q <= 0;
      end else begin
        bits_o <= bits_o + (rate_i == 4'd0 ? 80 : 64);
        errors_o <= errors_o + longint'(err);
        bad_q <= err > 16 ? bad_q + 1 : 0;
        if (bad_q == 8) begin
          locked_o <= 1'b0;
          good_q <= 0;
          lost_o <= lost_o + 1;
        end
      end
    end
  end

endmodule
