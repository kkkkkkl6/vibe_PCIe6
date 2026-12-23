// Testbench: PRBS checker on level numbers, 32 symbols per clock.
//   Not locked: takes the received bits as the start of the sequence; locks after LOCK blocks without an error.
//   Locked: runs on its own sequence, so each wrong symbol counts once (no error multiplication).
//   lost_o: more than half of the symbols wrong in 8 blocks in a row; the checker then starts again.
module p6_prbs_chk #(
    parameter int unsigned LOCK = 8
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        clear_i,        // counters to 0
    input  logic        pam4_i,
    input  logic [ 4:0] order_i,
    input  logic [63:0] level_i,
    output logic        locked_o,
    output longint      symbols_o,
    output longint      errors_o,
    output longint      bit_errors_o,
    output int          lost_o
);

  logic [30:0] h_q, h_d;
  logic [31:0] wrong;
  int berr, err, good_q, bad_q;

  always_comb begin
    logic want, got;
    want = 1'b0;
    got = 1'b0;
    h_d = h_q;
    berr = 0;
    wrong = '0;
    for (int s = 0; s < 32; s++) begin
      for (int i = 0; i < 2; i++) begin
        if (pam4_i || i == 0) begin
          want = order_i == 5'd7 ? h_d[6] ^ h_d[5] : order_i == 5'd15 ? h_d[14] ^ h_d[13] : h_d[30] ^ h_d[27];
          got = pam4_i ? level_i[2*s+i] : level_i[2*s+1];
          if (want != got) begin
            wrong[s] = 1'b1;
            berr = berr + 1;
          end
          h_d = {h_d[29:0], locked_o ? want : got};
        end
      end
      // NRZ: the two bits of a level number are equal; anything else is not a legal level
      if (!pam4_i && level_i[2*s] != level_i[2*s+1]) wrong[s] = 1'b1;
    end
    err = $countones(wrong);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      h_q <= '0;
      good_q <= 0;
      bad_q <= 0;
      locked_o <= 1'b0;
      symbols_o <= 0;
      errors_o <= 0;
      bit_errors_o <= 0;
      lost_o <= 0;
    end else begin
      h_q <= h_d;
      if (!locked_o) begin
        good_q <= (err == 0 && h_d != '0) ? good_q + 1 : 0;     // all 0 is not part of the sequence
        locked_o <= err == 0 && h_d != '0 && good_q + 1 >= int'(LOCK);
        bad_q <= 0;
      end else begin
        symbols_o <= symbols_o + 32;
        errors_o <= errors_o + longint'(err);
        bit_errors_o <= bit_errors_o + longint'(berr);
        bad_q <= err > 16 ? bad_q + 1 : 0;
        if (err > 16 && bad_q == 7) begin
          locked_o <= 1'b0;
          good_q <= 0;
          lost_o <= lost_o + 1;
        end
      end
      if (clear_i) begin
        symbols_o <= 0;
        errors_o <= 0;
        bit_errors_o <= 0;
        lost_o <= 0;
      end
    end
  end

endmodule
