// Symbol aligner for one lane, after 8b/10b decode.
//   * Moves the stream so that every Ordered Set starts at symbol 0 of a word: a COM found at
//     position p > 0 drops the p symbols in front of it. TS1/TS2 (16 symbols) are then exactly two
//     words, and flits (256/width symbols per lane, a multiple of 8) stay word-aligned.
//   * Removes SKP Ordered Sets (COM + 1..5 SKP, §4.2.8.1) and flags the next word with skp_o, so the
//     descrambler can reset its LFSR there (COM resets it, SKP does not advance it, §4.2.1.3).
//     All lanes remove the same SKP Ordered Set, so lanes stay deskewed.
// Each symbol carries a 4-bit arrival stamp (the word count when it arrived); a word out takes the
// stamp of its last symbol. The deskew logic compares stamps across lanes.
module p6_rx_symalign
  import p6_mac_pkg::*;
(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         flush_i,
    input  logic         valid_i,
    input  sym_t [  7:0] syms_i,
    input  logic [  3:0] stamp_i,
    output logic         valid_o,
    output sym_t [  7:0] syms_o,
    output logic [  3:0] stamp_o,
    output logic         skp_o,       // a SKP Ordered Set was removed just before this word
    output logic         overflow_o   // buffer overflow (garbage input): buffer flushed
);

  localparam int unsigned N = 24;

  sym_t buf_q[N];
  logic [3:0] stp_q[N];
  logic [4:0] cnt_q;
  logic skp_pend_q;

  logic [3:0] drop;  // symbols removed from the front this clock (0..8)
  logic out_now, skp_now;

  always_comb begin
    logic [3:0] p;
    logic com_found;
    logic [3:0] run;
    drop = '0;
    out_now = 1'b0;
    skp_now = 1'b0;
    p = '0;
    com_found = 1'b0;
    run = '0;
    if (cnt_q >= 5'd8) begin
      for (int i = 7; i >= 0; i--) begin
        if (is_k(buf_q[i], K_COM)) begin
          p = 4'(i);
          com_found = 1'b1;
        end
      end
      if (com_found && p != 0) begin
        drop = p;  // align the Ordered Set to symbol 0
      end else if (com_found && is_k(buf_q[1], K_SKP)) begin
        for (int i = 1; i < 8; i++) begin
          if (32'(run) == i - 1 && is_k(buf_q[i], K_SKP)) run = run + 4'd1;
        end
        drop = run + 4'd1;  // COM + SKPs
        skp_now = 1'b1;
      end else begin
        drop = 4'd8;
        out_now = 1'b1;
      end
    end
  end

  // where the new word goes after the drop, and the count after this clock
  logic [4:0] base, cnt_d;
  logic ovf;
  always_comb begin
    base = cnt_q - 5'(drop);
    ovf = valid_i && base > 5'(N - 8);  // only with garbage input: start over
    if (ovf) base = '0;
    cnt_d = base + (valid_i ? 5'd8 : 5'd0);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt_q      <= '0;
      skp_pend_q <= 1'b0;
      valid_o    <= 1'b0;
      syms_o     <= '0;
      stamp_o    <= '0;
      skp_o      <= 1'b0;
      overflow_o <= 1'b0;
      for (int i = 0; i < int'(N); i++) begin
        buf_q[i] <= '0;
        stp_q[i] <= '0;
      end
    end else begin
      valid_o    <= 1'b0;
      overflow_o <= 1'b0;
      if (flush_i) begin
        cnt_q      <= '0;
        skp_pend_q <= 1'b0;
      end else begin
        if (out_now) begin
          valid_o <= 1'b1;
          for (int i = 0; i < 8; i++) syms_o[i] <= buf_q[i];
          stamp_o    <= stp_q[7];
          skp_o      <= skp_pend_q;
          skp_pend_q <= 1'b0;
        end
        if (skp_now) skp_pend_q <= 1'b1;
        // shift out `drop` symbols, then append the new word
        for (int i = 0; i < int'(N); i++) begin
          if (i + int'(drop) < int'(N)) begin
            buf_q[i] <= buf_q[i+int'(drop)];
            stp_q[i] <= stp_q[i+int'(drop)];
          end
        end
        if (valid_i) begin
          for (int j = 0; j < 8; j++) begin
            buf_q[int'(base)+j] <= syms_i[j];
            stp_q[int'(base)+j] <= stamp_i;
          end
        end
        overflow_o <= ovf;
        cnt_q <= cnt_d;
      end
    end
  end

endmodule
