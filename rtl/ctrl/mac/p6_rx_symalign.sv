// Symbol aligner for one lane, after 8b/10b decode.
//   * Moves the stream so that every Ordered Set starts at symbol 0 of a word: a COM found at
//     position p > 0 drops the p symbols in front of it. TS1/TS2 (16 symbols) are then exactly two
//     words, and flits (256/width symbols per lane, a multiple of 8) stay word-aligned.
//   * Removes SKP Ordered Sets (COM + 1..5 SKP, §4.2.8.1) and flags the next word with skp_o, so the
//     descrambler can reset its LFSR there (COM resets it, SKP does not advance it, §4.2.1.3).
//     All lanes remove the same SKP Ordered Set, so lanes stay deskewed.
// Each symbol carries its arrival time in symbol times mod 128 (stamp_i is the time of symbol 0 of
// the input word, symbol j gets stamp_i + j); a word out takes the time of its last symbol. The
// deskew logic compares these times across lanes.
module p6_rx_symalign
  import p6_mac_pkg::*;
(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         flush_i,
    input  logic         valid_i,
    input  sym_t [  7:0] syms_i,
    input  logic [  6:0] stamp_i,
    output logic         valid_o,
    output sym_t [  7:0] syms_o,
    output logic [  6:0] stamp_o,
    output logic         skp_o,       // a SKP Ordered Set was removed just before this word
    output logic         overflow_o   // buffer overflow (garbage input): buffer flushed
);

  localparam int unsigned N = 24;

  sym_t buf_q[N];
  logic [6:0] stp_q[N];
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
            stp_q[int'(base)+j] <= stamp_i + 7'(j);
          end
        end
        overflow_o <= ovf;
        cnt_q <= cnt_d;
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_rx_symalign.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // Buffer never over- or under-runs; a word goes out only when 8 symbols are there.
  always_comb begin
    if (rst_n) begin
      assert (cnt_q <= 5'(N));
      assert (drop <= 4'd8);
      if (cnt_q < 5'd8) assert (drop == 0 && !out_now && !skp_now);
      if (out_now) assert (drop == 4'd8 && !skp_now);
      if (drop != 0) assert (5'(drop) <= cnt_q);
    end
  end

  // No loss, no reordering: as long as no K symbol came in (so nothing is aligned or removed) and
  // no flush happened, word f_w symbol f_j comes out as word f_w symbol f_j, unchanged.
  // f_w, f_j: arbitrary constants (no reset, hold their value: the solver picks the start value)
  logic [15:0] f_w;
  logic [2:0] f_j;
  always_ff @(posedge clk) begin
    f_w <= f_w;
    f_j <= f_j;
  end
  logic [15:0] f_in, f_out;
  logic f_clean, f_got, f_chk;
  sym_t f_sym;
  logic any_k;
  always_comb begin
    any_k = 1'b0;
    for (int j = 0; j < 8; j++) if (syms_i[j].k) any_k = 1'b1;
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_in    <= '0;
      f_out   <= '0;
      f_clean <= 1'b1;
      f_got   <= 1'b0;
      f_chk   <= 1'b0;
      f_sym   <= '0;
    end else begin
      // tracking ends on a flush, a K symbol, or before the counters would wrap
      if (flush_i || (valid_i && any_k) || f_in == 16'hFFFF) f_clean <= 1'b0;
      if (valid_i && !flush_i) begin
        f_in <= f_in + 16'd1;
        if (f_in == f_w) begin
          f_got <= 1'b1;
          f_sym <= syms_i[f_j];
        end
      end
      if (out_now && !flush_i) f_out <= f_out + 16'd1;
      f_chk <= out_now && !flush_i && f_clean && f_out == f_w;
    end
  end
  always_comb begin
    if (rst_n && f_clean) begin
      assert (cnt_q <= 5'd16);  // without alignment work at most two words wait
      assert (f_out <= f_in);
      assert (32'(cnt_q) == 8 * (32'(f_in) - 32'(f_out)));
      assert (f_got == (f_in > f_w));
      if (f_got && f_out <= f_w) assert (buf_q[8*(int'(f_w)-int'(f_out))+int'(f_j)] == f_sym);
      if (out_now && f_out == f_w) assert (buf_q[f_j] == f_sym);
    end
    // ... and the output port shows it on the next clock
    if (rst_n && f_chk) begin
      assert (valid_o && syms_o[f_j] == f_sym);
    end
  end
`endif

endmodule
