// Symbol aligner for one lane, after 8b/10b decode.
//   * Moves the stream so that every Ordered Set starts at symbol 0 of a word: a COM found at
//     position p > 0 drops the p symbols in front of it. TS1/TS2 (16 symbols) are then exactly two
//     words, and flits (256/width symbols per lane, a multiple of 8) stay word-aligned.
//   * Removes SKP Ordered Sets (COM + 1..5 SKP, §4.2.8.1) and flags the next word with skp_o, so the
//     descrambler can reset its LFSR there (COM resets it, SKP does not advance it, §4.2.1.3).
//     All lanes remove the same SKP Ordered Set, so lanes stay deskewed.
//   * In a Data Stream in Flit Mode (stream_i) one wrong bit can make a COM out of a data symbol. A COM at p > 0 moves the
//     stream there only if a second symbol confirms it: SKP, IDL or PAD right behind it, or a COM 16 symbols before it (the
//     TS1 of a partner that goes to Recovery). Else it stays where it is, for the FEC (§4.2.1.1.3). In a stream in step every
//     Ordered Set starts at symbol 0 (a flit is a multiple of 8 symbols), so a move means lost symbols: moved_o.
// Each symbol carries its arrival time in symbol times mod 128 (stamp_i is the time of symbol 0 of
// the input word, symbol j gets stamp_i + j); a word out takes the time of its last symbol. The
// deskew logic compares these times across lanes.
module p6_rx_symalign
  import p6_mac_pkg::*;
(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         flush_i,
    input  logic         stream_i,    // L0 in Flit Mode
    input  logic         valid_i,
    input  sym_t [  7:0] syms_i,
    input  logic [  6:0] stamp_i,
    output logic         valid_o,
    output sym_t [  7:0] syms_o,
    output logic [  6:0] stamp_o,
    output logic         skp_o,       // a SKP Ordered Set was removed just before this word
    output logic         moved_o,     // pulse, stream_i = 1: symbols were lost (move or overflow)
    output logic         overflow_o   // buffer overflow (garbage input): buffer flushed
);

  localparam int unsigned N = 24;

  sym_t buf_q[N];
  logic [6:0] stp_q[N];
  logic [4:0] cnt_q;
  logic skp_pend_q;

  logic [3:0] drop;  // symbols removed from the front this clock (0..8)
  logic out_now, skp_now;
  // symbols from the last COM (not of a SKP Ordered Set) to the front of the buffer (31: more)
  logic [4:0] since_q;
  logic [7:0] com;                   // the COMs that count
  logic wait_next;                   // the symbol behind a COM is not here yet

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
    for (int i = 0; i < 8; i++)
      com[i] = is_k(buf_q[i], K_COM) && (!stream_i || i == 0 || 6'(since_q) + 6'(i) == 6'd16 ||
                                         is_k(buf_q[i+1], K_SKP) || is_k(buf_q[i+1], K_IDL) || is_k(buf_q[i+1], K_PAD));
    wait_next = stream_i && is_k(buf_q[7], K_COM) && cnt_q == 5'd8;
    if (cnt_q >= 5'd8 && !wait_next) begin
      for (int i = 7; i >= 0; i--) begin
        if (com[i]) begin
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
      since_q    <= '1;
      skp_pend_q <= 1'b0;
      valid_o    <= 1'b0;
      syms_o     <= '0;
      stamp_o    <= '0;
      skp_o      <= 1'b0;
      moved_o    <= 1'b0;
      overflow_o <= 1'b0;
      for (int i = 0; i < int'(N); i++) begin
        buf_q[i] <= '0;
        stp_q[i] <= '0;
      end
    end else begin
      valid_o    <= 1'b0;
      moved_o    <= stream_i && !flush_i && (ovf || (drop != '0 && !out_now && !skp_now));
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
        if (drop != '0) begin
          since_q <= 6'(since_q) + 6'(drop) > 6'd31 ? 5'd31 : since_q + 5'(drop);
          for (int i = 0; i < 8; i++) if (i < int'(drop) && is_k(buf_q[i], K_COM)) since_q <= 5'(drop) - 5'(i);
          if (skp_now) since_q <= '1;  // no TS1 started with this COM
        end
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

  // LIMIT: this part follows the data only up to the first K symbol. What a K symbol inside a flit does is proven in
  // dv/formal/p6_rx_flit_pos.sby.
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
      for (int i = 0; i < int'(N); i++) if (i < int'(cnt_q)) assert (!buf_q[i].k);
      if (out_now && f_out == f_w) assert (buf_q[f_j] == f_sym);
    end
    // ... and the output port shows it on the next clock
    if (rst_n && f_chk) begin
      assert (valid_o && syms_o[f_j] == f_sym);
    end
  end

  // Only two things are removed: the symbols in front of the first COM of a word, and SKP Ordered Sets as a whole. The
  // word after a SKP Ordered Set is marked, no other one.
  logic f_skp;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_skp <= 1'b0;
    else if (flush_i || (out_now && !skp_now)) f_skp <= 1'b0;
    else if (skp_now) f_skp <= 1'b1;
  end
  // Which COM starts an Ordered Set. In a Data Stream in Flit Mode one wrong symbol can look like a COM (§4.2.1.1.3);
  // it
  // counts only with a second sign: a SKP, IDL or PAD right behind it, or a COM exactly 16 symbols before (TS1 in a
  // row).
  // Kept here on its own: f_com[i] = the symbol i + 1 places in front of the buffer was a COM, not of a SKP Ordered
  // Set.
  // f_start: allowed to move the stream; f_sure: has to (for the 16 symbols rule only if no other COM lies between)
  logic [15:0] f_com;
  logic [7:0] f_start, f_sure;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_com <= '0;
    else if (!flush_i) begin
      if (skp_now) f_com <= '0;
      else
        for (int i = 0; i < 16; i++) begin
          if (i < int'(drop)) f_com[i] <= is_k(buf_q[int'(drop)-1-i], K_COM);
          else f_com[i] <= f_com[i-int'(drop)];
        end
    end
  end
  always_comb begin
    for (int i = 0; i < 8; i++) begin
      logic pair, row, near;
      pair = is_k(buf_q[i+1], K_SKP) || is_k(buf_q[i+1], K_IDL) || is_k(buf_q[i+1], K_PAD);
      row = f_com[15-i];
      near = 1'b0;                                          // another COM less than 16 symbols before it
      for (int j = 0; j < 15 - i; j++) if (f_com[j]) near = 1'b1;
      f_start[i] = is_k(buf_q[i], K_COM) && (!stream_i || i == 0 || pair || row);
      f_sure[i] = is_k(buf_q[i], K_COM) && (!stream_i || i == 0 || pair || (row && !near));
    end
  end
  logic f_mark, f_ov;
  always_ff @(posedge clk) begin
    f_mark <= f_skp;
    f_ov   <= out_now && !flush_i && rst_n;
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (skp_pend_q == f_skp);
      if (f_ov) assert (valid_o && skp_o == f_mark);
      if (skp_now) begin                                    // COM and all SKP right behind it, up to 8 symbols
        assert (is_k(buf_q[0], K_COM) && drop >= 4'd2);
        for (int i = 1; i < 8; i++) begin
          if (i < 32'(drop)) assert (is_k(buf_q[i], K_SKP));
          if (i == 32'(drop)) assert (!is_k(buf_q[i], K_SKP));
        end
      end
      if (drop != '0 && !skp_now && !out_now) begin         // up to the first COM that starts an Ordered Set
        assert (f_start[drop[2:0]]);
        for (int i = 0; i < 8; i++) if (i < 32'(drop)) assert (!f_sure[i]);
      end
      if (out_now) for (int i = 1; i < 8; i++) assert (!f_sure[i] || is_k(buf_q[0], K_COM));
      // it never stops: at most it waits for the symbol behind a COM, and that is there with the next word
      if (cnt_q >= 5'd9 || (cnt_q == 5'd8 && !(stream_i && is_k(buf_q[7], K_COM)))) assert (drop != '0);
      // since_q: distance from the front to the last COM that has left, if one of the last 16 symbols was one
      assert (since_q != '0);
      for (int i = 0; i < 16; i++) if (32'(since_q) == i + 1) assert (f_com[i]);
      for (int i = 0; i < 16; i++) if (f_com[i]) assert (32'(since_q) <= i + 1);
    end
  end

  // ANY symbols, no limit on the damage: one symbol, chosen freely, is followed from its arrival on. It goes out at
  // its place,
  // unchanged, or it is removed with a COM and the SKPs behind it (the next word is marked then), or the stream was
  // moved to a
  // COM that is not at symbol 0 (f_move: in a Data Stream this must lead to Recovery), or the buffer overflowed
  // (reported), or
  // flush_i. All symbols move by the same drop, so their order stays.
  // f_go: free; f_tr: it is in the buffer; f_to: in the word that goes out
  logic f_go, f_tr, f_to, f_move;
  logic [2:0] f_tj, f_ti;
  logic [4:0] f_tp;                                         // its place in the buffer
  sym_t f_ts;
  assign f_move = drop != '0 && !skp_now && !out_now;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_tr <= 1'b0;
      f_to <= 1'b0;
      f_tp <= '0;
      f_ti <= '0;
      f_ts <= '0;
    end else begin
      f_to <= 1'b0;
      if (flush_i) f_tr <= 1'b0;
      else if (!f_tr) begin
        if (f_go && valid_i) begin
          f_tr <= 1'b1;
          f_tp <= (ovf ? 5'd0 : cnt_q - 5'(drop)) + 5'(f_tj);
          f_ts <= syms_i[f_tj];
        end
      end else if (f_tp < 5'(drop)) begin
        f_tr <= 1'b0;
        f_to <= out_now;
        f_ti <= f_tp[2:0];
      end else if (ovf) f_tr <= 1'b0;
      else f_tp <= f_tp - 5'(drop);
    end
  end
  logic f_ovd, f_lost;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {f_ovd, f_lost} <= '0;
    else begin
      f_ovd  <= ovf && !flush_i;
      f_lost <= stream_i && !flush_i && (ovf || f_move);
    end
  always_comb begin
    if (rst_n && f_past) begin
      if (f_tr) assert (f_tp < cnt_q && buf_q[f_tp] == f_ts);
      if (f_tr && f_tp < 5'(drop)) assert (out_now || f_move || (skp_now && is_k(buf_q[0], K_COM) &&
                                                                  (f_tp == '0 || is_k(f_ts, K_SKP))));
      if (f_to) assert (valid_o && syms_o[f_ti] == f_ts);
      assert (overflow_o == f_ovd);
      // in a Data Stream each of these losses is reported (DE-3): the Link goes to Recovery
      assert (moved_o == f_lost);
      if (skp_now) assert (drop <= 4'd8);
    end
  end
`endif

endmodule
