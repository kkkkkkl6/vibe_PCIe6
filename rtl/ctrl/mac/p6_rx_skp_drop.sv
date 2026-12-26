// Clock tolerance at 32 and 64 GT/s (§4.2.8): shortens every received SKP Ordered Set in the RxCLK domain, before the
// clock crossing. The partner may send up to 600 ppm faster than PCLK runs: one word too many every 1666 clocks. PCLK
// takes one word per clock, so these words must never reach the elastic buffer. What is removed from each SKP is more
// than that; the buffer then runs empty now and then, which the receive path allows.
//
//            removed (as a Retimer may, §4.3.6.7)   rate gained, SKPs at the longest interval
//   32 GT/s  4 SKP Symbols (32 bits) of 12          32 / (375 * 130)       = 656 ppm
//   64 GT/s  8 bytes of the 24 before SKP_END       64 / (750 * 128 + 320) = 664 ppm
//
// The words are not aligned and the polarity may be inverted here. The SKP Symbols are periodic: 99h (4 bits), and F0h 0Fh
// (16 bits); a part of whole periods is taken out of a run of them, so nothing moves but the end of the SKP.
//   32 GT/s: 2 equal half words of the pattern. An EIOS (66h) is the same pattern and loses 32 of its 128 bits; it is
//   known by its symbols 0-3 (§4.2.5.3), and Electrical Idle follows it. 64 GT/s: 5 half words, longer than an EIOS (0Fh F0h, 128 bits), which
//   looks the same without alignment; 192 bits hold 5 half words at any offset.
// 64 GT/s: data_o[8] = 1 marks the word that holds the first half word kept after a cut, once for each cut, so that
// p6_rx64_lane knows the length the SKP Ordered Set had (§4.2.3.2: it must be the same on all Lanes). The other spare bits
// (two in each slice at 32 and 64 GT/s) are 0. The kept half words of the run in front of it are three, so it is 12 to 19
// bytes behind the start of the SKP Ordered Set. A run in flit data gives a marker, too: p6_rx64_lane ignores that one.
// Electrical Idle (also: no RxValid, while the receiver trains) has no SKPs; from the fifth word on one of four is left
// out. 2.5 GT/s: every word goes through unchanged.
module p6_rx_skp_drop (
    input  logic        clk,        // RxCLK
    input  logic        rst_n,
    input  logic        hs_i,       // 32 or 64 GT/s
    input  logic        r64_i,
    input  logic        idle_i,
    input  logic [79:0] data_i,     // 32, 64 GT/s: 8 bits of each 10-bit slice
    output logic        valid_o,
    output logic        idle_o,
    output logic [79:0] data_o
);

  function automatic logic body(input logic r64, input logic [31:0] h);
    if (r64) begin
      body = h[31:16] == h[15:0] && h[15:0] inside {16'h0FF0, 16'h3FC0, 16'hFF00, 16'hFC03,
                                                    16'hF00F, 16'hC03F, 16'h00FF, 16'h03FC};
    end else body = h[31:4] == h[27:0] && h[3:0] inside {4'h9, 4'h3, 4'h6, 4'hC};
  endfunction

  logic [31:0] a, b, last_q;         // the halves of the new word, the half before them
  logic [2:0] run_q, run_a, run_b;   // half words of one pattern in a row, up to 7
  logic cut_a, cut_b;
  logic on;
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      a[8*k+:8] = data_i[10*k+:8];
      b[8*k+:8] = data_i[40+10*k+:8];
    end
    on = hs_i && !idle_i;
    run_a = '0;
    run_b = '0;
    if (on && body(r64_i, a)) run_a = a != last_q || run_q == '0 ? 3'd1 : run_q == '1 ? run_q : run_q + 3'd1;
    if (on && body(r64_i, b)) run_b = b != a || run_a == '0 ? 3'd1 : run_a == '1 ? run_a : run_a + 3'd1;
    cut_a = run_a == (r64_i ? 3'd5 : 3'd2);
    cut_b = run_b == (r64_i ? 3'd5 : 3'd2);
  end

  // ---- the word before, and what stays of it
  logic [79:0] d_q;
  logic d_idle_q, d_hs_q, d_v_q, r64_q;
  logic [1:0] keep_q, keep;
  assign keep = keep_q & {!(cut_a && r64_i), 1'b1};

  // ---- whole words again
  logic [31:0] hold_q, da, db;
  logic cut_q, cut_d, hold_m_q, ma, mb;  // a cut is right in front of: da, the next word, hold_q, da kept, db kept
  logic mark;                            // for the word given out now
  logic hold_v_q;
  logic [2:0] n;
  logic [2:0] idles_q;               // idle words: 0-3 the first ones, then 4-7 round and round
  logic [95:0] all;                  // what is held, then what stays
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      da[8*k+:8] = d_q[10*k+:8];
      db[8*k+:8] = d_q[40+10*k+:8];
    end
    n = 3'(hold_v_q) + 3'(keep[0]) + 3'(keep[1]);
    // left out at 64 GT/s: a word, or the second half of one and the first half of the next
    ma = r64_q && keep[0] && cut_q;
    mb = r64_q && keep[1] && (cut_q || !keep[0]) && !ma;
    cut_d = r64_q && (cut_q || keep != 2'b11) && !ma && !mb;
    mark = (hold_v_q && hold_m_q) || ma || (mb && (hold_v_q ^ keep[0]));
    all = '0;
    case ({hold_v_q, keep})
      3'b001: all = {64'h0, da};
      3'b010: all = {64'h0, db};
      3'b011: all = {32'h0, db, da};
      3'b100: all = {64'h0, hold_q};
      3'b101: all = {32'h0, da, hold_q};
      3'b110: all = {32'h0, db, hold_q};
      3'b111: all = {db, da, hold_q};
      default: ;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      last_q   <= '0;
      run_q    <= '0;
      d_q      <= '0;
      d_idle_q <= 1'b1;
      d_hs_q   <= 1'b0;
      d_v_q    <= 1'b0;
      keep_q   <= '1;
      hold_q   <= '0;
      hold_v_q <= 1'b0;
      hold_m_q <= 1'b0;
      cut_q    <= 1'b0;
      r64_q    <= 1'b0;
      idles_q  <= '0;
      valid_o  <= 1'b0;
      idle_o   <= 1'b1;
      data_o   <= '0;
    end else begin
      last_q   <= b;
      run_q    <= run_b;
      d_q      <= data_i;
      d_idle_q <= idle_i;
      d_hs_q   <= hs_i;
      r64_q    <= r64_i;
      d_v_q    <= 1'b1;
      keep_q   <= {!cut_b, !(cut_a || (cut_b && r64_i))};
      idle_o   <= d_idle_q;
      if (!d_hs_q || d_idle_q) begin
        valid_o  <= d_v_q && !(d_hs_q && idles_q == 3'd7);
        data_o   <= d_q;
        idles_q  <= !d_hs_q ? '0 : idles_q == 3'd7 ? 3'd4 : idles_q + 3'd1;
        hold_v_q <= 1'b0;
        hold_m_q <= 1'b0;
        cut_q    <= 1'b0;
      end else begin
        valid_o <= n >= 3'd2;
        for (int k = 0; k < 8; k++) data_o[10*k+:10] <= {2'b00, all[8*k+:8]};
        data_o[8] <= n >= 3'd2 && mark;
        cut_q    <= cut_d;
        hold_m_q <= n == 3'd3 ? mb : (hold_v_q && hold_m_q) || ma || mb;
        idles_q  <= '0;
        hold_v_q <= n[0];
        hold_q   <= n == 3'd3 ? all[95:64] : all[31:0];
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_rx_skp_drop.sby) ---
  logic f_past = 1'b0;
  logic f_hs, f_r64;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_hs   <= hs_i;
    f_r64  <= r64_i;
  end
  always_comb if (!f_past) assume (!rst_n);
  // The rate changes only in Electrical Idle: p6_rx_lane changes hs and r64 only while flush_i (rate change) is 1, which
  // gives idle_i = 1 here, and the PHY gives RxValid = 0 until it has trained at the new rate (also idle_i = 1).
  always_comb if (f_past && (hs_i != f_hs || r64_i != f_r64)) assume (idle_i);

  // The SKP pattern of any alignment and polarity, written apart from body(): 99h has period 4 with bit n = !bit n+2;
  // F0h 0Fh has period 16 with bit n = !bit n+8 and changes only twice in a period,
  // between two UIs (a UI is 2 bits at 64 GT/s, and the PHY gives whole UIs: PIPE Table 6-1).
  logic f_r64_q, f_rl_q;              // rate of d_q, and of the last word of a burst
  function automatic logic f_skp(input logic r64, input logic [31:0] h);
    logic [15:0] edges;
    edges = h[15:0] ^ {h[0], h[15:1]};
    if (r64) f_skp = h[31:16] == h[15:0] && h[15:8] == ~h[7:0] && edges[15:0] != '0 && (edges & 16'h5555) == '0 &&
                      $countones(edges) == 2;
    else f_skp = h[31:4] == h[27:0] && h[3:2] == ~h[1:0];
  endfunction

  // Follow the half words of a burst (32 or 64 GT/s, no Electrical Idle) through d_q, in the order received.
  logic f_burst;
  assign f_burst = d_v_q && d_hs_q && !d_idle_q;
  logic [31:0] f_last_q, f_l1;        // half word before, kept or not
  logic f_any_q;                      // there is one
  logic f_kept_q, f_k1, f_k2;         // one was kept in the present run of equal half words
  logic [2:0] f_len_q, f_n1, f_n2;    // length of the run, up to 7
  logic [2:0] f_cut_q, f_c1, f_c2;    // left out of it
  logic f_same1, f_same2;
  always_comb begin
    f_l1    = da;
    f_same1 = f_any_q && da == f_last_q;
    f_same2 = db == da;
    f_n1 = !f_same1 ? 3'd1 : f_len_q == '1 ? f_len_q : f_len_q + 3'd1;
    f_c1 = (f_same1 ? f_cut_q : 3'd0) + 3'(!keep[0]);
    f_k1 = (f_same1 && f_kept_q) || keep[0];
    f_n2 = !f_same2 ? 3'd1 : f_n1 == '1 ? f_n1 : f_n1 + 3'd1;
    f_c2 = (f_same2 ? f_c1 : 3'd0) + 3'(!keep[1]);
    f_k2 = (f_same2 && f_k1) || keep[1];
  end
  function automatic logic f_right(input logic r64, input logic [31:0] h, input logic [2:0] len, input logic [2:0] cut);
    f_right = cut == (!f_skp(r64, h) ? 3'd0 : r64 ? (len >= 3'd5 ? 3'd2 : 3'd0) : (len >= 3'd2 ? 3'd1 : 3'd0));
  endfunction

  // A kept half word, chosen freely (number f_n of the burst, modulo 256), comes out unchanged as number f_n.
  // (A register that holds a free start value: read_slang does not keep the anyconst attribute.)
  logic [7:0] f_n, f_in_q, f_out_q;   // kept so far, given out so far
  logic [31:0] f_unit;
  always_ff @(posedge clk) begin
    f_n <= f_n;
    if (f_burst && keep[0] && f_in_q == f_n) f_unit <= da;
    if (f_burst && keep[1] && f_in_q + 8'(keep[0]) == f_n) f_unit <= db;
  end
  logic f_v2, f_hs2, f_idle2, f_b2, f_go2;   // what was in d_q one clock ago
  logic [79:0] f_d2;
  logic [2:0] f_gap_q;                // valid idle words since the last one left out
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_r64_q  <= 1'b0;
      f_rl_q   <= 1'b0;
      f_last_q <= '0;
      f_any_q  <= 1'b0;
      f_kept_q <= 1'b0;
      f_len_q  <= '0;
      f_cut_q  <= '0;
      f_in_q   <= '0;
      f_out_q  <= '0;
      f_v2     <= 1'b0;
      f_hs2    <= 1'b0;
      f_idle2  <= 1'b1;
      f_b2     <= 1'b0;
      f_go2    <= 1'b0;
      f_d2     <= '0;
      f_gap_q  <= '1;
    end else begin
      f_r64_q <= r64_i;
      f_v2    <= d_v_q;
      f_hs2   <= d_hs_q;
      f_idle2 <= d_idle_q;
      f_b2    <= f_burst;
      f_go2   <= f_burst && n >= 3'd2;
      f_d2    <= d_q;
      f_any_q <= f_burst;
      if (f_burst) begin
        f_last_q <= db;
        f_rl_q   <= f_r64_q;
        f_len_q  <= f_n2;
        f_cut_q  <= f_c2;
        f_kept_q <= f_k2;
        f_in_q   <= f_in_q + 8'(keep[0]) + 8'(keep[1]);
        f_out_q  <= f_out_q + (n >= 3'd2 ? 8'd2 : 8'd0);
        f_gap_q  <= '1;
      end else begin
        f_len_q  <= '0;
        f_cut_q  <= '0;
        f_kept_q <= 1'b0;
        f_in_q   <= '0;
        f_out_q  <= '0;
        if (d_hs_q && idles_q == 3'd7) f_gap_q <= '0;
        else if (f_gap_q != '1) f_gap_q <= f_gap_q + 3'd1;
      end
    end
  end

  // Marker: f_pend_q: half words were left out at 64 GT/s and none was kept since. f_m: the half words of d_q that
  // are the
  // first ones kept after a cut; f_ml: the same for what goes out, in order, with the half word that waits in front
  logic f_pend_q, f_wait_q, f_mout_q;
  logic [1:0] f_m;
  logic [2:0] f_ml;
  always_comb begin
    int p;
    f_m[0] = f_r64_q && keep[0] && f_pend_q;
    f_m[1] = f_r64_q && keep[1] && (!keep[0] || (f_pend_q && !f_m[0]));
    f_ml = '0;
    p = 0;
    if (f_in_q != f_out_q) begin
      f_ml[p] = f_wait_q;
      p++;
    end
    for (int h = 0; h < 2; h++)
      if (keep[h]) begin
        f_ml[p] = f_m[h];
        p++;
      end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_pend_q, f_wait_q, f_mout_q} <= '0;
    else begin
      f_mout_q <= f_burst && n >= 3'd2 && (f_ml[0] || f_ml[1]);
      f_pend_q <= f_burst && f_r64_q && !keep[1];
      f_wait_q <= f_burst && (n == 3'd3 ? f_ml[2] : f_ml[0]);
    end
  end

  logic [3:0] f_k;                    // number of the idle word in d_q (0, 1, ... 15, 8, ...), 32 and 64 GT/s
  logic f_thin;                       // the word before was number 7, 11, 15, ...
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_k    <= '0;
      f_thin <= 1'b0;
    end else begin
      f_k    <= !(d_hs_q && d_idle_q) ? '0 : f_k == '1 ? 4'd8 : f_k + 4'd1;
      f_thin <= d_hs_q && d_idle_q && f_k >= 4'd4 && f_k[1:0] == 2'd3;
    end
  end

  logic [63:0] f_word;                // the bytes given out
  always_comb for (int k = 0; k < 8; k++) f_word[8*k+:8] = data_o[10*k+:8];

  always_comb begin
    if (rst_n && f_past) begin
      if (f_burst) begin
        // only the SKP pattern is left out, and only when the same half word stays in front of it
        if (f_any_q) assert (f_rl_q == f_r64_q);
        if (!keep[0]) assert (f_skp(f_r64_q, da) && f_same1 && f_kept_q);
        if (!keep[1]) assert (f_skp(f_r64_q, db) && f_same2 && f_k1);
        // when a run has ended, exactly 32 bits (32 GT/s) or 64 bits (64 GT/s) of it are gone, or nothing if it was short
        if (!f_same2) assert (f_right(f_r64_q, da, f_n1, f_c1));
      end
      if (f_any_q && !(f_burst && f_same1)) assert (f_right(f_rl_q, f_last_q, f_len_q, f_cut_q));
      // nothing lost, doubled or reordered: one half word at most waits
      assert (8'(f_in_q - f_out_q) == 8'(hold_v_q));
      if (hold_v_q && f_n == f_in_q - 8'd1) assert (hold_q == f_unit);
      if (f_b2) assert (valid_o == f_go2);
      if (f_b2 && valid_o) begin
        if (f_n == f_out_q - 8'd2) assert (f_word[31:0] == f_unit);
        if (f_n == f_out_q - 8'd1) assert (f_word[63:32] == f_unit);
      end
      assert (idle_o == f_idle2);
      // 2.5 GT/s and Electrical Idle: the word as it came; only at 32 and 64 GT/s one idle word of four is left out
      if (!f_b2 && f_v2) begin
        assert (data_o == f_d2);
        if (!f_hs2) assert (valid_o);
        if (!valid_o) assert (f_idle2);
      end
      if (!f_burst && d_hs_q && idles_q == 3'd7) assert (f_gap_q >= 3'd3);
      if (idles_q > 3'd4) assert (f_gap_q >= idles_q - 3'd4);
      // and it is left out, from the fifth idle word on: a buffer that has filled up empties again
      assert (idles_q == (f_k < 4'd4 ? f_k[2:0] : {1'b1, f_k[1:0]}));
      if (!f_b2 && f_v2) assert (valid_o == !f_thin);
      // spare bits: only bit 8 is used, for the marker
      if (f_b2) for (int k = 0; k < 8; k++) assert (data_o[10*k+9] == 1'b0 && (k == 0 || data_o[10*k+8] == 1'b0));
      // the marker is in the word with the first half word kept after a cut, and in no other; never at 32 GT/s; two
      // cuts
      // never share a word; three half words of the run are in front of the cut
      if (f_b2) assert (data_o[8] == f_mout_q);
      if (f_burst) begin
        assert (!(f_ml[0] && f_ml[1]) && !(f_ml[1] && f_ml[2]));
        if (f_m[0]) assert ((f_same1 ? f_n1 - f_c1 - 3'd1 : f_len_q - f_cut_q) == 3'd3);
        if (f_m[1]) assert ((f_same2 ? f_n2 - f_c2 - 3'd1 : f_n1 - f_c1) == 3'd3);
      end
      if (!f_v2) assert (!valid_o);
      // the run counter of the detector, which is one word ahead, agrees with this one
      if (f_burst) begin
        assert (last_q == db);
        assert (run_q == (f_skp(f_r64_q, db) ? f_n2 : 3'd0));
        assert (keep_q[1] == !(f_skp(f_r64_q, db) && f_n2 == (f_r64_q ? 3'd5 : 3'd2)));
        assert (keep_q[0] == !((f_skp(f_r64_q, da) && f_n1 == (f_r64_q ? 3'd5 : 3'd2))
                               || (f_r64_q && !keep_q[1])));
      end
      // in the middle of a run: the 4th half word at 64 GT/s goes only if a 5th follows
      if (f_any_q) begin
        assert (f_kept_q && f_len_q != '0);
        if (f_rl_q && f_skp(1'b1, f_last_q) && f_len_q == 3'd4) assert (f_cut_q == 3'(f_burst && f_same1));
        else assert (f_right(f_rl_q, f_last_q, f_len_q, f_cut_q));
      end
      if (!f_burst) assert (run_q == '0);
    end
  end

  // The interesting cases are possible under the assumption above
  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_burst && !f_r64_q && !keep[0]);
      cover (f_burst && !f_r64_q && !keep[1]);
      cover (f_burst && f_r64_q && keep == 2'b00);
      cover (f_burst && f_r64_q && keep == 2'b01);
      cover (f_burst && f_r64_q && keep == 2'b10);
      cover (f_burst && hold_v_q && f_n == f_in_q - 8'd1 && n == 3'd3);
      cover (!f_b2 && f_v2 && !valid_o);
      cover (f_b2 && data_o[8]);
    end
  end
`endif

endmodule
