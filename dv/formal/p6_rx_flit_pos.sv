// 2.5 GT/s, Data Stream in Flit Mode: no Symbol of a flit is ever removed, whatever single Symbol is damaged
// (dv/formal/p6_rx_flit_pos.sby; §4.2.1.1.3). Two parts, each against a source that knows the true place of everything:
//   p6_rx_flit_pos    p6_rx_symalign of one Lane. Each Symbol in the buffer has a label, given by the source: its place in the
//                     flit or in the SKP Ordered Set. The labels move as the RTL moves the Symbols, so they tell what the RTL
//                     really does with them. The expectation comes from the labels, not from the counters of the RTL.
//   p6_rx_flit_words  p6_rx_data: words in, one flit for each place.
// Assumed: at most one damaged Symbol in 17 Symbol Times (in p6_rx_flit_words: over all Lanes, one in each word and the next);
// never words in three clocks in a row (a word of 8 Symbols lasts two PCLKs); Ordered Sets are not damaged.
module p6_rx_flit_pos
  import p6_mac_pkg::*;
#(
    parameter int unsigned N       = 128,       // Symbols of a flit on this Lane: 256 / width
    // 1: the first Symbol behind a SKP Ordered Set may be damaged into a SKP too
    parameter bit          SKP_END = 1'b0
) (
    input logic                  clk,
    input logic                  rst_n,
    input logic                  valid_i,
    input sym_t [0:0][7:0]       rnd_i,         // Symbols in flits
    input logic [0:0][7:0]       bad_i,         // this one is damaged
    input logic [7:0]            os_i,          // a SKP Ordered Set follows the flit that ends here
    input logic [2:0]            len_i          // with so many SKP Symbols (1 to 5, §4.2.8.1)
);
  localparam int unsigned NL = 1, PW = $clog2(N), D = 24;
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb assume (rst_n == f_past);
  logic [1:0] v_q;
  always_ff @(posedge clk) v_q <= {v_q[0], valid_i};
  always_comb assume (!(valid_i && v_q == 2'b11) && len_i >= 3'd1 && len_i <= 3'd5);

  typedef struct packed {
    logic os;                                   // in a SKP Ordered Set, else in a flit
    logic com;                                  // its COM
    logic [2:0] rem;                            // SKP Symbols still to come after this one
    logic [PW-1:0] pos;                         // place in the flit
  } lab_t;
  function automatic lab_t nxt(input lab_t a, input logic os, input logic [2:0] len);
    nxt = '0;
    if (a.os && a.rem != '0) begin
      nxt.os = 1'b1;
      nxt.rem = a.rem - 3'd1;
    end else if (!a.os && 32'(a.pos) == N - 1 && os) begin
      nxt.os = 1'b1;
      nxt.com = 1'b1;
      nxt.rem = len;
    end else if (!a.os && 32'(a.pos) != N - 1) nxt.pos = a.pos + PW'(1);
  endfunction
  function automatic logic follows(input lab_t a, input lab_t b);
    follows = b == nxt(a, 1'b0, 3'd0);
    for (int n = 1; n < 6; n++) if (b == nxt(a, 1'b1, 3'(n))) follows = 1'b1;
  endfunction

  // ---- the source
  lab_t src_q, src_d;                           // label of the next Symbol
  lab_t [7:0] lab;
  sym_t [NL-1:0][7:0] word;
  logic [4:0] gap_q, gap_d;                     // Symbol Times since the last damaged one, up to 31
  logic f_ok;
  always_comb begin
    src_d = src_q;
    gap_d = gap_q;
    f_ok = 1'b1;
    for (int b = 0; b < 8; b++) begin
      lab[b] = src_d;
      for (int l = 0; l < int'(NL); l++) begin
        word[l][b] = rnd_i[l][b];
        if (src_d.os) begin
          word[l][b].err = 1'b0;
          word[l][b].k = 1'b1;
          word[l][b].d = src_d.com ? K_COM : K_SKP;
          if (bad_i[l][b]) f_ok = 1'b0;
        end else if (!bad_i[l][b] && !is_d(rnd_i[l][b])) f_ok = 1'b0;
      end
      gap_d = gap_d == '1 ? gap_d : gap_d + 5'd1;
      for (int l = 0; l < int'(NL); l++) begin
        if (bad_i[l][b]) begin
          if (gap_d < 5'd17) f_ok = 1'b0;
          gap_d = '0;
          if (!SKP_END && src_d.pos == '0 && is_k(rnd_i[l][b], K_SKP)) f_ok = 1'b0;
        end
      end
      src_d = nxt(src_d, os_i[b], len_i);
    end
  end
  always_comb if (valid_i) assume (f_ok);

  // ---- the design
  logic [NL-1:0] out_now, skp_now, ovf;
  logic [NL-1:0][3:0] drop;
  logic [NL-1:0][4:0] cnt, base, since;
  sym_t [NL-1:0][D-1:0] bu;
  /* verilator lint_off PINCONNECTEMPTY */
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    p6_rx_symalign u_al (
        .clk       (clk),
        .rst_n     (rst_n),
        .stream_i  (1'b1),
        .flush_i   (1'b0),
        .valid_i   (valid_i && rst_n),
        .syms_i    (word[l]),
        .stamp_i   ('0),
        .valid_o   (),
        .syms_o    (),
        .stamp_o   (),
        .skp_o     (),
        .overflow_o()
    );
    assign out_now[l] = u_al.out_now;
    assign skp_now[l] = u_al.skp_now;
    assign drop[l]    = u_al.drop;
    assign cnt[l]     = u_al.cnt_q;
    assign base[l]    = u_al.base;
    assign since[l]   = u_al.since_q;
    assign ovf[l]     = u_al.ovf;
    for (genvar i = 0; i < int'(D); i++) begin : g_b
      assign bu[l][i] = u_al.buf_q[i];
    end
  end
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- the labels move with the Symbols
  lab_t [D-1:0] f_lab;
  logic [D-1:0] f_bad;                          // damaged on some Lane
  logic [4:0] f_gone;                           // Symbol Times from the last damaged one that has left to the front
  logic [7:0] bad_any;
  always_comb begin
    bad_any = '0;
    for (int l = 0; l < int'(NL); l++) bad_any = bad_any | bad_i[l];
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      src_q  <= '0;                             // the stream starts with a flit
      gap_q  <= '1;
      f_lab  <= '0;
      f_bad  <= '0;
      f_gone <= '1;
    end else begin
      for (int i = 0; i < int'(D); i++) begin
        if (i + int'(drop[0]) < int'(D)) begin
          f_lab[i] <= f_lab[i+int'(drop[0])];
          f_bad[i] <= f_bad[i+int'(drop[0])];
        end
        if (valid_i && i >= int'(base[0]) && i < int'(base[0]) + 8) begin
          f_lab[i] <= lab[3'(i-int'(base[0]))];
          f_bad[i] <= bad_any[3'(i-int'(base[0]))];
        end
      end
      if (valid_i) begin
        src_q <= src_d;
        gap_q <= gap_d;
      end
      f_gone <= 6'(f_gone) + 6'(drop[0]) > 6'd31 ? 5'd31 : f_gone + 5'(drop[0]);
      for (int i = 0; i < 8; i++) if (i < int'(drop[0]) && f_bad[i]) f_gone <= 5'(drop[0]) - 5'(i);
    end
  end

  // ---- the rule
  always_comb begin
    if (rst_n) begin
      for (int l = 0; l < int'(NL); l++) begin
        assert (!ovf[l]);
        // removed: only the Symbols of a SKP Ordered Set, all of them
        if (drop[l] != '0 && !out_now[l]) begin
          for (int i = 0; i < 8; i++) if (i < int'(drop[l])) assert (f_lab[i].os);
          assert (skp_now[l] && f_lab[0].com && f_lab[0].rem + 4'd1 == drop[l]);
        end
        // a word that goes out: 8 Symbols of one flit, in order, from a multiple of 8 on
        if (out_now[l]) begin
          for (int i = 0; i < 8; i++) assert (!f_lab[i].os && f_lab[i].pos[2:0] == 3'(i) &&
                                              f_lab[i].pos[PW-1:3] == f_lab[0].pos[PW-1:3]);
        end
        // no wait without an end: a whole word in the buffer, with the first Symbol of the next one, goes on
        if (cnt[l] >= 5'd9) assert (drop[l] != '0);
      end
    end
  end
  // ---- helper invariants
  lab_t f_front;
  assign f_front = cnt[0] != '0 ? f_lab[0] : src_q;
  always_comb begin
    if (rst_n) begin
      assert (cnt[0] <= 5'(D) && (v_q == 2'b11 || cnt[0] <= 5'd22));
      assert (f_front.os ? f_front.com : f_front.pos[2:0] == '0);
      for (int i = 0; i < int'(D); i++) begin
        if (i < int'(cnt[0])) begin
          assert (follows(f_lab[i], i + 1 < int'(cnt[0]) ? f_lab[(i+1)%D] : src_q));
          assert (f_lab[i].os ? f_lab[i].pos == '0 && f_lab[i].rem <= 3'd5 && !(f_lab[i].com && f_lab[i].rem == '0)
                              : !f_lab[i].com && f_lab[i].rem == '0);
          if (f_bad[i]) begin
            assert (!f_lab[i].os && 6'(f_gone) + 6'(i) >= 6'd17 && 6'(gap_q) + 6'(i) + 6'd1 <= 6'(cnt[0]));
            for (int k = 0; k < int'(D); k++) if (k > i && k < int'(cnt[0]) && k < i + 17) assert (!f_bad[k]);
          end
          for (int l = 0; l < int'(NL); l++) begin
            if (f_lab[i].os) assert (is_k(bu[l][i], f_lab[i].com ? K_COM : K_SKP));
            else if (!f_bad[i]) assert (is_d(bu[l][i]));
            else if (!SKP_END && f_lab[i].pos == '0) assert (!is_k(bu[l][i], K_SKP));
          end
        end
      end
      assert (src_q.os ? src_q.pos == '0 && src_q.rem <= 3'd5 && !(src_q.com && src_q.rem == '0)
                       : !src_q.com && src_q.rem == '0);
      for (int l = 0; l < int'(NL); l++) assert (since[l] == '1 || since[l] >= f_gone);
      assert (6'(gap_q) + 6'd1 <= 6'(f_gone) + 6'(cnt[0]) || f_gone == '1);
    end
  end
  always_ff @(posedge clk) begin
    cover (rst_n && out_now[0] && f_bad[7:0] != '0 && f_lab[0].pos != '0);
    cover (rst_n && skp_now[0] && f_lab[4'(drop[0])].pos == '0);
  end
endmodule

module p6_rx_flit_words
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 2
) (
    input logic                  clk,
    input logic                  rst_n,
    input logic                  valid_i,
    input sym_t [NL-1:0][7:0]    word_i,        // 8 Symbols of a flit on each Lane
    // a SKP Ordered Set was in front of this flit (removed by p6_rx_symalign)
    input logic                  skp_i
);
  localparam int unsigned NW = 32 / NL;         // words of a flit
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb assume (rst_n == f_past);

  // ---- the source: words of flits in order; one damaged Symbol in a word at most, and none in the word behind it
  logic [4:0] w_q;                              // number of the word in its flit
  logic hurt_q, hurt;
  logic [7:0] n_bad;
  always_comb begin
    n_bad = '0;
    for (int l = 0; l < int'(NL); l++) for (int b = 0; b < 8; b++) if (!is_d(word_i[l][b])) n_bad = n_bad + 8'd1;
    hurt = n_bad != '0;
    if (valid_i) assume (n_bad <= 8'd1 && !(hurt && hurt_q));
    if (skp_i) assume (w_q == '0);
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      w_q    <= '0;
      hurt_q <= 1'b0;
    end else if (valid_i) begin
      w_q    <= 32'(w_q) == NW - 1 ? '0 : w_q + 5'd1;
      hurt_q <= hurt;
    end
  end

  // ---- the design
  logic [NL-1:0][3:0] logical;
  logic dv, dskp, good, lost, cut;
  sym_t [NL-1:0][7:0] dw;
  /* verilator lint_off PINCONNECTEMPTY */
  for (genvar l = 0; l < int'(NL); l++) begin : g_lane
    assign logical[l] = 4'(l);
  end
  assign {dv, dw, dskp} = {valid_i && rst_n, word_i, skp_i};
  p6_rx_data #(
      .NL(NL)
  ) u_rxd (
      .clk         (clk),
      .rst_n       (rst_n),
      .valid_i     (dv),
      .word_i      (dw),
      .skp_i       (dskp),
      .plain_i     (1'b0),
      .stream_i    (1'b1),
      .mask_i      ('1),
      .logical_i   (logical),
      .wlog2_i     (3'($clog2(NL))),
      .flit_mode_i (1'b1),
      .idle_tail_i ('0),
      .flit_o      (),
      .flit_valid_o(good),
      .idle_flit_o (),
      .bad_flit_o  (),
      .cut_o       (cut),
      .lost_o      (lost),
      .idle_word_o (),
      .data_err_o  ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // one flit for each place: it goes up in the clock after its last word, and none is reported cut or lost
  logic f_done;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_done <= 1'b0;
    else f_done <= valid_i && 32'(w_q) == NW - 1;
  always_comb if (rst_n) assert (32'(w_q) < NW);
  always_comb if (rst_n) assert (good == f_done && !cut && !lost && u_rxd.fw_q == w_q && !u_rxd.prev_marker_q);
  always_ff @(posedge clk) cover (rst_n && good && hurt_q);
endmodule
