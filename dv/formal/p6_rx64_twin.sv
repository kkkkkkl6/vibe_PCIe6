// Formal top: two copies of p6_rx64_lane in the same state, chosen freely, get the same inputs, only word_i and
// mark_i differ, in a clock
// without valid_i. All their outputs and all their next states are the same: word_i has no effect in such a clock (DV-5). A
// clock with valid_i needs no proof: the inputs are the same then. So the induction step is the proof, for any history.
module p6_rx64_twin
  import p6_mac_pkg::*;
(
    input logic        clk,
    input logic        rst_n,
    input logic        valid_i,
    input logic [63:0] word_i,
    input logic [63:0] other_i,
    input logic        mark_i,
    input logic        other_mark_i,
    input logic        idle_i,
    input logic        precode_i,
    input logic [22:0] seed_i,
    input logic [10:0] slot_words_i,
    input logic        shift_ok_i,
    input logic        recover_i
);
  typedef struct packed {
    logic aligned;
    logic stream;
    logic ts_valid;
    logic eieos;
    logic eios;
    logic sds;
    logic skp;
    logic framing_err;
    logic out_valid;
  } ev_t;
  typedef struct packed {
    sym_t [7:0]  out;
    logic        marker;
    logic        first;
    logic [2:0]  len;
    logic        eios;
    logic [10:0] stamp;
  } word_t;
  ev_t   [1:0] ev;
  word_t [1:0] w;
  ts64_t [1:0] ts;
  for (genvar g = 0; g < 2; g++) begin : g_lane
    p6_rx64_lane u_lane (
        .clk          (clk),
        .rst_n        (rst_n),
        .valid_i      (valid_i),
        .word_i       (g == 0 ? word_i : other_i),
        .mark_i       (g == 0 ? mark_i : other_mark_i),
        .idle_i       (idle_i),
        .precode_i    (precode_i),
        .seed_i       (seed_i),
        .slot_words_i (slot_words_i),
        .shift_ok_i   (shift_ok_i),
        .recover_i    (recover_i),
        .aligned_o    (ev[g].aligned),
        .stream_o     (ev[g].stream),
        .ts_valid_o   (ev[g].ts_valid),
        .ts_o         (ts[g]),
        .eieos_o      (ev[g].eieos),
        .eios_o       (ev[g].eios),
        .sds_o        (ev[g].sds),
        .skp_o        (ev[g].skp),
        .framing_err_o(ev[g].framing_err),
        .out_valid_o  (ev[g].out_valid),
        .out_o        (w[g].out),
        .out_marker_o (w[g].marker),
        .out_first_o  (w[g].first),
        .out_len_o    (w[g].len),
        .out_eios_o   (w[g].eios),
        .out_stamp_o  (w[g].stamp)
    );
  end
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  always_comb assume (!valid_i);
  always_comb begin
    if (rst_n && f_past) begin
      assert (ev[0] == ev[1]);
      if (ev[0].out_valid) assert (w[0] == w[1]);
      if (ev[0].ts_valid) assert (ts[0] == ts[1]);
    end
  end
  // invariant: every register is the same (a_q only matters while it is valid)
`define SAME(r) assert (g_lane[0].u_lane.r == g_lane[1].u_lane.r)
  always_comb begin
    if (rst_n && f_past) begin
      `SAME(w1_q);
      `SAME(w2_q);
      `SAME(v1_q);
      `SAME(off_q);
      `SAME(aligned_q);
      `SAME(stream_q);
      `SAME(cnt_q);
      `SAME(a_qv);
      if (g_lane[0].u_lane.a_qv) `SAME(a_q);
      if (g_lane[0].u_lane.a_qv) `SAME(a_m_q);
      `SAME(short_q);
      `SAME(len_q);
      `SAME(a_cnt_q);
      `SAME(skip_q);
      `SAME(ut_q);
      `SAME(pos_q);
      `SAME(last_q);
      `SAME(tsk_q);
      `SAME(words_q);
      `SAME(first_q);
      `SAME(sds_seen_q);
      `SAME(mk_q);
      `SAME(ign_ts_q);
      `SAME(h0_q);
      `SAME(h0dc_q);
      // decoder and scrambler (black boxes): the same inputs in every clock in which they are used ...
      `SAME(dec_v);
      `SAME(realign);
      if (g_lane[0].u_lane.dec_v) begin
        `SAME(kind);
        `SAME(scr);
        `SAME(adv);
        `SAME(init);
      end
    end
  end
  // ... so the same outputs
  always_comb begin
    if (g_lane[0].u_lane.dec_v) assume (g_lane[0].u_lane.pre_desc == g_lane[1].u_lane.pre_desc);
    if (g_lane[0].u_lane.dec_v) assume (g_lane[0].u_lane.dec == g_lane[1].u_lane.dec);
  end
`undef SAME
endmodule
