// Lane-to-lane deskew (§4.2.5.12) for the configured lanes.
// Each lane writes its aligned words into a small FIFO. While not aligned, the reader drops words
// until every configured lane shows the first word of a TS (marker) at its head; the heads belong
// to the same TS when their arrival times (stamp_i, in symbol times) are at most 7 symbol times
// apart: the allowed lane-to-lane skew is 20 ns = 5 symbol times at 2.5 GT/s (§4.2.5.12; LRX-SKEW,
// Table 8-11), and TS COMs on one lane are 16 symbol times apart, so heads of different TSs are at least
// 11 symbol times apart. (A stamp of word granularity cannot tell these apart: a lane that comes
// up one TS later can show a stamp only one word away.) Then all FIFOs are read together, one word
// per lane per read, which keeps the lanes in step. Markers seen later are checked again; a
// mismatch, a full FIFO or clear_i starts over. In a Data Stream at 2.5 GT/s (stream_i) they are not checked: one wrong bit
// can make a flit look like a marker on one Lane, and no TS would come to align the Lanes again.
//
// L0p = 1 (32 and 64 GT/s, §4.2.6.7): the set of Lanes that carry the Data Stream changes here, at an Ordered Set slot,
// where all Lanes are in step. act_o and wl_o belong to the word that goes out with them.
//   smaller  the Lanes that go away have an EIOS at the heads where the others have the first word after the SKP. They
//            must be exactly the Lanes of the width agreed (dn_ok_i, dn_wl_i); else l0p_err_o
//   larger   a Lane that comes back is stored from its first Data Stream word on. When one of them had its SDS, the
//            stream waits at the next first word after a SKP until all of them have theirs, and goes on together. A
//            Lane that waits until its FIFO is full: l0p_err_o
// Here the Lanes are in step, so what they show at an Ordered Set slot is compared (32 and 64 GT/s, §4.2.3.2, §4.2.2.3.4):
//   stream_end_o  a Lane in use shows an EIEOS (or anything else that is no flit data and no EIOS): the Data Stream is over
//   l0p_err_o     also if other Lanes go on with the Data Stream or have an EIOS then, or if the SKP Ordered Sets in front
//                 of this word did not have the same length on all Lanes in use (len_i, 64 GT/s)
module p6_rx_deskew
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL    = 4,
    parameter int unsigned D     = 8,    // words per lane FIFO (power of two)
    parameter int unsigned SW    = 7,    // stamp width (symbol times, modulo 2^SW)
    parameter bit          L0P   = 1'b0,
    parameter int unsigned LIMIT = 7     // heads at most LIMIT symbol times apart are the same marker
) (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                clear_i,
    input  logic                stream_i,     // 2.5 GT/s, L0 in Flit Mode
    input  logic [NL-1:0]       mask_i,       // configured lanes
    input  logic [NL-1:0]       valid_i,
    input  sym_t [NL-1:0][7:0]  word_i,
    input  logic [NL-1:0][SW-1:0] stamp_i,    // arrival time of each word, symbol times mod 2^SW
    input  logic [NL-1:0]       skp_i,
    input  logic [NL-1:0]       marker_i,
    // L0p
    input  logic [NL-1:0][3:0]  logical_i,
    input  logic [2:0]          wlog2_i,      // configured width
    input  logic [NL-1:0]       first_i,      // first word of the Data Stream after a SKP
    input  logic [NL-1:0][2:0]  len_i,        // with first_i: length of that SKP Ordered Set, or 0
    input  logic [NL-1:0]       eios_i,       // the word is part of an EIOS
    input  logic [NL-1:0]       sds_i,        // pulse: SDS on this Lane
    input  logic                dn_ok_i,
    input  logic [2:0]          dn_wl_i,
    input  logic                up_ok_i,
    input  logic [2:0]          up_wl_i,
    output logic [NL-1:0]       act_o,
    output logic [2:0]          wl_o,
    output logic                l0p_err_o,
    output logic                stream_end_o, // pulse, L0P = 1
    output logic                valid_o,
    output sym_t [NL-1:0][7:0]  word_o,
    output logic                skp_o,
    output logic                marker_o,
    output logic                aligned_o,
    output logic                misalign_o   // pulse: alignment lost
);

  localparam int unsigned AW = $clog2(D);

  // entry = {len, eios, first, skp, marker, stamp, word}
  localparam int unsigned EW = 7 + SW + 80;
  localparam int unsigned B_MARK = SW + 80, B_SKP = SW + 81, B_FIRST = SW + 82, B_EIOS = SW + 83,
                          B_LEN = SW + 84;

  logic [EW-1:0] mem[NL][D];
  logic [AW:0] wp_q[NL], rp_q[NL];
  logic [NL-1:0] nonempty, full, pop;
  logic [EW-1:0] head[NL];
  logic aligned_q;

  // ---- Lanes in use: the configured ones, or fewer (L0p)
  logic narrow_q;
  logic [NL-1:0] act_q, act, side, want_dn, sds_q, open_q, wr;
  logic [2:0] wl_q, wl;
  logic drop, join_now, join_wait, l0p_bad;
  logic [3:0] wait_q;
  assign act = (L0P && narrow_q) ? act_q : mask_i;
  assign wl = (L0P && narrow_q) ? wl_q : wlog2_i;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      side[l] = L0P && narrow_q && up_ok_i && mask_i[l] && !act[l] && 32'(logical_i[l]) < (1 << up_wl_i);
      want_dn[l] = act[l] && 32'(logical_i[l]) >= (1 << dn_wl_i);
      wr[l] = valid_i[l] && (act[l] || (side[l] && !full[l] && (first_i[l] || open_q[l])));
    end
  end

  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      nonempty[l] = wp_q[l] != rp_q[l];
      full[l] = (wp_q[l] - rp_q[l]) == (AW + 1)'(D);
      head[l] = mem[l][rp_q[l][AW-1:0]];
    end
  end

  // ---- read decision
  logic all_ready, all_marker, any_marker, same_ts, any_full;
  logic signed [SW:0] dmin, dmax;
  logic [SW-1:0] ref_stamp;
  logic [NL-1:0] is_min;

  always_comb begin
    logic signed [SW:0] d;
    logic first;
    all_ready = 1'b1;
    all_marker = 1'b1;
    any_marker = 1'b0;
    any_full = 1'b0;
    ref_stamp = '0;
    first = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      if (act[l]) begin
        if (!nonempty[l]) all_ready = 1'b0;
        if (!head[l][B_MARK]) all_marker = 1'b0;
        if (nonempty[l] && head[l][B_MARK]) any_marker = 1'b1;
        if (full[l]) any_full = 1'b1;
        if (first) ref_stamp = head[l][80+:SW];
        first = 1'b0;
      end
    end
    if (act == '0) all_ready = 1'b0;
    dmin = (SW + 1)'((1 << (SW - 1)) - 1);
    dmax = -(SW + 1)'((1 << (SW - 1)) - 1);
    for (int l = 0; l < int'(NL); l++) begin
      d = (SW + 1)'(signed'(SW'(head[l][80+:SW] - ref_stamp)));
      if (act[l]) begin
        if (d < dmin) dmin = d;
        if (d > dmax) dmax = d;
      end
    end
    for (int l = 0; l < int'(NL); l++) begin
      d = (SW + 1)'(signed'(SW'(head[l][80+:SW] - ref_stamp)));
      is_min[l] = act[l] && d == dmin;
    end
    same_ts = (dmax - dmin) <= (SW + 1)'(LIMIT);
  end

  // ---- L0p: what the heads say
  logic [NL-1:0] h_eios, h_end;
  logic mixed, unequal;
  logic [2:0] h_len;
  logic h_first;
  always_comb begin
    h_eios = '0;
    h_end = '0;
    h_first = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      h_eios[l] = act[l] && nonempty[l] && head[l][B_EIOS];
      h_end[l] = L0P && aligned_q && all_ready && act[l] && !head[l][B_EIOS] && head[l][8];  // K flag of symbol 0
      if (act[l] && !head[l][B_FIRST]) h_first = 1'b0;
    end
    mixed = h_end != '0 && (act & ~h_end) != '0;
    h_len = '0;
    unequal = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (act[l]) h_len = head[l][B_LEN+:3];
    for (int l = 0; l < int'(NL); l++)
      if (L0P && aligned_q && all_ready && h_first && act[l] && head[l][B_LEN+:3] != h_len) unequal = 1'b1;
    drop = 1'b0;
    join_now = 1'b0;
    join_wait = 1'b0;
    l0p_bad = 1'b0;
    if (L0P && aligned_q && |(side & full)) l0p_bad = 1'b1;    // it waits for longer than any skew allowed
    else if (L0P && aligned_q && all_ready) begin
      if (h_eios != '0 && h_eios != act) begin
        drop = dn_ok_i && h_eios == want_dn && h_end == '0;
        l0p_bad = !drop;
      end else if (h_first && |(sds_q & side)) begin
        join_now = (side & ~nonempty) == '0;
        l0p_bad = !join_now && wait_q == '1;
        join_wait = !join_now;
      end
    end
  end

  logic read_all, lose;
  always_comb begin
    pop = '0;
    read_all = 1'b0;
    lose = 1'b0;
    if (any_full) begin
      lose = aligned_q;
    end else if (drop || join_now || join_wait || l0p_bad) begin
      lose = l0p_bad;                     // no word goes out while the set of Lanes changes
    end else if (aligned_q) begin
      if (all_ready) begin
        if (any_marker && !(all_marker && same_ts) && !stream_i) lose = 1'b1;
        else begin
          read_all = 1'b1;
          pop = act;
        end
      end
    end else begin
      // searching: drop non-marker heads; when all heads are markers, keep the oldest in step
      for (int l = 0; l < int'(NL); l++) begin
        if (act[l] && nonempty[l] && !head[l][B_MARK]) pop[l] = 1'b1;
      end
      if (all_ready && all_marker) begin
        if (same_ts) begin
          read_all = 1'b1;
          pop = act;
        end else pop = is_min;
      end
    end
  end

  // ---- FIFOs
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int l = 0; l < int'(NL); l++) begin
        wp_q[l] <= '0;
        rp_q[l] <= '0;
      end
      aligned_q  <= 1'b0;
      valid_o    <= 1'b0;
      word_o     <= '0;
      skp_o      <= 1'b0;
      marker_o   <= 1'b0;
      misalign_o <= 1'b0;
      narrow_q   <= 1'b0;
      act_q      <= '0;
      wl_q       <= '0;
      sds_q      <= '0;
      open_q     <= '0;
      wait_q     <= '0;
      act_o      <= '0;
      wl_o       <= '0;
      l0p_err_o  <= 1'b0;
      stream_end_o <= 1'b0;
    end else begin
      l0p_err_o  <= L0P && (l0p_bad || mixed || unequal) && !clear_i;
      stream_end_o <= h_end != '0 && !clear_i;
      act_o      <= act;
      wl_o       <= wl;
      wait_q     <= join_wait ? wait_q + 4'd1 : '0;
      sds_q      <= (sds_q | sds_i) & side;
      open_q     <= (open_q | (wr & side)) & side;
      valid_o    <= 1'b0;
      misalign_o <= 1'b0;
      if (clear_i || any_full) begin
        for (int l = 0; l < int'(NL); l++) begin
          wp_q[l] <= '0;
          rp_q[l] <= '0;
        end
        aligned_q <= 1'b0;
        narrow_q <= 1'b0;
        misalign_o <= lose;
      end else begin
        for (int l = 0; l < int'(NL); l++) begin
          if (wr[l]) begin
            mem[l][wp_q[l][AW-1:0]] <= {len_i[l], eios_i[l], first_i[l], skp_i[l], marker_i[l], stamp_i[l], word_i[l]};
            wp_q[l] <= wp_q[l] + 1'b1;
          end
          if (pop[l]) rp_q[l] <= rp_q[l] + 1'b1;
          // an EIOS and what may follow it is not needed; nor what came on a Lane that did not join after all
          if ((drop && h_eios[l]) || (L0P && !act[l] && !side[l])) begin
            wp_q[l] <= '0;
            rp_q[l] <= '0;
          end
        end
        if (drop) begin
          narrow_q <= 1'b1;
          act_q    <= act & ~h_eios;
          wl_q     <= dn_wl_i;
        end else if (join_now) begin
          narrow_q <= (act | side) != mask_i;
          act_q    <= act | side;
          wl_q     <= up_wl_i;
        end
        if (lose) begin
          aligned_q  <= 1'b0;
          misalign_o <= 1'b1;
        end else if (read_all) begin
          aligned_q <= 1'b1;
          valid_o   <= 1'b1;
          skp_o     <= 1'b0;
          marker_o  <= all_marker;
          for (int l = 0; l < int'(NL); l++) begin
            word_o[l] <= head[l][79:0];
            if (act[l] && head[l][B_SKP]) skp_o <= 1'b1;
          end
        end
      end
    end
  end

  assign aligned_o = aligned_q;


`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_rx_deskew.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

`ifndef P6_F_SHUT                            // task shut: only the last property of this file
  // FIFO bounds: occupancy never above D, nothing popped from an empty FIFO, all lanes read
  // together when a word goes out.
  always_comb begin
    if (rst_n) begin
      for (int l = 0; l < int'(NL); l++) begin
        assert ((wp_q[l] - rp_q[l]) <= (AW + 1)'(D));
        if (pop[l] && !clear_i && !any_full) assert (nonempty[l] && act[l]);
      end
      if (read_all) assert (all_ready && pop == act);
      if (aligned_q && !any_full && !clear_i && pop != '0) assert (read_all);
    end
  end

  // L0p: the Lanes in use are always the logical Lanes 0 to width - 1; a Lane joins with its first Data Stream word
  if (L0P) begin : g_f_l0p
    logic [NL-1:0] f_mask, f_side;
    logic [NL-1:0][3:0] f_log;
    logic [2:0] f_wl;
    logic f_join;
    always_ff @(posedge clk) begin
      f_mask <= f_mask;
      f_log  <= f_log;
      f_wl   <= f_wl;
      f_join <= join_now && !clear_i && !any_full && rst_n;
      f_side <= side;
    end
    always_comb begin
      assume (mask_i == f_mask && logical_i == f_log && wlog2_i == f_wl && 32'(f_wl) <= $clog2(NL));
      for (int l = 0; l < int'(NL); l++) begin
        assume (mask_i[l] == (32'(logical_i[l]) < (1 << f_wl)));
        for (int k = 0; k < l; k++) assume (logical_i[l] != logical_i[k]);
      end
      if (dn_ok_i) assume (dn_wl_i < wl);           // p6_l0p: rx_dn_o, rx_up_o
      if (up_ok_i) assume (up_wl_i > wl && up_wl_i <= f_wl);
      if (rst_n) begin
        for (int l = 0; l < int'(NL); l++) begin
          assert (act[l] == (mask_i[l] && 32'(logical_i[l]) < (1 << wl)));
          if (f_join && f_side[l]) assert (act[l] && nonempty[l] && head[l][B_FIRST]);
          if (!act[l] && nonempty[l]) assert (head[l][B_FIRST]);
          if (!act[l] && open_q[l]) assert (nonempty[l]);
          // no word of a Lane that comes back is lost without an error
          if (aligned_q && !any_full && side[l] && open_q[l] && valid_i[l] && !wr[l]) assert (l0p_bad && lose);
        end
        assert (wl <= f_wl);
      end
    end
  end

  if (!L0P) begin : g_f_data
    // Data integrity: the f_n-th word written to Lane f_l (both chosen freely), if it leaves the FIFO in a lock-step
    // read, appears on word_o[f_l] unchanged. (Words dropped while searching are dropped on purpose.)
    logic [15:0] f_n;
    logic [$clog2(NL)-1:0] f_l;
    always_ff @(posedge clk) begin
      f_n <= f_n;  // arbitrary constants (no reset)
      f_l <= f_l;
    end
    logic [15:0] f_wr, f_rd;
    logic f_in, f_clean, f_check;
    logic [EW-1:0] f_data;
    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        f_wr <= '0;
        f_rd <= '0;
        f_in <= 1'b0;
        f_clean <= 1'b1;
        f_check <= 1'b0;
        f_data <= '0;
      end else begin
        f_check <= 1'b0;
        if (clear_i || any_full || f_wr == 16'hFFFF) f_clean <= 1'b0;
        else begin
          if (wr[f_l]) begin
            f_wr <= f_wr + 16'd1;
            if (f_wr == f_n) begin
              f_in <= 1'b1;
              f_data <= {len_i[f_l], eios_i[f_l], first_i[f_l], skp_i[f_l], marker_i[f_l], stamp_i[f_l], word_i[f_l]};
            end
          end
          if (pop[f_l]) begin
            f_rd <= f_rd + 16'd1;
            if (f_rd == f_n && read_all && f_clean) f_check <= 1'b1;
          end
        end
      end
    end
    always_comb begin
      if (rst_n && f_clean) begin
        assert (f_rd <= f_wr);
        assert (32'(f_wr - f_rd) <= D);
        assert ((wp_q[f_l] - rp_q[f_l]) == (AW + 1)'(f_wr - f_rd));
        assert (f_in == (f_wr > f_n));
        if (f_in && f_rd <= f_n) assert (mem[f_l][(rp_q[f_l] + (AW + 1)'(f_n - f_rd)) % D] == f_data);
        if (pop[f_l] && f_rd == f_n && f_in) assert (head[f_l] == f_data);
      end
      if (rst_n && f_check) assert (valid_o && word_o[f_l] == f_data[79:0]);
    end
  end

  // The Lanes go out together only from heads that belong together: when the search ends, every head is a marker and
  // any two
  // arrival times are at most LIMIT apart; and it does end then. Later markers are checked in the same way.
  logic f_near, f_ready, f_marks, f_anym;
  always_comb begin
    f_near  = 1'b1;
    f_ready = act != '0;
    f_marks = 1'b1;
    f_anym  = 1'b0;
    for (int l = 0; l < int'(NL); l++) begin
      if (act[l]) begin
        if (wp_q[l] == rp_q[l]) f_ready = 1'b0;
        if (!head[l][B_MARK]) f_marks = 1'b0;
        if (head[l][B_MARK]) f_anym = 1'b1;
        for (int k = 0; k < int'(NL); k++)
          if (act[k] && 32'(SW'(head[l][80+:SW] - head[k][80+:SW])) > LIMIT &&
              32'(SW'(head[k][80+:SW] - head[l][80+:SW])) > LIMIT) f_near = 1'b0;
      end
    end
    if (rst_n && !any_full && !clear_i && !drop && !join_now && !join_wait && !l0p_bad) begin
      if (!aligned_q && read_all) assert (f_ready && f_marks && f_near);
      if (aligned_q && read_all && f_anym) assert ((f_marks && f_near) || stream_i);
      if (aligned_q && f_ready && !f_anym) assert (read_all);
      if (!aligned_q && f_ready) assert (pop != '0);
    end
  end

  // The alignment is given up only for a reason, and always reported: a FIFO that is really full, markers that do not
  // fit, or
  // (L0p) Lanes that leave or join against the agreement. Else every word that is there on all Lanes goes out.
  // Without this
  // check all flits could disappear here and nothing else in this file would see it. In L0 at 2.5 GT/s (stream_i) a
  // marker is
  // no reason: a wrong Symbol inside a flit can look like one and is left to the FEC (§4.2.1.1.3, FV-9).
  logic f_lost, f_afull;
  always_comb begin
    f_afull = 1'b0;
    for (int l = 0; l < int'(NL); l++) if (act[l] && 32'((AW + 1)'(wp_q[l] - rp_q[l])) == D) f_afull = 1'b1;
    if (rst_n) begin
      assert (any_full == f_afull);
      if (aligned_q && !f_afull && f_ready && (stream_i || !f_anym || (f_marks && f_near)) && !drop && !join_now
          && !join_wait && !l0p_bad)
        assert (read_all && !lose);
      if (aligned_q && lose) assert (f_afull || l0p_bad || (!stream_i && f_anym && !(f_marks && f_near)));
      if (!L0P) assert (!drop && !join_now && !join_wait && !l0p_bad);
      if (f_past && f_lost) assert (misalign_o && !aligned_q);
    end
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_lost <= 1'b0;
    else f_lost <= lose && !clear_i;

  // Data, with and without L0p: place f_sl of the FIFO of Lane f_la (both chosen freely) keeps what was written last,
  // a write
  // goes to the end of the FIFO, and the words that go out are the heads, each on its own Lane
  logic [$clog2(NL)-1:0] f_la;
  logic [AW-1:0] f_sl;
  logic [EW-1:0] f_ent;
  logic f_seen, f_out, f_oact, f_oskp;
  logic [79:0] f_ow;
  always_ff @(posedge clk) begin
    f_la   <= f_la;
    f_sl   <= f_sl;
    f_ow   <= head[f_la][79:0];
    f_oact <= act[f_la];
    f_oskp <= 1'b0;
    for (int l = 0; l < int'(NL); l++) if (act[l] && head[l][B_SKP]) f_oskp <= 1'b1;
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_seen <= 1'b0;
      f_out  <= 1'b0;
      f_ent  <= '0;
    end else begin
      f_out <= read_all && !clear_i && !any_full;
      if (wr[f_la] && !clear_i && !any_full && wp_q[f_la][AW-1:0] == f_sl) begin
        f_seen <= 1'b1;
        f_ent  <= {len_i[f_la], eios_i[f_la], first_i[f_la], skp_i[f_la], marker_i[f_la], stamp_i[f_la], word_i[f_la]};
      end
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (f_seen) assert (mem[f_la][f_sl] == f_ent);
      assert (valid_o == f_out);
      if (f_out && f_oact) assert (word_o[f_la] == f_ow);
      if (f_out) assert (skp_o == f_oskp);
    end
  end

  // What the Lanes in use show together at their heads (L0P, FV-12 and DE-2). fe_rdy: aligned, and all of them have a
  // word;
  // fe_k: no flit data and no EIOS; fe_first, fe_len: first word after a SKP Ordered Set, and the length of that
  logic fe_rdy, fe_bad, fe_first, fe_out;
  logic [NL-1:0] fe_act, fe_k;
  logic [NL-1:0][2:0] fe_len;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {fe_rdy, fe_bad, fe_first, fe_out, fe_act, fe_k, fe_len} <= '0;
    else begin
      fe_rdy   <= L0P && aligned_q && act != '0 && !clear_i;
      fe_first <= 1'b1;
      for (int l = 0; l < int'(NL); l++) begin
        if (act[l] && wp_q[l] == rp_q[l]) fe_rdy <= 1'b0;
        if (act[l] && !mem[l][rp_q[l][AW-1:0]][B_FIRST]) fe_first <= 1'b0;
        fe_k[l]   <= act[l] && mem[l][rp_q[l][AW-1:0]][8] && !mem[l][rp_q[l][AW-1:0]][B_EIOS];
        fe_len[l] <= mem[l][rp_q[l][AW-1:0]][B_LEN+:3];
      end
      fe_act <= act;
      fe_bad <= l0p_bad && !clear_i;
      fe_out <= read_all && aligned_q && !clear_i && !any_full;
    end
  end
  logic fe_mixed, fe_uneq;
  always_comb begin
    fe_mixed = fe_rdy && fe_k != '0 && fe_k != fe_act;
    fe_uneq = 1'b0;
    for (int a = 0; a < int'(NL); a++)
      for (int b = 0; b < int'(NL); b++)
        if (fe_rdy && fe_first && fe_act[a] && fe_act[b] && fe_len[a] != fe_len[b]) fe_uneq = 1'b1;
    if (rst_n && f_past) begin
      // the Data Stream is over on a Lane in use: reported with the word, and never without a reason
      assert (stream_end_o == (fe_rdy && fe_k != '0));
      // over on some Lanes only, or SKP Ordered Sets of unequal length: a Framing Error, and no other new reason for
      // one
      assert (l0p_err_o == (L0P && (fe_bad || fe_mixed || fe_uneq)));
      // every word that goes out in step was looked at
      if (L0P && fe_out) assert (fe_rdy && valid_o);
    end
  end

`else
  // After a clear or a loss of alignment nothing goes out until every Lane has shown a marker (first word of a TS)
  // that came
  // after it: so no word from behind a gap reaches the flit layer (DE-3). f_new[l]: a marker came in on Lane l since
  // then
  logic [NL-1:0] f_new, f_hasm;                 // f_hasm: one of them is still in the FIFO
  logic f_shut;                                 // cleared, no word has gone out since
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_new  <= '0;
      f_shut <= 1'b1;
    end else if (clear_i || any_full) begin
      f_new  <= '0;
      f_shut <= 1'b1;
    end else begin
      if (lose) f_shut <= 1'b1;
      else if (read_all) f_shut <= 1'b0;
      for (int l = 0; l < int'(NL); l++) if (wr[l] && marker_i[l]) f_new[l] <= 1'b1;
    end
  end
  // a word went out in the clock before the clear: it is from before the gap
  logic f_clr;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_clr <= 1'b1;
    else f_clr <= clear_i || any_full || (f_clr && !read_all);
  logic f_vo;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_vo <= 1'b0;
    else f_vo <= read_all && !clear_i && !any_full;
  always_comb begin
    for (int l = 0; l < int'(NL); l++) begin
      f_hasm[l] = 1'b0;
      for (int d = 0; d < int'(D); d++)
        if (d < int'((AW + 1)'(wp_q[l] - rp_q[l])) && mem[l][AW'(rp_q[l] + (AW + 1)'(d))][B_MARK]) f_hasm[l] = 1'b1;
    end
    if (rst_n && f_past) begin
      assert (aligned_q == !f_shut);
      for (int l = 0; l < int'(NL); l++) assert (32'((AW + 1)'(wp_q[l] - rp_q[l])) <= D);
      assert (valid_o == f_vo);
      // f_clr: cleared, nothing out since. With L0p the full width counts again then
      if (f_clr) assert (!aligned_q && !(L0P && narrow_q));
      if (f_clr && read_all) assert ((f_new & act) == act);
      if (f_shut && read_all && !L0P) assert ((f_new & act) == act);
      for (int l = 0; l < int'(NL); l++) if (f_hasm[l]) assert (f_new[l]);
    end
  end
`endif
`endif

endmodule
