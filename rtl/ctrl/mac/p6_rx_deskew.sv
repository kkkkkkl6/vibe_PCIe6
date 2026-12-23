// Lane-to-lane deskew (§4.2.5.12) for the configured lanes.
// Each lane writes its aligned words into a small FIFO. While not aligned, the reader drops words
// until every configured lane shows the first word of a TS (marker) at its head; the heads belong
// to the same TS when their arrival times (stamp_i, in symbol times) are at most 7 symbol times
// apart: the allowed lane-to-lane skew is 20 ns = 5 symbol times at 2.5 GT/s (§4.2.5.12; LRX-SKEW,
// Table 8-11), and TS COMs on one lane are 16 symbol times apart, so heads of different TSs are at least
// 11 symbol times apart. (A stamp of word granularity cannot tell these apart: a lane that comes
// up one TS later can show a stamp only one word away.) Then all FIFOs are read together, one word
// per lane per read, which keeps the lanes in step. Markers seen later are checked again; a
// mismatch, a full FIFO or clear_i starts over.
//
// L0p = 1 (32 and 64 GT/s, §4.2.6.7): the set of Lanes that carry the Data Stream changes here, at an Ordered Set slot,
// where all Lanes are in step. act_o and wl_o belong to the word that goes out with them.
//   smaller  the Lanes that go away have an EIOS at the heads where the others have the first word after the SKP. They
//            must be exactly the Lanes of the width agreed (dn_ok_i, dn_wl_i); else l0p_err_o
//   larger   a Lane that comes back is stored from its first Data Stream word on. When one of them had its SDS, the
//            stream waits at the next first word after a SKP until all of them have theirs, and goes on together. A
//            Lane that waits until its FIFO is full: l0p_err_o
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
    input  logic [NL-1:0]       eios_i,       // the word is part of an EIOS
    input  logic [NL-1:0]       sds_i,        // pulse: SDS on this Lane
    input  logic                dn_ok_i,
    input  logic [2:0]          dn_wl_i,
    input  logic                up_ok_i,
    input  logic [2:0]          up_wl_i,
    output logic [NL-1:0]       act_o,
    output logic [2:0]          wl_o,
    output logic                l0p_err_o,
    output logic                valid_o,
    output sym_t [NL-1:0][7:0]  word_o,
    output logic                skp_o,
    output logic                marker_o,
    output logic                aligned_o,
    output logic                misalign_o   // pulse: alignment lost
);

  localparam int unsigned AW = $clog2(D);

  // entry = {eios, first, skp, marker, stamp, word}
  localparam int unsigned EW = 4 + SW + 80;
  localparam int unsigned B_MARK = SW + 80, B_SKP = SW + 81, B_FIRST = SW + 82, B_EIOS = SW + 83;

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
  logic [NL-1:0] h_eios;
  logic h_first;
  always_comb begin
    h_eios = '0;
    h_first = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      h_eios[l] = act[l] && nonempty[l] && head[l][B_EIOS];
      if (act[l] && !head[l][B_FIRST]) h_first = 1'b0;
    end
    drop = 1'b0;
    join_now = 1'b0;
    join_wait = 1'b0;
    l0p_bad = 1'b0;
    if (L0P && aligned_q && |(side & full)) l0p_bad = 1'b1;    // it waits for longer than any skew allowed
    else if (L0P && aligned_q && all_ready) begin
      if (h_eios != '0 && h_eios != act) begin
        drop = dn_ok_i && h_eios == want_dn;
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
        if (any_marker && !(all_marker && same_ts)) lose = 1'b1;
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
    end else begin
      l0p_err_o  <= L0P && l0p_bad && !clear_i;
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
            mem[l][wp_q[l][AW-1:0]] <= {eios_i[l], first_i[l], skp_i[l], marker_i[l], stamp_i[l], word_i[l]};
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
    // Lane 0 data integrity: the f_n-th word written to lane 0, if it leaves the FIFO in a lock-step
    // read, appears on word_o[0] unchanged. (Words dropped while searching are dropped on purpose.)
    logic [15:0] f_n;
    always_ff @(posedge clk) f_n <= f_n;  // arbitrary constant (no reset)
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
          if (wr[0]) begin
            f_wr <= f_wr + 16'd1;
            if (f_wr == f_n) begin
              f_in <= 1'b1;
              f_data <= {eios_i[0], first_i[0], skp_i[0], marker_i[0], stamp_i[0], word_i[0]};
            end
          end
          if (pop[0]) begin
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
        assert ((wp_q[0] - rp_q[0]) == (AW + 1)'(f_wr - f_rd));
        assert (f_in == (f_wr > f_n));
        if (f_in && f_rd <= f_n) assert (mem[0][(rp_q[0] + (AW + 1)'(f_n - f_rd)) % D] == f_data);
        if (pop[0] && f_rd == f_n && f_in) assert (head[0] == f_data);
      end
      if (rst_n && f_check) assert (valid_o && word_o[0] == f_data[79:0]);
    end
  end
`endif

endmodule
