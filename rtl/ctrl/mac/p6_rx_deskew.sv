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
module p6_rx_deskew
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL    = 4,
    parameter int unsigned D     = 8,    // words per lane FIFO (power of two)
    parameter int unsigned SW    = 7,    // stamp width (symbol times, modulo 2^SW)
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
    output logic                valid_o,
    output sym_t [NL-1:0][7:0]  word_o,
    output logic                skp_o,
    output logic                marker_o,
    output logic                aligned_o,
    output logic                misalign_o   // pulse: alignment lost
);

  localparam int unsigned AW = $clog2(D);

  // entry = {skp, marker, stamp, word}
  localparam int unsigned EW = 2 + SW + 80;

  logic [EW-1:0] mem[NL][D];
  logic [AW:0] wp_q[NL], rp_q[NL];
  logic [NL-1:0] nonempty, full, pop;
  logic [EW-1:0] head[NL];
  logic aligned_q;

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
      if (mask_i[l]) begin
        if (!nonempty[l]) all_ready = 1'b0;
        if (!head[l][EW-2]) all_marker = 1'b0;
        if (nonempty[l] && head[l][EW-2]) any_marker = 1'b1;
        if (full[l]) any_full = 1'b1;
        if (first) ref_stamp = head[l][80+:SW];
        first = 1'b0;
      end
    end
    if (mask_i == '0) all_ready = 1'b0;
    dmin = (SW + 1)'((1 << (SW - 1)) - 1);
    dmax = -(SW + 1)'((1 << (SW - 1)) - 1);
    for (int l = 0; l < int'(NL); l++) begin
      d = (SW + 1)'(signed'(SW'(head[l][80+:SW] - ref_stamp)));
      if (mask_i[l]) begin
        if (d < dmin) dmin = d;
        if (d > dmax) dmax = d;
      end
    end
    for (int l = 0; l < int'(NL); l++) begin
      d = (SW + 1)'(signed'(SW'(head[l][80+:SW] - ref_stamp)));
      is_min[l] = mask_i[l] && d == dmin;
    end
    same_ts = (dmax - dmin) <= (SW + 1)'(LIMIT);
  end

  logic read_all, lose;
  always_comb begin
    pop = '0;
    read_all = 1'b0;
    lose = 1'b0;
    if (any_full) begin
      lose = aligned_q;
    end else if (aligned_q) begin
      if (all_ready) begin
        if (any_marker && !(all_marker && same_ts)) lose = 1'b1;
        else begin
          read_all = 1'b1;
          pop = mask_i;
        end
      end
    end else begin
      // searching: drop non-marker heads; when all heads are markers, keep the oldest in step
      for (int l = 0; l < int'(NL); l++) begin
        if (mask_i[l] && nonempty[l] && !head[l][EW-2]) pop[l] = 1'b1;
      end
      if (all_ready && all_marker) begin
        if (same_ts) begin
          read_all = 1'b1;
          pop = mask_i;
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
    end else begin
      valid_o    <= 1'b0;
      misalign_o <= 1'b0;
      if (clear_i || any_full) begin
        for (int l = 0; l < int'(NL); l++) begin
          wp_q[l] <= '0;
          rp_q[l] <= '0;
        end
        aligned_q <= 1'b0;
        misalign_o <= lose;
      end else begin
        for (int l = 0; l < int'(NL); l++) begin
          if (valid_i[l] && mask_i[l]) begin
            mem[l][wp_q[l][AW-1:0]] <= {skp_i[l], marker_i[l], stamp_i[l], word_i[l]};
            wp_q[l] <= wp_q[l] + 1'b1;
          end
          if (pop[l]) rp_q[l] <= rp_q[l] + 1'b1;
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
            if (mask_i[l] && head[l][EW-1]) skp_o <= 1'b1;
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
        if (pop[l] && !clear_i && !any_full) assert (nonempty[l] && mask_i[l]);
      end
      if (read_all) assert (all_ready && pop == mask_i);
      if (aligned_q && !any_full && !clear_i && pop != '0) assert (read_all);
    end
  end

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
        if (valid_i[0] && mask_i[0]) begin
          f_wr <= f_wr + 16'd1;
          if (f_wr == f_n) begin
            f_in <= 1'b1;
            f_data <= {skp_i[0], marker_i[0], stamp_i[0], word_i[0]};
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
`endif

endmodule
