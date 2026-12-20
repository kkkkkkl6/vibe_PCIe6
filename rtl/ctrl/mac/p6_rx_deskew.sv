// Lane-to-lane deskew (§4.2.5.12) for the configured lanes.
// Each lane writes its aligned words into a small FIFO. While not aligned, the reader drops words
// until every configured lane shows the first word of a TS (marker) at its head; the heads belong
// to the same TS when their arrival stamps are at most one word apart (TS COMs are 2 words apart
// on a lane, and the allowed skew is under one word). Then all FIFOs are read together, one word
// per lane per read, which keeps the lanes in step. Markers seen later are checked again; a
// mismatch, a full FIFO or clear_i starts over.
module p6_rx_deskew
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                clk,
    input  logic                rst_n,
    input  logic                clear_i,
    input  logic [NL-1:0]       mask_i,       // configured lanes
    input  logic [NL-1:0]       valid_i,
    input  sym_t [NL-1:0][7:0]  word_i,
    input  logic [NL-1:0][3:0]  stamp_i,
    input  logic [NL-1:0]       skp_i,
    input  logic [NL-1:0]       marker_i,
    output logic                valid_o,
    output sym_t [NL-1:0][7:0]  word_o,
    output logic                skp_o,
    output logic                marker_o,
    output logic                aligned_o,
    output logic                misalign_o   // pulse: alignment lost
);

  localparam int unsigned D = 8;
  localparam int unsigned AW = 3;

  // entry = {skp, marker, stamp, word}
  localparam int unsigned EW = 2 + 4 + 80;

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
  logic signed [4:0] dmin, dmax;
  logic [3:0] ref_stamp;
  logic [NL-1:0] is_min;

  always_comb begin
    logic signed [4:0] d;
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
        if (first) ref_stamp = head[l][83:80];
        first = 1'b0;
      end
    end
    if (mask_i == '0) all_ready = 1'b0;
    dmin = 5'sd15;
    dmax = -5'sd15;
    for (int l = 0; l < int'(NL); l++) begin
      d = 5'(signed'(4'(head[l][83:80] - ref_stamp)));
      if (mask_i[l]) begin
        if (d < dmin) dmin = d;
        if (d > dmax) dmax = d;
      end
    end
    for (int l = 0; l < int'(NL); l++) begin
      d = 5'(signed'(4'(head[l][83:80] - ref_stamp)));
      is_min[l] = mask_i[l] && d == dmin;
    end
    same_ts = (dmax - dmin) <= 5'sd1;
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

endmodule
