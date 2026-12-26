// Copies a word from one clock domain to another, again and again, always as a whole (no mix of old and new bits).
//   Source: takes d_i, holds it, and flips req. Destination: sees req through two flops, takes the held word, pulses
//   new_o, and returns req as ack. Source: sees ack, takes the next word.
// One copy takes about 3 clocks of each side. A change of d_i shorter than that may be missed: commands are sent as
// bits that flip, not as pulses. Any clock ratio. If one clock stops, the copies stop and q_o keeps its value.
// A reset of the destination alone: the source holds one word until the reset ends, so the first word afterwards is old.
// SKIP_FIRST = 1 does not give it out: q_o stays at RESET until a word comes that was taken after the reset.
module p6_phy_snapshot #(
    parameter int unsigned WIDTH = 8,
    parameter logic [WIDTH-1:0] RESET = '0,
    parameter bit SKIP_FIRST = 1'b0
) (
    input  logic             src_clk,
    input  logic             src_rst_n,
    input  logic [WIDTH-1:0] d_i,
    input  logic             dst_clk,
    input  logic             dst_rst_n,
    output logic [WIDTH-1:0] q_o,
    output logic             new_o       // q_o is one clock old
);

  logic [WIDTH-1:0] hold_q;
  logic req_q, ack_q, req_dst, ack_src;
  logic first_q, skip;                   // the next word is the first one after a reset; and is not given out
  assign skip = SKIP_FIRST && first_q;
  /* verilator lint_off UNUSEDSIGNAL */
  logic req_meta, ack_meta;              // first synchronizer flops (formal only)
  /* verilator lint_on UNUSEDSIGNAL */

  always_ff @(posedge src_clk or negedge src_rst_n) begin
    if (!src_rst_n) begin
      hold_q <= RESET;
      req_q  <= 1'b0;
    end else if (ack_src == req_q) begin
      hold_q <= d_i;
      req_q  <= !req_q;
    end
  end

  p6_sync_2ff #(
      .WIDTH(1)
  ) u_req (
      .clk   (dst_clk),
      .rst_n (dst_rst_n),
      .d_i   (req_q),
      .q_o   (req_dst),
      .meta_o(req_meta)
  );

  always_ff @(posedge dst_clk or negedge dst_rst_n) begin
    if (!dst_rst_n) begin
      q_o     <= RESET;
      ack_q   <= 1'b0;
      new_o   <= 1'b0;
      first_q <= 1'b1;
    end else begin
      new_o <= req_dst != ack_q && !skip;
      if (req_dst != ack_q) begin
        if (!skip) q_o <= hold_q;
        ack_q   <= req_dst;
        first_q <= 1'b0;
      end
    end
  end

  p6_sync_2ff #(
      .WIDTH(1)
  ) u_ack (
      .clk   (src_clk),
      .rst_n (src_rst_n),
      .d_i   (ack_q),
      .q_o   (ack_src),
      .meta_o(ack_meta)
  );

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_snapshot.sby, multiclock) ---
  // Two kinds of reset: both sides together (made from one reset, each ends with its own clock, in any order), or one side
  // alone (the receiver in a rate change: p6_phy_lane, dp_rst_n_i). A reset of one side alone lasts for 3 clocks or more of
  // the other side: p6_phy_ctrl ends it only after 8 PCLKs, a PCLK change and a calibration (request to the firmware and
  // its answer, through this block).
  initial assume (!src_rst_n && !dst_rst_n);
  (* gclk *) logic f_clk;
  logic f_src_rst, f_dst_rst;           // one step ago
  logic f_alone, f_alone_q;             // the present reset hit one side while the other one ran
  logic [1:0] f_src_n, f_dst_n;         // clocks of the side that runs, up to 3
  initial {f_src_rst, f_dst_rst, f_alone_q, f_src_n, f_dst_n} = '0;
  assign f_alone = src_rst_n != dst_rst_n && (f_alone_q || (f_src_rst && f_dst_rst));
  always_ff @(posedge f_clk) begin
    f_src_rst <= src_rst_n;
    f_dst_rst <= dst_rst_n;
    f_alone_q <= f_alone;
  end
  always_ff @(posedge src_clk or posedge dst_rst_n)
    if (dst_rst_n) f_src_n <= '0;
    else if (src_rst_n && f_src_n != '1) f_src_n <= f_src_n + 2'd1;
  always_ff @(posedge dst_clk or posedge src_rst_n)
    if (src_rst_n) f_dst_n <= '0;
    else if (dst_rst_n && f_dst_n != '1) f_dst_n <= f_dst_n + 2'd1;
  logic f_wait;                         // too early to end the reset
  logic [1:0] f_src_nq, f_dst_nq;
  always_ff @(posedge f_clk) {f_src_nq, f_dst_nq} <= {f_src_n, f_dst_n};
  assign f_wait = f_alone_q && (f_src_rst ? f_src_nq != '1 : f_dst_nq != '1);
  always_comb if (f_wait) assume (f_src_rst ? !dst_rst_n : !src_rst_n);

  // Along the ring req -> meta -> req_dst -> ack -> meta -> ack_src at most one change is on its way.
  logic [5:0] f_ring;
  assign f_ring = {req_q, req_meta, req_dst, ack_q, ack_meta, ack_src};
  always_comb begin
    if (src_rst_n && dst_rst_n) begin
      assert (f_ring == 6'b000000 || f_ring == 6'b100000 || f_ring == 6'b110000 || f_ring == 6'b111000
              || f_ring == 6'b111100 || f_ring == 6'b111110 || f_ring == 6'b111111 || f_ring == 6'b011111
              || f_ring == 6'b001111 || f_ring == 6'b000111 || f_ring == 6'b000011 || f_ring == 6'b000001);
    end
    // one side in reset: the other one comes to rest within 3 clocks
    if (src_rst_n && !dst_rst_n) begin
      if (!f_alone) assert (f_ring[4:0] == '0);
      assert ({ack_meta, ack_src, req_q} != 3'b100);
      if (f_src_n >= 2'd1) assert (!ack_meta);
      if (f_src_n >= 2'd2) assert (!ack_src);
    end
    if (!src_rst_n && dst_rst_n) begin
      if (!f_alone) assert (f_ring == '0);
      assert ({req_meta, req_dst, ack_q} != 3'b101);
      if (f_dst_n >= 2'd1) assert (!req_meta);
      if (f_dst_n >= 2'd2) assert (!req_dst);
      if (f_dst_n == 2'd3) assert (!ack_q);
    end
  end

  // While the destination may take the word, the source does not change it.
  logic [WIDTH-1:0] f_hold;
  logic f_open, f_rst;
  initial f_rst = 1'b0;
  always_ff @(posedge f_clk) begin
    f_hold <= hold_q;
    f_open <= req_q != ack_q;
    f_rst  <= src_rst_n && dst_rst_n;
    if (f_rst && src_rst_n && dst_rst_n && f_open) assert (hold_q == f_hold);
  end
  // What the destination has is the word the source holds, from the moment of the copy to the next word. (A reset of one
  // side alone ends that until the next copy.)
  logic f_ack, f_copied;
  logic f_skip, f_out;                  // f_out: a word is copied and given out now (not skipped, SKIP_FIRST)
  always_ff @(posedge f_clk) f_skip <= skip;
  assign f_out = f_rst && ack_q != f_ack && !f_skip;
  initial f_copied = 1'b0;
  always_ff @(posedge f_clk) begin
    f_ack <= ack_q;
    if (!src_rst_n && !dst_rst_n) f_copied <= 1'b1;      // both RESET
    else if (f_alone) f_copied <= 1'b0;
    else if (f_rst && ack_q != f_ack) f_copied <= !f_skip;
  end
  always_comb begin
    if (!f_alone && req_q == ack_q && (f_out || (f_copied && !(f_rst && ack_q != f_ack)))) assert (q_o == hold_q);
  end

  // new_o: 1 for one clock with each new word, the clock in which q_o has it for the first time
  logic f_new, f_ack_d, f_skip_d;
  always_ff @(posedge dst_clk or negedge dst_rst_n) begin
    if (!dst_rst_n) begin
      f_new   <= 1'b0;
      f_ack_d <= 1'b0;
      f_skip_d <= 1'b0;
    end else begin
      f_new   <= 1'b1;
      f_ack_d <= ack_q;
      f_skip_d <= skip;
    end
  end
  always_comb if (dst_rst_n) assert (new_o == (f_new && ack_q != f_ack_d && !f_skip_d));

  // After a reset of the destination nothing is given out, and q_o is RESET, until a word comes; with SKIP_FIRST that word
  // was taken after the end of the reset. f_old: the held word was taken before that. (A
  // reset of the source makes it RESET, which is not old.)
  logic f_old, f_old_q, f_req, f_none;
  initial f_old_q = 1'b1;
  assign f_old = !dst_rst_n || (f_old_q && src_rst_n && !(f_dst_rst && req_q != f_req));
  always_ff @(posedge f_clk) begin
    f_old_q <= f_old;
    f_req   <= req_q;
  end
  always_ff @(posedge dst_clk or negedge dst_rst_n)
    if (!dst_rst_n) f_none <= 1'b1;
    else if (req_dst != ack_q && !skip) f_none <= 1'b0;
  always_comb begin
    if (f_none) assert (q_o == RESET && !new_o);
    if (SKIP_FIRST && dst_rst_n && req_dst != ack_q && !skip) assert (!f_old);
    // invariants
    if (!dst_rst_n) assert (first_q && f_none);
    if (dst_rst_n && first_q) assert (!ack_q && f_none);
    if (SKIP_FIRST && dst_rst_n && !first_q && f_old) assert (req_q == ack_q || !src_rst_n);
  end

  // A word always comes in the end, if both clocks run: f_dist steps are left until the next one is given out. The side
  // whose turn it is (the destination while req and ack differ) takes one off with every clock, and nothing adds to it.
  logic [3:0] f_next, f_dist, f_dist_q;
  logic f_turn, f_turn_q, f_src_c, f_dst_c, f_live;
  always_comb begin
    case (f_ring ^ {6{f_ring[5]}})
      6'b000000: f_next = 4'd4;           // the source takes a word
      6'b011111: f_next = 4'd3;           // req is seen by the first flop, by the second one, the word is taken
      6'b001111: f_next = 4'd2;
      6'b000111: f_next = 4'd1;
      6'b000011: f_next = 4'd6;           // ack is seen by the first flop, by the second one
      default:   f_next = 4'd5;
    endcase
    f_dist = f_next + (skip ? 4'd6 : 4'd0);
    f_turn = req_q != ack_q;
  end
  always_ff @(posedge f_clk) begin
    {f_src_c, f_dst_c} <= {src_clk, dst_clk};
    f_dist_q <= f_dist;
    f_turn_q <= f_turn;
    f_live   <= src_rst_n && dst_rst_n;
  end
  initial f_live = 1'b0;
  always_comb begin
    if (f_live && src_rst_n && dst_rst_n && !f_out) begin
      if (f_turn_q ? (dst_clk && !f_dst_c) : (src_clk && !f_src_c)) assert (f_dist == f_dist_q - 4'd1);
      else assert (f_dist == f_dist_q);
    end
    if (src_rst_n && dst_rst_n) assert (f_dist >= 4'd1 && f_dist <= 4'd12);
  end

`ifdef P6_COVER
  // Copies go on after each kind of reset.
  logic f_hit_src, f_hit_dst;
  initial {f_hit_src, f_hit_dst} = 2'b00;
  always_ff @(posedge f_clk) begin
    if (f_wait && !src_rst_n) f_hit_src <= 1'b1;
    if (f_wait && !dst_rst_n) f_hit_dst <= 1'b1;
  end
  always_comb begin
    cover (f_hit_src && f_copied && q_o != RESET);
    cover (f_hit_dst && f_copied && q_o != RESET);
  end
`endif
`endif

endmodule
