// Copies a word from one clock domain to another, again and again, always as a whole (no mix of old and new bits).
//   Source: takes d_i, holds it, and flips req. Destination: sees req through two flops, takes the held word, pulses
//   new_o, and returns req as ack. Source: sees ack, takes the next word.
// One copy takes about 3 clocks of each side. A change of d_i shorter than that may be missed: commands are sent as
// bits that flip, not as pulses. Any clock ratio. If one clock stops, the copies stop and q_o keeps its value.
module p6_phy_snapshot #(
    parameter int unsigned WIDTH = 8,
    parameter logic [WIDTH-1:0] RESET = '0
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
      q_o   <= RESET;
      ack_q <= 1'b0;
      new_o <= 1'b0;
    end else begin
      new_o <= req_dst != ack_q;
      if (req_dst != ack_q) begin
        q_o   <= hold_q;
        ack_q <= req_dst;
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
  initial assume (!src_rst_n && !dst_rst_n);
  always_comb assume (src_rst_n == dst_rst_n);

  // Along the ring req -> meta -> req_dst -> ack -> meta -> ack_src at most one change is on its way.
  logic [5:0] f_ring;
  assign f_ring = {req_q, req_meta, req_dst, ack_q, ack_meta, ack_src};
  always_comb begin
    if (src_rst_n) begin
      assert (f_ring == 6'b000000 || f_ring == 6'b100000 || f_ring == 6'b110000 || f_ring == 6'b111000
              || f_ring == 6'b111100 || f_ring == 6'b111110 || f_ring == 6'b111111 || f_ring == 6'b011111
              || f_ring == 6'b001111 || f_ring == 6'b000111 || f_ring == 6'b000011 || f_ring == 6'b000001);
    end
  end

  // While the destination may take the word, the source does not change it.
  (* gclk *) logic f_clk;
  logic [WIDTH-1:0] f_hold;
  logic f_open, f_rst;
  initial f_rst = 1'b0;
  always_ff @(posedge f_clk) begin
    f_hold <= hold_q;
    f_open <= req_q != ack_q;
    f_rst  <= src_rst_n;
    if (f_rst && src_rst_n && f_open) assert (hold_q == f_hold);
  end
  // What the destination has is the word the source holds, from the moment of the copy to the next word.
  always_comb if (src_rst_n && req_q == ack_q) assert (q_o == hold_q);
`endif

endmodule
