// RX Retry Buffer and delivery FIFO of the flit layer (§4.2.3.4.2.1.5): TLP bytes of accepted Payload Flits.
//
// Committed flits (rd .. wp) go up in Flit Sequence Number order, valid / ready. While a Selective Nak is
// outstanding, slot wp is kept for the missing flit (hole) and the flits after it are stored from wp + 1 (sp is
// the next free slot). When the missing flit arrives it goes into its slot and all stored flits are committed
// with it; purge drops them. At most one write per received flit.
//
//   op_i        meaning                                                 needs
//   BUF_PUSH    next flit in order                                      no hole, !full_o or empty
//   BUF_HOLE    the next flit is missing; wr_i: this flit follows it    no hole, free_o >= 2
//   BUF_STORE   one more flit after the missing one                     hole, !full_o
//   BUF_FILL    the missing flit                                        hole
//   BUF_PURGE   forget the stored flits and the hole
module p6_flit_rx_buf
  import p6_flit_pkg::*;
#(
    parameter int unsigned DEPTH = 16,           // flits, power of two, >= 4
    parameter int unsigned W     = 8 * 236,
    localparam int unsigned AW   = $clog2(DEPTH)
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         clr_i,
    input  buf_op_e      op_i,
    input  logic         wr_i,        // with BUF_HOLE: store data_i after the hole
    input  logic [W-1:0] data_i,
    output logic         full_o,
    output logic [AW:0]  free_o,
    output logic         valid_o,
    input  logic         ready_i,
    output logic [W-1:0] data_o
);

  logic [W-1:0] mem[DEPTH];
  logic [AW:0] rd_q, wp_q, sp_q;      // sp_q = wp_q without a hole
  logic hole_q;
  logic v_q;
  logic [W-1:0] out_q;

  logic we, commit, empty, take, pass;
  logic [AW-1:0] wa;
  logic [AW:0] used, wp_d, sp_d;
  logic hole_d;
  assign used = sp_q - rd_q;
  assign full_o = used == (AW + 1)'(DEPTH);
  assign free_o = (AW + 1)'(DEPTH) - used;
  assign empty = rd_q == wp_q;
  assign take = !v_q || ready_i;       // the output register is free
  assign commit = op_i == BUF_PUSH || op_i == BUF_FILL;
  assign pass = commit && empty && take;   // straight to the output
  assign valid_o = v_q;
  assign data_o = out_q;

  always_comb begin
    we = 1'b0;
    wa = wp_q[AW-1:0];
    wp_d = wp_q;
    sp_d = sp_q;
    hole_d = hole_q;
    case (op_i)
      BUF_PUSH: begin
        we = 1'b1;
        wp_d = wp_q + 1'b1;
        sp_d = wp_d;
      end
      BUF_HOLE: begin
        we = wr_i;
        wa = wp_q[AW-1:0] + 1'b1;
        sp_d = wp_q + (AW + 1)'(wr_i ? 2 : 1);
        hole_d = 1'b1;
      end
      BUF_STORE: begin
        we = 1'b1;
        wa = sp_q[AW-1:0];
        sp_d = sp_q + 1'b1;
      end
      BUF_FILL: begin
        we = 1'b1;
        wp_d = sp_q;
        hole_d = 1'b0;
      end
      BUF_PURGE: begin
        sp_d = wp_q;
        hole_d = 1'b0;
      end
      default: ;
    endcase
  end

  always_ff @(posedge clk) begin
    if (we) mem[wa] <= data_i;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_q   <= '0;
      wp_q   <= '0;
      sp_q   <= '0;
      hole_q <= 1'b0;
      v_q    <= 1'b0;
      out_q  <= '0;
    end else if (clr_i) begin
      rd_q   <= '0;
      wp_q   <= '0;
      sp_q   <= '0;
      hole_q <= 1'b0;
      v_q    <= 1'b0;
    end else begin
      wp_q   <= wp_d;
      sp_q   <= sp_d;
      hole_q <= hole_d;
      if (take) begin
        v_q <= pass || !empty;
        if (pass) out_q <= data_i;
        else if (!empty) out_q <= mem[rd_q[AW-1:0]];
        if (pass || !empty) rd_q <= rd_q + 1'b1;
      end
    end
  end

`ifdef FORMAL
  // dv/formal/p6_flit_rx_buf.sby: with legal operations, the flits come out complete and in order
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
`ifdef P6_RX_BUF_ALONE
  // only when this block is proven alone: inside p6_flit_link they would hide its own errors, which asserts them
  always_comb begin
    if (op_i == BUF_PUSH) assume (!hole_q && !full_o);
    if (op_i == BUF_HOLE) assume (!hole_q && free_o >= (AW + 1)'(2));
    if (op_i == BUF_STORE) assume (hole_q && !full_o);
    if (op_i == BUF_FILL) assume (hole_q);
  end
`endif
  // a number for every flit in order: f_wn = number of the flit in slot wp_q. The flit numbered f_t (any) is
  // followed: its bytes f_d are fixed by the last write into its place
  logic [7:0] f_t, f_wn, f_rn, f_off;
  logic [W-1:0] f_d;
  logic f_has, f_wt;
  always_ff @(posedge clk) f_t <= f_t;
  // counted from the operations alone, not from the pointers: f_wn = flits committed, f_st = flits stored behind the hole
  logic [7:0] f_st;
  logic f_op_w;
  assign f_off = (op_i == BUF_STORE) ? f_st + 8'd1 : (op_i == BUF_HOLE) ? 8'd1 : 8'd0;
  assign f_op_w = op_i inside {BUF_PUSH, BUF_STORE, BUF_FILL} || (op_i == BUF_HOLE && wr_i);
  assign f_wt = f_op_w && f_wn + f_off == f_t;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_st  <= '0;
      f_wn  <= '0;
      f_rn  <= '0;       // number of the next flit to leave
      f_has <= 1'b0;
      f_d   <= '0;
    end else if (clr_i) begin
      f_st  <= '0;
      f_wn  <= '0;
      f_rn  <= '0;
      f_has <= 1'b0;
    end else begin
      f_wn <= f_wn + (op_i == BUF_PUSH ? 8'd1 : op_i == BUF_FILL ? f_st + 8'd1 : 8'd0);
      if (op_i inside {BUF_HOLE, BUF_FILL, BUF_PURGE}) f_st <= 8'(op_i == BUF_HOLE && wr_i);
      else if (op_i == BUF_STORE) f_st <= f_st + 8'd1;
      if (v_q && ready_i) f_rn <= f_rn + 8'd1;
      if (f_wt) begin
        f_has <= 1'b1;
        f_d   <= data_i;
      end else if ((op_i == BUF_PURGE && 8'(f_t - f_wn) <= f_st) ||
                   (v_q && ready_i && f_rn == f_t))
        f_has <= 1'b0;
    end
  end
  logic [7:0] f_pos;                     // place of flit f_t behind rd_q
  assign f_pos = f_t - f_rn - 8'(v_q);
  always_comb begin
    if (rst_n && f_past) begin
      assert (used <= (AW + 1)'(DEPTH));
      assert ((AW + 1)'(wp_q - rd_q) <= used);
      assert (hole_q == (sp_q != wp_q) && 8'((AW + 1)'(sp_q - wp_q)) == (hole_q ? f_st + 8'd1 : 8'd0));
      if (!hole_q) assert (f_st == '0);
      assert (f_wn == f_rn + 8'(v_q) + 8'((AW + 1)'(wp_q - rd_q)));
      if (!empty) assert (v_q);
`ifndef P6_F_NO_DATA   // left out in the tasks of p6_flit_link that do not look at the bytes
      // the flit is somewhere: in the output register or in its slot, with its bytes
      if (v_q && f_rn == f_t) assert (f_has && out_q == f_d);
      if (f_pos < 8'((AW + 1)'(wp_q - rd_q)) && !(v_q && f_rn == f_t))
        assert (f_has && mem[AW'(rd_q + (AW + 1)'(f_pos))] == f_d);
      if (hole_q && f_t - f_wn != 0 && 8'(f_t - f_wn) < 8'((AW + 1)'(sp_q - wp_q)))
        assert (f_has && mem[AW'(wp_q + (AW + 1)'(8'(f_t - f_wn)))] == f_d);
      if (f_pos < 8'(used) && !(hole_q && f_t == f_wn)) assert (f_has);
`endif
    end
  end
`ifndef P6_F_NO_DATA
  // the output holds still until it is taken
  logic f_v, f_r;
  logic [W-1:0] f_o;
  always_ff @(posedge clk) begin
    f_v <= v_q && rst_n && !clr_i;
    f_r <= ready_i;
    f_o <= out_q;
  end
  always_comb if (rst_n && f_past && f_v && !f_r) assert (v_q && out_q == f_o);
`endif

  // full and free are exact: the flits stored, the hole and what waits behind it
  always_comb begin
    if (rst_n && f_past) begin
      assert (used == (AW + 1)'(8'(f_wn - f_rn) - 8'(v_q)) + (AW + 1)'(sp_q - wp_q));
      assert (full_o == (used == (AW + 1)'(DEPTH)) && free_o == (AW + 1)'(DEPTH) - used);
      if (!v_q) assert (empty);
    end
  end
`endif

endmodule
