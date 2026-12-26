// Formal top: the TX gearbox from TxData to blocks of symbols, with the real FIFO and unpacker, at all three rates.
// One bit of one word is followed, both chosen freely, with its Electrical Idle flag. Where the bit is in TxData and which
// flag belongs to it is written here from the PIPE tables, apart from the design.
module p6_phy_tx_gearbox_top (
    input logic        pclk,
    input logic        prst_n,
    input logic [ 3:0] rate_i,
    input logic [79:0] tx_data_i,
    input logic        tx_data_valid_i,
    input logic [ 3:0] tx_elec_idle_i,
    input logic        dsp_clk,
    input logic        dsp_rst_n
);

  logic overflow, valid, underflow;
  logic [63:0] bits;
  logic [31:0] idle;
  p6_phy_tx_gearbox u_dut (
      .pclk           (pclk),
      .prst_n         (prst_n),
      .rate_i         (rate_i),
      .tx_data_i      (tx_data_i),
      .tx_data_valid_i(tx_data_valid_i),
      .tx_elec_idle_i (tx_elec_idle_i),
      .overflow_o     (overflow),
      .dsp_clk        (dsp_clk),
      .dsp_rst_n      (dsp_rst_n),
      .valid_o        (valid),
      .bits_o         (bits),
      .idle_o         (idle),
      .underflow_o    (underflow)
  );

  // Signals inside, connected by the .sby file after flattening
  (* keep *) wire f_wready, f_rvalid, f_rready, f_take, f_run;
  (* keep *) wire [3:0] f_wbin, f_rbin, f_fn, f_cnt;
  (* keep *) wire [99:0] f_fword;
  (* keep *) wire [179:0] f_buf;
  (* keep *) wire [1:0] f_waitq;

  // ---------------- environment ----------------
  // Both resets are made from dp_rst_n (p6_phy_lane): together, ending in any order. The rate changes only in reset
  // (p6_phy_ctrl). Only the three supported rates.
  (* gclk *) logic f_clk;
  logic f_pr, f_dr;
  logic [3:0] f_rate;
  initial {f_pr, f_dr} = 2'b00;
  initial assume (!prst_n && !dsp_rst_n);
  always_ff @(posedge f_clk) {f_pr, f_dr, f_rate} <= {prst_n, dsp_rst_n, rate_i};
  always_comb if ((f_pr && !prst_n) || (f_dr && !dsp_rst_n)) assume (!prst_n && !dsp_rst_n);
  always_comb if (f_pr || f_dr) assume (rate_i == f_rate);
  always_comb assume (rate_i == 4'd0 || rate_i == 4'd4 || rate_i == 4'd5);
  logic r0, r5;
  assign r0 = rate_i == 4'd0;
  assign r5 = rate_i == 4'd5;

  // ---------------- the bit that is followed ----------------
  (* anyconst *) logic [7:0] f_w;              // number of the word (modulo 256)
  (* anyconst *) logic [6:0] f_b;              // the bit, in the order on the line: 0-79 at 2.5 GT/s, else 0-63
  always_comb assume (f_b < (r0 ? 7'd80 : 7'd64));
  always_comb assume (f_fn == f_w[3:0]);       // the properties inside the FIFO follow the same word
  // PIPE: 2.5 GT/s all 10 bits of each of the 8 slices, else bits [7:0] of each slice (Table 6-1). TxElecIdle: a flag for
  // 2 slices, at 64 GT/s for 4 slices (Table 6-5).
  logic [6:0] f_src;
  logic [2:0] f_slice;
  assign f_slice = r0 ? 3'(f_b / 7'd10) : 3'(f_b / 7'd8);
  assign f_src = r0 ? f_b : 7'(f_slice) * 7'd10 + (f_b % 7'd8);
  logic f_flag;
  assign f_flag = r5 ? tx_elec_idle_i[f_slice[2]] : tx_elec_idle_i[f_slice[2:1]];

  logic [7:0] f_wn, f_rn;                      // words taken, words that have left the FIFO (modulo 256)
  logic f_val, f_idle, f_acc, f_drop;
  assign f_acc = tx_data_valid_i && f_wready;
  always_ff @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      f_wn   <= '0;
      f_drop <= 1'b0;
    end else begin
      if (f_acc) f_wn <= f_wn + 8'd1;
      f_drop <= tx_data_valid_i && !f_acc;
    end
  end
  always_ff @(posedge pclk) if (f_acc && f_wn == f_w) {f_val, f_idle} <= {tx_data_i[f_src], f_flag};
  always_ff @(posedge dsp_clk or negedge dsp_rst_n)
    if (!dsp_rst_n) f_rn <= '0;
    else if (f_rvalid && f_rready) f_rn <= f_rn + 8'd1;

  // ---------------- its place in the unpacker ----------------
  // A word is 5 or 4 units of 16 bits; a block is 2 units (1 bit per symbol) or 4 units (2 bits per symbol).
  logic [7:0] f_un, f_ob;
  logic [7:0] f_ago, f_after, f_pos;           // words that left the FIFO after ours; units from ours to the end; place
  logic f_in;
  assign f_un = r0 ? 8'd5 : 8'd4;
  assign f_ob = r5 ? 8'd4 : 8'd2;
  assign f_ago = f_rn - 8'd1 - f_w;
  assign f_after = f_un * (f_ago + 8'd1) - 8'(f_b[6:4]);
  assign f_in = f_ago < 8'd3 && f_after <= 8'(f_cnt);
  assign f_pos = 8'(f_cnt) - f_after;

  // ---------------- its place in the blocks: number of the unit = 5 or 4 * word + unit (modulo 256) ----------------
  logic [7:0] f_uo, f_uo_q;                    // units given out before this block
  logic f_now, f_valid_q;                      // f_now: our bit is in the block at the output
  logic [1:0] f_slot;
  always_ff @(posedge dsp_clk or negedge dsp_rst_n) begin
    if (!dsp_rst_n) begin
      f_uo      <= '0;
      f_now     <= 1'b0;
      f_valid_q <= 1'b0;
    end else begin
      if (f_take) f_uo <= f_uo + f_ob;
      f_now     <= f_take && f_in && f_pos < f_ob;
      f_valid_q <= valid;
    end
  end
  always_ff @(posedge dsp_clk) begin
    f_uo_q <= f_uo;
    f_slot <= f_pos[1:0];
  end
  logic [5:0] f_p;                             // place of the bit in the block
  assign f_p = {f_slot, f_b[3:0]};

  always_comb begin
    if (prst_n || dsp_rst_n) begin
      // our bit and its flag come out where they belong, and in the right block
      if (f_now) begin
        assert (valid && bits[f_p] == f_val);
        assert (idle[r5 ? f_p[5:1] : f_p[4:0]] == f_idle);
        assert (8'(f_uo_q + 8'(f_slot)) == 8'(f_w * f_un + 8'(f_b[6:4])));
      end
      assert (overflow == f_drop);                             // one pulse for each word that was not taken
      assert (underflow == (f_valid_q && !valid));             // the blocks stop
      assert (8'(f_rn * f_un) == 8'(f_uo + 8'(f_cnt)));        // nothing lost or doubled between words and blocks

      // ---------------- invariants ----------------
      if (f_now) assert (f_ago <= 8'd3 && 8'(f_slot) < f_ob);
      assert (f_wbin == f_wn[3:0] && f_rbin == f_rn[3:0] && 8'(f_wn - f_rn) <= 8'd8);
      if (8'(f_w - f_rn) < 8'(f_wn - f_rn)) assert (f_fword[f_b] == f_val && f_fword[7'd80+7'(f_b[6:2])] == f_idle);
      if (f_in) assert (f_buf[20*f_pos[3:0]+f_b[3:0]] == f_val && f_buf[20*f_pos[3:0]+16+f_b[3:2]] == f_idle);
      assert (f_cnt <= 4'd9 && (f_buf >> (20 * f_cnt)) == '0);
      if (f_run) assert ((f_waitq == 2'd3 && 8'(f_cnt) >= f_ob) || (f_waitq == '0 && valid));
      if (!f_run) assert (f_waitq < 2'd3 && (f_waitq == '0 || 8'(f_cnt) >= f_ob));
      if (valid) assert (f_run);
    end
  end

  always_comb begin
    cover (f_now && f_w == 8'd3 && r0 && f_b == 7'd79 && f_val && !f_idle);
    cover (f_now && f_w == 8'd3 && rate_i == 4'd4 && f_val && f_idle);
    cover (f_now && f_w == 8'd3 && r5 && f_val);
    cover (overflow);
    cover (underflow);
  end

endmodule
