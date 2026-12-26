// Flit Logging Extended Capability (§7.7.8): Flit Error Log, Flit Error Counter and FBER measurement.
//   * Log: a FIFO of the flits with an error (corrected, uncorrectable, CRC, or a Reserved Flit Usage). While it is
//     full, new errors are not logged. Each entry collects for five more flits whether they had an error too.
//   * Counter: leaky bucket; +1 per event, -1 at the rate of Table 7-95. A new link rate starts a new period.
//   * FBER: flits, invalid flits, and corrected bits per physical Lane (flit byte k is on logical Lane k mod width).
// All of it is sticky (ROS): reset at power-on only.
module p6_flit_log
  import p6_link_regs_pkg::*;
#(
    parameter int unsigned NL    = 4,
    parameter int unsigned DEPTH = 4       // log entries: 2, 4 or 8
) (
    input  logic                 clk,
    input  logic                 por_n,
    input  flit_chk_t            chk_i,
    input  logic                 frame_err_i,     // pulse: Framing Error
    input  logic [3:0]           rate_i,          // PIPE rate: 0, 4, 5 = 2.5, 32, 64 GT/s; PCLK 16, 2, 1 ns
    input  logic [4:0]           width_i,         // negotiated width
    input  logic [NL-1:0]        lane_on_i,       // configured physical Lanes, and the logical Lane of each
    input  logic [4*NL-1:0]      lane_logical_i,
    input  flitlog_ctl_t         ctl_i,
    output flitlog_sts_t         sts_o
);

  localparam int unsigned AW = $clog2(DEPTH);

  logic corrected, invalid, err;
  assign corrected = chk_i.valid && chk_i.good && chk_i.single != '0;
  assign invalid = chk_i.valid && !chk_i.good;
  assign err = corrected || invalid || (chk_i.valid && chk_i.reserved);

  function automatic logic [2:0] enc_width(input logic [4:0] w);
    case (w)
      5'd2:    enc_width = 3'd1;
      5'd4:    enc_width = 3'd2;
      5'd8:    enc_width = 3'd3;
      5'd16:   enc_width = 3'd4;
      default: enc_width = 3'd0;
    endcase
  endfunction

  // =================================================================== log
  typedef struct packed {
    logic [2:0][7:0] synd_c;
    logic [2:0][7:0] synd_p;
    logic            unc;
    logic            unrec;
    logic [4:0]      after;       // bit n: the flit n + 1 after this one had an error
    logic [2:0]      left;        // flits still to watch
    logic [3:0]      offset;
    logic [2:0]      width;
  } entry_t;
  entry_t [DEPTH-1:0] q_q;
  logic [AW-1:0] rd_q;
  logic [AW:0]   n_q;
  logic [3:0]    dist_q;          // flits since the last one logged; 0: none logged yet
  logic          push, pop;
  entry_t        head;
  assign push = err && 32'(n_q) < DEPTH;
  assign pop = ctl_i.log_pop && n_q != '0;
  assign head = q_q[rd_q];

  always_ff @(posedge clk or negedge por_n) begin
    if (!por_n) begin
      q_q    <= '0;
      rd_q   <= '0;
      n_q    <= '0;
      dist_q <= '0;
    end else begin
      if (chk_i.valid) begin
        for (int i = 0; i < int'(DEPTH); i++)
          if (q_q[i].left != '0) begin
            q_q[i].left <= q_q[i].left - 3'd1;
            q_q[i].after[3'd5-q_q[i].left] <= err;
          end
        if (dist_q != '0 && dist_q != '1) dist_q <= dist_q + 4'd1;
      end
      if (push) begin
        q_q[AW'(rd_q + AW'(n_q))] <= '{synd_c: chk_i.synd_c, synd_p: chk_i.synd_p, unc: !chk_i.good,
                                        unrec: chk_i.reserved, after: '0, left: 3'd5, offset: dist_q,
                                        width: enc_width(width_i)};
        dist_q <= 4'd1;
      end
      if (pop) rd_q <= rd_q + 1'b1;
      n_q <= n_q + (AW + 1)'(push) - (AW + 1)'(pop);
    end
  end
  logic unused;
  assign unused = ^head.left;
  assign sts_o.log1 = (n_q == '0) ? '0 : {head.synd_c[0], head.synd_p[0], head.unc, head.unrec, 32'(n_q) > 1,
                                           head.after, head.offset, head.width, 1'b1};
  assign sts_o.log2 = (n_q == '0) ? '0 : {head.synd_c[2], head.synd_p[2], head.synd_c[1], head.synd_p[1]};

  // =================================================================== counter
  // -1 every BASE / width clocks: 1b/1b 10^6 / 2 UI of 1/32 ns, 128b/130b 10^12 UI of 1/32 ns, 8b/10b 10^12 UI of 0.4 ns
  // acc_q is the elapsed part of base. It means nothing for the base of another rate, so a rate change clears it. A new
  // width changes only the step, and the elapsed part stays right.
  logic [34:0] base, acc_q;
  logic [35:0] acc_d;
  logic        cnt_ev, dec, start, en_q, new_rate;
  logic [3:0]  rate_q;
  logic [7:0]  cnt_q;
  logic [2:0]  cw_q;
  logic        int_q;
  always_comb begin
    case (rate_i)
      4'd0:    base = 35'd25_000_000_000;
      4'd4:    base = 35'd15_625_000_000;
      default: base = 35'd15_625;
    endcase
    acc_d = {1'b0, acc_q} + 36'(width_i);
    dec = acc_d >= {1'b0, base} && !new_rate;
    case (ctl_i.cnt_events)
      2'b01:   cnt_ev = corrected;
      2'b10:   cnt_ev = invalid;
      default: cnt_ev = corrected || invalid || frame_err_i;   // 11b: Ordered Set errors are not told apart
    endcase
  end
  assign start = ctl_i.cnt_en && !en_q;
  assign new_rate = rate_i != rate_q;
  always_ff @(posedge clk or negedge por_n) begin
    if (!por_n) begin
      en_q   <= 1'b0;
      rate_q <= '0;
      acc_q  <= '0;
      cnt_q  <= '0;
      cw_q   <= '0;
      int_q  <= 1'b0;
    end else begin
      en_q   <= ctl_i.cnt_en;
      rate_q <= rate_i;
      if (start) begin
        acc_q <= '0;
        cnt_q <= '0;
        cw_q  <= enc_width(width_i);
        int_q <= 1'b0;
      end else if (ctl_i.cnt_en) begin
        if (new_rate) acc_q <= '0;
        else acc_q <= dec ? 35'(acc_d - {1'b0, base}) : acc_d[34:0];
        if (cnt_ev && !dec && cnt_q != '1) cnt_q <= cnt_q + 8'd1;
        else if (dec && !cnt_ev && cnt_q != '0) cnt_q <= cnt_q - 8'd1;
        if (ctl_i.cnt_trigger != '0 && cnt_q > ctl_i.cnt_trigger) int_q <= 1'b1;
        else if (ctl_i.int_clr) int_q <= 1'b0;
      end else if (ctl_i.int_clr) int_q <= 1'b0;
    end
  end
  assign sts_o.cnt = cnt_q;
  assign sts_o.cnt_width = cw_q;
  assign sts_o.cnt_int = int_q;

  // =================================================================== FBER measurement
  logic [31:0] flits_q;
  logic [15:0] inv_q;
  logic [NL-1:0][15:0] lane_q;
  logic fen_q, clr;
  logic [2:0][3:0] elane;           // logical Lane of the byte corrected in each group, and its wrong bits
  logic [2:0][3:0] ebits;
  assign clr = ctl_i.fber_clr || (ctl_i.fber_en && !fen_q);
  always_comb begin
    for (int g = 0; g < 3; g++) begin
      /* verilator lint_off UNUSEDSIGNAL */
      automatic logic [7:0] pos;     // only its low bits: the Lane
      /* verilator lint_on UNUSEDSIGNAL */
      automatic logic [7:0] bits;
      // data byte j of group g is flit byte 3j + g; check bytes 250-252, parity bytes 253-255 (Table 4-15)
      case (chk_i.idx[g])
        7'd84:   pos = (g == 0) ? 8'd252 : 8'(249 + g);
        7'd85:   pos = (g == 0) ? 8'd255 : 8'(252 + g);
        default: pos = 8'(chk_i.idx[g]) * 8'd3 + 8'(g);
      endcase
      elane[g] = pos[3:0] & 4'(width_i - 5'd1);
      // the error of a data or parity byte is the parity syndrome; of the check byte, the check syndrome
      bits = (chk_i.idx[g] == 7'd84) ? chk_i.synd_c[g] : chk_i.synd_p[g];
      case (ctl_i.fber_gran)
        2'b01:   bits &= 8'h55;
        2'b10:   bits &= 8'hAA;
        2'b11:   bits = '0;         // Control SKP parity mismatches: not checked yet
        default: ;
      endcase
      ebits[g] = '0;
      for (int b = 0; b < 8; b++) ebits[g] += 4'(bits[b]);
      if (!corrected || !chk_i.single[g]) ebits[g] = '0;
    end
  end
  logic [NL-1:0][5:0] ladd;      // corrected bits of this flit on each physical Lane
  always_comb begin
    ladd = '0;
    for (int l = 0; l < int'(NL); l++)
      for (int g = 0; g < 3; g++)
        if (lane_on_i[l] && elane[g] == lane_logical_i[4*l+:4]) ladd[l] += 6'(ebits[g]);
  end
  always_ff @(posedge clk or negedge por_n) begin
    if (!por_n) begin
      fen_q   <= 1'b0;
      flits_q <= '0;
      inv_q   <= '0;
      lane_q  <= '0;
    end else begin
      fen_q <= ctl_i.fber_en;
      if (clr) begin
        flits_q <= '0;
        inv_q   <= '0;
        lane_q  <= '0;
      end else if (ctl_i.fber_en && chk_i.valid) begin
        if (flits_q != '1) flits_q <= flits_q + 32'd1;
        if (invalid && inv_q != '1) inv_q <= inv_q + 16'd1;
        for (int l = 0; l < int'(NL); l++)
          lane_q[l] <= (lane_q[l] > 16'hFFFF - 16'(ladd[l])) ? 16'hFFFF : lane_q[l] + 16'(ladd[l]);
      end
    end
  end
  assign sts_o.flits = flits_q;
  assign sts_o.invalid = inv_q;
  always_comb begin
    sts_o.lane = '0;
    for (int l = 0; l < int'(NL); l++) sts_o.lane[l] = lane_q[l];
  end

`ifdef P6_CHECKS
  always_ff @(posedge clk) begin
    if (por_n) begin
      assert (32'(n_q) <= DEPTH);
      if (start) assert (!en_q);
    end
  end
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_flit_log.sby); flits, errors and software are free ---
  logic f_past = 1'b0;
  logic f_por;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_por  <= por_n;
  end
  always_comb if (!f_past) assume (!por_n);
  always_comb assume (width_i inside {5'd1, 5'd2, 5'd4, 5'd8, 5'd16});   // Link width (p6_mac link_width_o)

  // ---------------- log: entry number f_n of all entries (modulo 4 * DEPTH), chosen freely ----------------
  logic [AW+1:0] f_n, f_wr, f_rd, f_pos;
  always_ff @(posedge clk) f_n <= f_n;
  assign f_pos = f_n - f_rd;               // its place in the log
  logic [47:0] f_synd;                     // what was logged
  logic f_unc, f_unrec;
  logic [2:0] f_width, f_age;              // f_age: flits after it, up to 5
  logic [4:0] f_after;
  logic [3:0] f_off, f_dist;               // f_dist: flits since the last entry, 0: none yet, up to 15
  always_ff @(posedge clk or negedge por_n) begin
    if (!por_n) begin
      f_wr    <= '0;
      f_rd    <= '0;
      f_dist  <= '0;
      f_after <= '0;
      f_age   <= '0;
    end else begin
      if (push) f_wr <= f_wr + 1'b1;
      if (pop) f_rd <= f_rd + 1'b1;
      if (push) f_dist <= 4'd1;
      else if (chk_i.valid && f_dist != '0 && f_dist != '1) f_dist <= f_dist + 4'd1;
      if (push && f_wr == f_n) begin
        f_age   <= '0;
        f_after <= '0;
      end else if (chk_i.valid && f_age < 3'd5) begin
        f_age <= f_age + 3'd1;
        f_after[f_age] <= err;
      end
    end
  end
  always_ff @(posedge clk) begin
    if (push && f_wr == f_n) begin
      f_synd  <= {chk_i.synd_c, chk_i.synd_p};
      f_unc   <= !chk_i.good;
      f_unrec <= chk_i.reserved;
      f_width <= enc_width(width_i);
      f_off   <= f_dist;
    end
  end
  entry_t f_e;
  assign f_e = q_q[f_n[AW-1:0]];
  always_comb begin
    if (por_n && f_past) begin
      assert (32'(n_q) <= DEPTH && (AW + 2)'(f_wr - f_rd) == (AW + 2)'(n_q) && rd_q == f_rd[AW-1:0] &&
          dist_q == f_dist);
      assert (f_age <= 3'd5);
      if (push) assert (32'(n_q) < DEPTH);                       // a full log keeps what it has
      if (err && n_q == '0) assert (push);                       // and an empty one takes the error
      // it is in the log, unchanged, with the 5 flits after it
      if ((AW + 1)'(f_pos) < n_q && f_pos[AW+1] == 1'b0) begin
        assert ({f_e.synd_c, f_e.synd_p} == f_synd && f_e.unc == f_unc && f_e.unrec == f_unrec);
        assert (f_e.offset == f_off && f_e.width == f_width);
        assert (f_e.after == f_after && f_e.left == 3'd5 - f_age);
        for (int b = 0; b < 5; b++) if (3'(b) >= f_age) assert (!f_after[b]);
        if (f_pos == '0) assert (sts_o.log1[0] && sts_o.log1[7:4] == f_off && sts_o.log1[12:8] == f_after);
      end
      assert (sts_o.log1[0] == (n_q != '0));
    end
  end

  // ---------------- counters: steps of one, never over an end ----------------
  logic [7:0] f_cnt;
  logic f_start, f_run, f_ev, f_clr, f_int;
  logic [31:0] f_flits;
  logic [15:0] f_inv;
  logic [NL-1:0][15:0] f_lane;
  always_ff @(posedge clk) begin
    f_cnt   <= cnt_q;
    f_start <= start;
    f_run   <= ctl_i.cnt_en;
    f_ev    <= cnt_ev;
    f_clr   <= clr;
    f_int   <= int_q;
    {f_flits, f_inv, f_lane} <= {flits_q, inv_q, lane_q};
  end
  always_comb begin
    if (por_n && f_por && f_past) begin
      if (f_start) assert (cnt_q == '0 && !int_q);
      else if (!f_run) assert (cnt_q == f_cnt);
      else begin
        assert (cnt_q == f_cnt || (f_cnt != '1 && f_ev && cnt_q == f_cnt + 8'd1) || (f_cnt != '0 && !f_ev &&
            cnt_q == f_cnt - 8'd1));
      end
      if (f_clr) assert (flits_q == '0 && inv_q == '0 && lane_q == '0);
      else begin
        assert (flits_q == f_flits || (f_flits != '1 && flits_q == f_flits + 32'd1));
        assert (inv_q == f_inv || (f_inv != '1 && inv_q == f_inv + 16'd1));
        for (int l = 0; l < int'(NL); l++) assert (lane_q[l] >= f_lane[l]);
      end
      if (flits_q != '1) assert (32'(inv_q) <= flits_q);
    end
  end

  // ---------------- leak rate (Table 7-95): one step down per f_base / width clocks, with any rate and width ----------------
  // f_base in clocks * Lanes. 64 GT/s: 10^6 / 2 UI of 1/32 ns, PCLK 1 ns. 32 GT/s: 10^12 UI of 1/32 ns, 2 ns. 2.5 GT/s:
  // 10^12 UI of 0.4 ns, 16 ns.
  logic [35:0] f_base, f_sum;              // f_sum: width summed over the clocks of the present period
  logic [3:0] f_rate;
  logic f_change;                          // first clock of another rate: a new full period starts
  assign f_base = rate_i == 4'd0 ? 36'd25_000_000_000 : rate_i == 4'd4 ? 36'd15_625_000_000 : 36'd15_625;
  assign f_change = rate_i != f_rate;
  always_ff @(posedge clk or negedge por_n) begin
    if (!por_n) begin
      f_rate <= '0;
      f_sum  <= '0;
    end else begin
      f_rate <= rate_i;
      if (f_change || start) f_sum <= '0;
      else if (ctl_i.cnt_en) f_sum <= dec ? f_sum + 36'(width_i) - f_base : f_sum + 36'(width_i);
    end
  end
  always_comb begin
    if (por_n && f_past) assert (rate_q == f_rate);
    if (por_n && f_past && en_q) begin                         // the counter is on (its start clears the period)
      if (f_change) assert (!dec);                             // never a step down in the clock of the change
      else begin
        assert (f_sum < f_base);                               // so after a step the next period is whole
        assert (dec == (f_sum + 36'(width_i) >= f_base));      // a step exactly when the period is over
      end
      assert (f_sum == 36'(acc_q));
    end
  end

  always_ff @(posedge clk) begin
    if (por_n && f_past) begin
      cover (n_q == (AW + 1)'(DEPTH) && err && !push);
      cover (f_rd == (AW + 2)'(DEPTH) && f_after != '0);
      cover (int_q && !f_int);
      cover (f_change && acc_q != '0);
    end
  end
`endif

endmodule
