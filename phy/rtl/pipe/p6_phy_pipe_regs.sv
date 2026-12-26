// PHY end of the PIPE message bus of one Lane, with the registers of phy_arch.md §6.1 (PIPE 7.1 §6.1.4, §7.1).
//   MAC writes   4h   RxEqTraining (acts once), PAM4RestrictedLevels
//                6h   RxEqEval, RxEqInProgress, InvalidRequest
//                402h, 403h, 404h, 409h  TxDeemph: C-1, C0, C+1, C-2. At 2.5 GT/s 402h is a code (Table 7-14)
//                405h preset index with GetLocalPresetCoefficients (acts once)
//                406h, 407h  FS and LF of the partner
//   PHY writes   Ah   figure of merit                          answer to RxEqEval
//                7h   RxEqTrainDone                            answer to RxEqTraining
//                400h, 401h, 402h, 407h  C-1, C0, C+1, C-2     answer to GetLocalPresetCoefficients
//                Ch, Dh or 408h, 409h    our FS and LF         limits_go_i, after a change to 32 or 64 GT/s
// Evaluation: eval_o is 1 from RxEqEval until the figure of merit is given (fom_valid_i). If the MAC clears RxEqEval
// before that (PIPE §8.21), or PowerDown or RxStandby changes (abort_i, PIPE Table 6-5), the evaluation is over: eval_o
// drops, 0 is sent at once, and a late result is ignored. For a training, p6_phy_events gives train_done_i on an abort.
// The coefficients come out 2 clocks after the last byte of their write (128 ns limit, PIPE §9.9).
module p6_phy_pipe_regs #(
    parameter logic [5:0] FS = 6'd24,
    parameter logic [5:0] LF = 6'd8
) (
    input  logic       clk,                 // PCLK
    input  logic       rst_n,
    input  logic [3:0] rate_i,              // the rate in effect: 0, 4 or 5
    input  logic       new_rate_i,          // pulse: a rate change is in progress (clears PAM4RestrictedLevels)
    input  logic       limits_go_i,         // pulse: send FS and LF of rate_i
    output logic       busy_o,              // a write of ours is not finished
    output logic       err_o,               // pulse: the MAC broke a bus rule or used an unknown register or preset
    input  logic [7:0] m2p_i,
    output logic [7:0] p2m_o,

    output logic [5:0] cm2_o,               // transmitter coefficients, magnitudes in 1/24
    output logic [5:0] cm1_o,
    output logic [5:0] c0_o,
    output logic [5:0] cp1_o,
    output logic       restricted_o,        // the partner sends levels 0 and 3 only
    output logic [5:0] far_fs_o,
    output logic [5:0] far_lf_o,

    output logic       eval_o,
    output logic       eval_start_o,        // pulse with the rise of eval_o
    output logic       invalid_o,           // InvalidRequest
    output logic       in_progress_o,       // RxEqInProgress: equalization phase 2 or 3
    input  logic       abort_i,             // pulse
    input  logic       fom_valid_i,
    input  logic [7:0] fom_i,
    output logic       train_start_o,       // pulse
    input  logic       train_done_i
);

  localparam int unsigned DEPTH = 5;

  // ---------------- bus ----------------
  logic [DEPTH:0] upd_valid;
  logic [DEPTH:0][11:0] upd_addr;
  logic [DEPTH:0][7:0] upd_data;
  logic wr_valid, wr_ready, wr_commit, bus_busy, bus_err;
  logic [11:0] wr_addr;
  logic [7:0] wr_data;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [11:0] rd_addr;                      // the MAC reads no PHY register in v1: a read gives 0
  /* verilator lint_on UNUSEDSIGNAL */

  p6_msgbus #(
      .DEPTH(DEPTH)
  ) u_bus (
      .clk        (clk),
      .rst_n      (rst_n),
      .hold_i     (1'b0),
      .busy_o     (bus_busy),
      .m2p_o      (p2m_o),                   // the block is the same at both ends: its output is our P2M
      .p2m_i      (m2p_i),
      .wr_valid_i (wr_valid),
      .wr_ready_o (wr_ready),
      .wr_commit_i(wr_commit),
      .wr_addr_i  (wr_addr),
      .wr_data_i  (wr_data),
      .upd_valid_o(upd_valid),
      .upd_addr_o (upd_addr),
      .upd_data_o (upd_data),
      .rd_addr_o  (rd_addr),
      .rd_data_i  (8'h00),
      .err_o      (bus_err)
  );

  // ---------------- registers written by the MAC ----------------
  typedef struct packed {
    logic       restricted;
    logic       eq_eval;
    logic       invalid;
    logic       in_progress;
    logic [5:0] cm2;
    logic [5:0] cm1;
    logic [5:0] c0;
    logic [5:0] cp1;
    logic [5:0] far_fs;
    logic [5:0] far_lf;
    logic [5:0] index;
  } regs_t;
  regs_t regs_q, regs_d;
  logic get, train, bad, known;

  always_comb begin
    regs_d = regs_q;
    get = 1'b0;
    train = 1'b0;
    bad = 1'b0;
    for (int i = 0; i <= int'(DEPTH); i++) begin
      if (upd_valid[i]) begin                // in the order received
        case (upd_addr[i])
          12'h004: begin
            regs_d.restricted = upd_data[i][2];
            train = train | upd_data[i][0];
          end
          12'h006: {regs_d.invalid, regs_d.in_progress, regs_d.eq_eval} = upd_data[i][2:0];
          12'h402: regs_d.cm1 = upd_data[i][5:0];
          12'h403: regs_d.c0 = upd_data[i][5:0];
          12'h404: regs_d.cp1 = upd_data[i][5:0];
          12'h409: regs_d.cm2 = upd_data[i][5:0];
          12'h405: begin
            regs_d.index = upd_data[i][5:0];
            get = get | upd_data[i][7];
          end
          12'h406: regs_d.far_fs = upd_data[i][5:0];
          12'h407: regs_d.far_lf = upd_data[i][5:0];
          default: bad = 1'b1;
        endcase
      end
    end
    known = (regs_d.index >= 6'd22 && regs_d.index <= 6'd44) && regs_d.index != 6'd34;      // PIPE Table 7-17
    if (new_rate_i) regs_d.restricted = 1'b0;                     // PIPE Table 7-6
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      regs_q     <= '0;
      regs_q.cm1 <= 6'd1;                    // code for -3.5 dB (PIPE Table 7-14)
    end else begin
      regs_q <= regs_d;
    end
  end

  assign restricted_o = regs_q.restricted;
  assign invalid_o    = regs_q.invalid;
  assign in_progress_o = regs_q.in_progress;
  assign far_fs_o     = regs_q.far_fs;
  assign far_lf_o     = regs_q.far_lf;

  always_comb begin
    {cm2_o, cm1_o, c0_o, cp1_o} = {regs_q.cm2, regs_q.cm1, regs_q.c0, regs_q.cp1};
    if (rate_i == 4'd0) begin                // 2.5 GT/s: 0 = -6 dB, 1 = -3.5 dB, 2 = none
      {cm2_o, cm1_o} = '0;
      c0_o  = regs_q.cm1 == 6'd0 ? 6'd18 : regs_q.cm1 == 6'd2 ? 6'd24 : 6'd20;
      cp1_o = 6'd24 - c0_o;
    end else if (rate_i == 4'd4) begin
      cm2_o = '0;                            // C-2 exists only at 64 GT/s (PCIe 6.0 §4.2.4.1)
    end
  end

  // ---------------- evaluation ----------------
  logic fom_go, abort;
  logic [7:0] fom_q;
  // both in the clock after the last byte: a change of PowerDown or RxStandby from then on aborts the request
  assign eval_start_o = regs_d.eq_eval && !regs_q.eq_eval;
  assign train_start_o = train;
  assign abort  = eval_o && (!regs_d.eq_eval || abort_i);
  assign fom_go = eval_o && (fom_valid_i || abort);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      eval_o        <= 1'b0;
      fom_q         <= '0;
      err_o         <= 1'b0;
    end else begin
      if (eval_start_o) eval_o <= 1'b1;
      else if (fom_go) eval_o <= 1'b0;
      if (fom_go) fom_q <= fom_valid_i ? fom_i : 8'd0;
      err_o <= bus_err || bad || (get && !known);
    end
  end

  // ---------------- writes to the MAC: jobs, one group of writes each ----------------
  localparam int unsigned J_ANS = 0;         // first: it has a time limit
  localparam int unsigned J_FOM = 1;
  localparam int unsigned J_TRN = 2;         // 3: our FS and LF
  logic [3:0] pend_q, take;
  logic act_q;
  logic [1:0] job_q, step_q, last;
  logic [5:0] rom_cm2, rom_cm1, rom_c0, rom_cp1;

  p6_phy_preset_rom u_rom (
      .index_i(regs_q.index),
      .cm2_o  (rom_cm2),
      .cm1_o  (rom_cm1),
      .c0_o   (rom_c0),
      .cp1_o  (rom_cp1)
  );

  always_comb begin
    take = '0;
    for (int j = 3; j >= 0; j--) if (pend_q[j]) take = 4'd1 << j;       // the lowest number wins
    if (act_q) take = '0;
    case (32'(job_q))
      J_ANS: begin
        last = 2'd3;
        case (step_q)
          2'd0: {wr_addr, wr_data} = {12'h400, 2'b00, rom_cm1};
          2'd1: {wr_addr, wr_data} = {12'h401, 2'b00, rom_c0};
          2'd2: {wr_addr, wr_data} = {12'h402, 2'b00, rom_cp1};
          default: {wr_addr, wr_data} = {12'h407, 2'b00, rom_cm2};
        endcase
      end
      J_FOM: begin
        last = 2'd0;
        {wr_addr, wr_data} = {12'h00A, fom_q};
      end
      J_TRN: begin
        last = 2'd0;
        {wr_addr, wr_data} = {12'h007, 8'h01};
      end
      default: begin
        last = 2'd1;
        wr_addr = rate_i == 4'd5 ? (step_q == 2'd0 ? 12'h408 : 12'h409) : (step_q == 2'd0 ? 12'h00C : 12'h00D);
        wr_data = {2'b00, step_q == 2'd0 ? FS : LF};
      end
    endcase
  end
  assign wr_valid  = act_q;
  assign wr_commit = step_q == last;
  assign busy_o    = act_q || pend_q != '0 || bus_busy;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend_q <= '0;
      act_q  <= 1'b0;
      job_q  <= '0;
      step_q <= '0;
    end else begin
      pend_q <= (pend_q & ~take) | {limits_go_i && rate_i != 4'd0, train_done_i, fom_go, get && known};
      if (take != '0) begin
        act_q  <= 1'b1;
        step_q <= '0;
        for (int j = 0; j < 4; j++) if (take[j]) job_q <= 2'(j);
      end else if (act_q && wr_ready) begin
        step_q <= step_q + 2'd1;
        act_q  <= !wr_commit;
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_pipe_regs.sby); the MAC side of the bus is free ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // ---------------- answers: every one is written once, with its value ----------------
  logic f_wr;                                    // a write of ours goes to the bus
  assign f_wr = wr_valid && wr_ready;
  logic f_owed;                                  // figure of merit given, not written yet
  logic [7:0] f_val;
  logic f_t_owed, f_a_owed;                      // the same for RxEqTrainDone and the coefficients
  logic [1:0] f_a_n;                             // coefficients written of this answer
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_owed   <= 1'b0;
      f_t_owed <= 1'b0;
      f_a_owed <= 1'b0;
      f_a_n    <= '0;
      f_val    <= '0;
    end else begin
      if (fom_go) begin
        f_owed <= 1'b1;
        f_val  <= fom_valid_i ? fom_i : 8'd0;
      end else if (f_wr && wr_addr == 12'h00A) f_owed <= 1'b0;
      if (train_done_i) f_t_owed <= 1'b1;
      else if (f_wr && wr_addr == 12'h007) f_t_owed <= 1'b0;
      if (get && known) f_a_owed <= 1'b1;
      else if (f_wr && wr_addr == 12'h407) f_a_owed <= 1'b0;
      if (f_wr) f_a_n <= wr_commit ? '0 : f_a_n + 2'd1;
    end
  end

  // The MAC starts an evaluation only when it has had the answer to the one before (PIPE §8.21: "after evaluation has
  // completed"; an abort is answered with 0). FREE_MAC leaves this out.
`ifndef FREE_MAC
  always_comb if (eval_start_o) assume (!f_owed);
`endif

  always_comb begin
    if (rst_n && f_past) begin
      // figure of merit: not without a result, never twice, with the value of the result
      if (f_wr && wr_addr == 12'h00A) assert (f_owed && wr_commit && wr_data == f_val);
      assert (f_owed == (pend_q[J_FOM] || (act_q && 32'(job_q) == J_FOM)) && fom_q == f_val);
      assert (!(pend_q[J_FOM] && act_q && 32'(job_q) == J_FOM));
      if (eval_o) assert (regs_q.eq_eval);
      if (eval_o) assert (!f_owed);
      // a group is never mixed with another one; only its last write is a committed one
      if (act_q) assert (step_q == f_a_n && step_q <= last);
      else assert (f_a_n == '0);
      if (f_a_owed) assert (pend_q[J_ANS] || (act_q && 32'(job_q) == J_ANS));
    end
  end

  // ---------------- writes of the MAC: a decoder of the bus by the framing rules alone (PIPE §6.1.4.2)
  // One register, chosen freely: C-2, C-1, C0, C+1, FS or LF of the partner, PAM4RestrictedLevels, the RxEqEval bits.
  logic [2:0] f_sel;
  always_ff @(posedge clk) f_sel <= f_sel;
  logic [11:0] f_adr;
  logic [5:0] f_reg, f_mask;
  always_comb begin
    case (f_sel)
      3'd0:    {f_adr, f_reg} = {12'h409, regs_d.cm2};
      3'd1:    {f_adr, f_reg} = {12'h402, regs_d.cm1};
      3'd2:    {f_adr, f_reg} = {12'h403, regs_d.c0};
      3'd3:    {f_adr, f_reg} = {12'h404, regs_d.cp1};
      3'd4:    {f_adr, f_reg} = {12'h406, regs_d.far_fs};
      3'd5:    {f_adr, f_reg} = {12'h407, regs_d.far_lf};
      3'd6:    {f_adr, f_reg} = {12'h004, 3'b000, regs_d.restricted, 2'b00};
      default: {f_adr, f_reg} = {12'h006, 3'b000, regs_d.invalid, regs_d.in_progress, regs_d.eq_eval};
    endcase
    f_mask = f_sel == 3'd6 ? 6'h04 : f_sel == 3'd7 ? 6'h07 : 6'h3F;
  end
  logic [1:0] f_left;                            // bytes of the open transaction still to come
  logic f_isw, f_com;                            // a write, a committed one
  logic [11:0] f_wa;
  logic [2:0] f_unc;                             // uncommitted writes waiting
  logic f_pv;                                    // one of them is for our register, and the newest value
  logic [5:0] f_pval, f_cval;                    // f_cval: value after the last committed write
  logic f_ack;                                   // write_ack owed
  logic [2:0] f_ack_age;
  logic f_first, f_end;
  assign f_first = f_left == '0 && m2p_i != '0;
  assign f_end = f_left == 2'd1 && f_isw;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_left <= '0;
      f_isw  <= 1'b0;
      f_com  <= 1'b0;
      f_wa   <= '0;
      f_unc  <= '0;
      f_pv   <= 1'b0;
      f_pval <= '0;
      f_cval <= f_sel == 3'd1 ? 6'd1 : '0;       // reset values
      f_ack  <= 1'b0;
      f_ack_age <= '0;
    end else begin
      if (f_first) begin
        f_left <= m2p_i[7:4] inside {4'd1, 4'd2} ? 2'd2 : m2p_i[7:4] == 4'd3 ? 2'd1 : 2'd0;
        f_isw  <= m2p_i[7:4] inside {4'd1, 4'd2};
        f_com  <= m2p_i[7:4] == 4'd2;
        f_wa[11:8] <= m2p_i[3:0];
      end else if (f_left != '0) begin
        f_left <= f_left - 2'd1;
        if (f_left == 2'd2) f_wa[7:0] <= m2p_i;
      end
      if (new_rate_i && f_sel == 3'd6) f_cval <= '0;         // PIPE Table 7-6
      if (f_end) begin
        if (f_com) begin
          f_unc <= '0;
          f_pv  <= 1'b0;
          if (f_wa == f_adr) f_cval <= m2p_i[5:0];
          else if (f_pv) f_cval <= f_pval;
        end else begin
          f_unc <= f_unc + 3'd1;
          if (f_wa == f_adr) {f_pv, f_pval} <= {1'b1, m2p_i[5:0]};
        end
      end
      if (f_end && f_com) f_ack <= 1'b1;
      else if (u_bus.take_ack) f_ack <= 1'b0;
      f_ack_age <= f_ack && !u_bus.take_ack ? f_ack_age + 3'd1 : '0;
    end
  end
  // The MAC sends at most 5 uncommitted writes (our write buffer, PIPE §6.1.4.1) and no write between write_committed
  // and write_ack (p6_msgbus on its side: proven in dv/formal/p6_msgbus.sby).
  always_comb if (f_first && m2p_i[7:4] == 4'd1) assume (32'(f_unc) < DEPTH);
  always_comb if (f_first && m2p_i[7:4] inside {4'd1, 4'd2}) assume (!f_ack);

  logic f_bv;                                    // our register in the buffer of the bus block, newest entry
  logic [5:0] f_bval;
  always_comb begin
    f_bv = 1'b0;
    f_bval = f_pval;
    for (int i = 0; i < int'(DEPTH); i++)
      if (i < 32'(u_bus.cnt_q) && u_bus.buf_addr_q[i] == f_adr) {f_bv, f_bval} = {1'b1, u_bus.buf_data_q[i][5:0]};
    if (rst_n && f_past) begin
      // all writes of a group take effect together, in the clock after its last byte; without a commit nothing changes
      if (!(new_rate_i && f_sel == 3'd6)) assert (f_reg == (f_cval & f_mask));
      else assert (f_reg == '0);
      assert (f_pv == f_bv && f_pval == f_bval);
      assert (f_left == u_bus.rx_left_q && f_unc == 3'(u_bus.cnt_q));
      if (f_left != '0) begin
        assert (f_isw == (u_bus.rx_cmd_q inside {4'd1, 4'd2})
                && f_com == (u_bus.rx_cmd_q == 4'd2) && f_wa[11:8] == u_bus.rx_addr_q[11:8]);
        assert (u_bus.rx_cmd_q inside {4'd1, 4'd2, 4'd3} && (f_isw || f_left == 2'd1));
        if (f_left == 2'd1 && f_isw) assert (f_wa == u_bus.rx_addr_q);
      end
      // one write_ack for each committed write, within 4 clocks
      assert (u_bus.ack_pend_q == f_ack);
      assert (f_ack_age + 3'(u_bus.left_q) <= 3'd3);
    end
  end

  logic [1:0] f_foms;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_foms <= '0;
    else if (f_wr && wr_addr == 12'h00A && f_foms != '1) f_foms <= f_foms + 2'd1;
  end
`ifndef ACK_TOP
  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_foms == 2'd2);
      cover (f_wr && wr_addr == 12'h407);
      cover (f_cval == 6'd9 && f_unc == 3'd0 && f_sel == 3'd1);
      cover (f_unc == 3'd5 && f_pv);
    end
  end
`endif

  // ---------------- our writes on the bus: three bytes, exactly as given ----------------
  logic [1:0] f_txn;                             // bytes still to see on p2m_o
  logic f_tcom;
  logic [11:0] f_ta;
  logic [7:0] f_td;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_txn <= '0;
    else f_txn <= f_wr ? 2'd3 : f_txn == '0 ? 2'd0 : f_txn - 2'd1;
  end
  always_ff @(posedge clk) if (f_wr) {f_tcom, f_ta, f_td} <= {wr_commit, wr_addr, wr_data};
  always_comb begin
    if (rst_n && f_past) begin
      case (f_txn)
        2'd3: assert (p2m_o == {f_tcom ? 4'h2 : 4'h1, f_ta[11:8]} && u_bus.left_q == 2'd2
                      && u_bus.sh_q == {f_ta[7:0], f_td});
        2'd2: assert (p2m_o == f_ta[7:0] && u_bus.left_q == 2'd1 && u_bus.sh_q[15:8] == f_td);
        2'd1: assert (p2m_o == f_td && u_bus.left_q == 2'd0);
        default: begin   // nothing, write_ack, or a read completion with 0
          assert (p2m_o inside {8'h00, 8'h40, 8'h50});
          assert (u_bus.left_q <= 2'd1 && (u_bus.left_q == '0 || u_bus.sh_q[15:8] == '0));
        end
      endcase
    end
  end

  // ---------------- RxEqTraining and our FS and LF ----------------
  logic f_trp, f_trb, f_tr1, f_l_owed;           // f_trp: a training is among the uncommitted writes
  // A training is open from train_start_o until train_done_i. p6_phy_events gives train_done_i only for an open training
  // (dv/formal/p6_phy_cmd_path.sby), and the MAC starts one only after RxEqTrainDone for the one before (PIPE Table 7-6:
  // "a full handshake with RxEqTrainDone is required").
  logic f_topen;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_topen <= 1'b0;
    else f_topen <= train_start_o || (f_topen && !train_done_i);
  end
`ifdef ACK_TOP
  always_comb if (rst_n && f_past && train_done_i) assert (f_topen);      // the real p6_phy_events (p6_phy_ack.sby)
`else
  always_comb if (train_done_i) assume (f_topen);
`endif
  always_comb if (f_end && f_com && (f_trp || (f_wa == 12'h004 && m2p_i[0])))
    assume (!f_topen && !f_t_owed && !f_tr1);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_trp <= 1'b0;
      f_tr1 <= 1'b0;
      f_l_owed <= 1'b0;
    end else begin
      f_tr1 <= f_end && f_com && (f_trp || (f_wa == 12'h004 && m2p_i[0]));
      if (f_end) f_trp <= !f_com && (f_trp || (f_wa == 12'h004 && m2p_i[0]));
      if (limits_go_i && rate_i != '0) f_l_owed <= 1'b1;
      else if (f_wr && job_q == 2'd3 && wr_commit) f_l_owed <= 1'b0;
    end
  end
  always_comb begin
    f_trb = 1'b0;
    for (int i = 0; i < int'(DEPTH); i++)
      if (i < 32'(u_bus.cnt_q) && u_bus.buf_addr_q[i] == 12'h004 && u_bus.buf_data_q[i][0]) f_trb = 1'b1;
    if (rst_n && f_past) begin
      // one pulse for each committed group, in the clock after its last byte (so an abort from then on finds it)
      assert (f_trp == f_trb && train_start_o == f_tr1);
      // RxEqTrainDone: written once for each training that has ended, and never without one
      assert (f_t_owed == (pend_q[J_TRN] || (act_q && job_q == 2'(J_TRN))));
      assert (!(pend_q[J_TRN] && act_q && job_q == 2'(J_TRN)));
      if (f_wr && wr_addr == 12'h007) assert (f_t_owed && wr_commit && wr_data == 8'h01);
      assert (!(f_topen && f_t_owed));
      if (f_l_owed) assert (pend_q[3] || (act_q && job_q == 2'd3));
      if (f_wr && job_q == 2'd3) begin
        assert (wr_addr == (rate_i == 4'd5 ? 12'h408 : 12'h00C) + 12'(step_q));
        assert (wr_data == (step_q == '0 ? 8'(FS) : 8'(LF)));
        assert (wr_commit == (step_q == 2'd1));
      end
      if (rate_i == '0) assert (cm2_o == '0 && cm1_o == '0 && c0_o + cp1_o == 6'd24);
      if (rate_i == 4'd4) assert (cm2_o == '0);
    end
  end

  // How fast the MAC can start trainings and evaluations: the numbers of p6_phy_events (12 and 4 bits) count on it
  localparam int unsigned TGAP = 4;
  localparam int unsigned EGAP = 8;
  logic [4:0] f_tgap, f_egap;                    // clocks since the last start, up to 31
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {f_tgap, f_egap} <= '1;
    else begin
      f_tgap <= train_start_o ? 5'd1 : f_tgap == '1 ? f_tgap : f_tgap + 5'd1;
      f_egap <= eval_start_o ? 5'd1 : f_egap == '1 ? f_egap : f_egap + 5'd1;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (train_start_o) assert (f_tgap >= 5'(TGAP));
      if (eval_start_o) assert (f_egap >= 5'(EGAP));
      // invariants: how far a write can be
      if (f_tr1) assert (!f_topen && !f_t_owed);
      if (f_tr1) assert (f_ack && f_left == '0 && f_tgap >= 5'd4);
      if (f_left != '0 && f_isw) assert (!f_tr1 && f_tgap >= 5'd4 - 5'(f_left));
      if (|upd_valid) assert (f_ack && f_left == '0 && f_egap >= (regs_q.eq_eval ? 5'd4 : 5'd8));
      if (f_left != '0 && f_isw) assert (upd_valid == '0 && f_egap >= (regs_q.eq_eval ? 5'd4 : 5'd8) - 5'(f_left));
      if (!regs_q.eq_eval) assert (f_egap >= 5'd5);
    end
  end
`ifndef ACK_TOP
  always_ff @(posedge clk) if (rst_n && f_past) begin
    cover (train_start_o && f_tgap < 5'd20);
    cover (eval_start_o && f_egap == 5'(EGAP));
  end
`endif
`endif

endmodule
