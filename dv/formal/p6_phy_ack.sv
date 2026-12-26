// Formal top, PCLK only: every RxEqTraining and every RxEqEval of the MAC gets exactly one acknowledgment on the
// message bus, also when PowerDown or RxStandby changes (PIPE 7.1 Table 6-5: "abort the request and return the handshake
// acknowledgment"), and PhyStatus for a new PowerDown comes after it. p6_phy_ctrl, p6_phy_pipe_regs and p6_phy_events of
// one Lane, connected as in p6_phy and p6_phy_lane. The answers of the firmware are free inputs. The MAC is watched on the
// two buses only.
module p6_phy_ack #(
    parameter int unsigned POWER_WAIT = 4,
    parameter int unsigned MAC_ACK = 8          // the MAC sends write_ack within this many clocks
) (
    input logic        clk,
    input logic        rst_n,
    input logic [ 3:0] power_down_i,
    input logic        rx_standby_i,
    input logic [ 3:0] rate_i,
    input logic [ 4:0] pclk_rate_i,
    input logic        tx_detect_rx_i,
    input logic        pclk_change_ack_i,
    input logic        cal_done_i,
    input logic        pll_lock_i,
    input logic        rxdet_done_i,
    input logic        rxdet_i,
    input logic [ 7:0] m2p_i,
    input logic [ 2:0] flip_i,                  // answers of the firmware
    input logic [ 7:0] fom_i,
    input logic [ 3:0] fom_seq_i,
    input logic [11:0] train_seq_i
);

  logic phy_status, busy, abort, new_rate, limits_go, cal_go;
  logic [3:0] rate;
  logic [7:0] p2m, fom;
  logic eval, eval_start, train_start, train_done, fom_valid;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_ctrl #(
      .NL(1),
      .POWER_WAIT(POWER_WAIT)
  ) u_ctrl (
      .clk                (clk),
      .rst_n              (rst_n),
      .power_down_i       (power_down_i),
      .rate_i             (rate_i),
      .pclk_rate_i        (pclk_rate_i),
      .tx_detect_rx_i     (tx_detect_rx_i),
      .rx_standby_i       (rx_standby_i),
      .pclk_change_ack_i  (pclk_change_ack_i),
      .phy_status_o       (phy_status),
      .rx_status_o        (),
      .pclk_change_ok_o   (),
      .rx_standby_status_o(),
      .rate_o             (rate),
      .p0_o               (),
      .dp_rst_n_o         (),
      .new_rate_o         (new_rate),
      .limits_go_o        (limits_go),
      .bus_busy_i         (busy),
      .cal_go_o           (cal_go),
      .cal_done_i         (cal_done_i),
      .pll_lock_i         (pll_lock_i),
      .rxdet_go_o         (),
      .rxdet_done_i       (rxdet_done_i),
      .rxdet_i            (rxdet_i),
      .abort_o            (abort),
      .err_o              ()
  );
  p6_phy_pipe_regs u_pipe (
      .clk          (clk),
      .rst_n        (rst_n),
      .rate_i       (rate),
      .new_rate_i   (new_rate),
      .limits_go_i  (limits_go),
      .busy_o       (busy),
      .err_o        (),
      .m2p_i        (m2p_i),
      .p2m_o        (p2m),
      .cm2_o        (),
      .cm1_o        (),
      .c0_o         (),
      .cp1_o        (),
      .restricted_o (),
      .far_fs_o     (),
      .far_lf_o     (),
      .eval_o       (eval),
      .eval_start_o (eval_start),
      .invalid_o    (),
      .in_progress_o(),
      .abort_i      (abort),
      .fom_valid_i  (fom_valid),
      .fom_i        (fom),
      .train_start_o(train_start),
      .train_done_i (train_done)
  );
  p6_phy_events u_events (
      .clk          (clk),
      .rst_n        (rst_n),
      .cal_go_i     (cal_go),
      .train_start_i(train_start),
      .eval_start_i (eval_start),
      .abort_i      (abort),
      .flip_i       (flip_i),
      .fom_i        (fom_i),
      .fom_seq_i    (fom_seq_i),
      .train_seq_i  (train_seq_i),
      .echo_o       (),
      .cal_req_o    (),
      .train_req_o  (),
      .eval_seq_o   (),
      .train_seq_o  (),
      .cal_done_o   (),
      .train_done_o (train_done),
      .fom_valid_o  (fom_valid),
      .fom_o        (fom)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // ---------------- the MAC: what it sends (M2P) ----------------
  logic [1:0] m_left;
  logic m_com, m_wr, m_train, m_unc_t;         // committed; a write; RxEqTraining among the uncommitted writes
  logic [11:0] m_a;
  logic m_first, m_last, m_go_t;               // m_go_t: RxEqTraining = 1 is committed now
  logic m_ev, m_ev_u, m_ev_uv;                 // RxEqEval as committed; uncommitted value
  assign m_first = m_left == '0 && m2p_i != '0;
  assign m_last  = m_left == 2'd1 && m_wr;
  assign m_train = m_a == 12'h004 && m2p_i[0];
  assign m_go_t  = m_last && m_com && (m_unc_t || m_train);
  logic m_ev_d;                                // RxEqEval after this clock
  always_comb begin
    m_ev_d = m_ev;
    if (m_last && m_com) begin
      if (m_a == 12'h006) m_ev_d = m2p_i[0];
      else if (m_ev_u) m_ev_d = m_ev_uv;
    end
  end
  // what it receives (P2M)
  logic [1:0] p_left;
  logic [11:0] p_a;
  logic p_com, p_wr, p_last, p_ack_t, p_ack_e;
  assign p_last  = p_left == 2'd1 && p_wr;
  assign p_ack_t = p_last && p_a == 12'h007 && p2m[0];     // RxEqTrainDone: the last byte is on the bus
  assign p_ack_e = p_last && p_a == 12'h00A;               // figure of merit
  logic t_open, e_open;                        // the MAC waits for its acknowledgment
  logic [3:0] p_wait;                          // clocks since our write_committed, no write_ack yet (0: none open)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m_left  <= '0;
      m_com   <= 1'b0;
      m_wr    <= 1'b0;
      m_a     <= '0;
      m_unc_t <= 1'b0;
      m_ev    <= 1'b0;
      m_ev_u  <= 1'b0;
      m_ev_uv <= 1'b0;
      p_left  <= '0;
      p_com   <= 1'b0;
      p_wr    <= 1'b0;
      p_a     <= '0;
      p_wait  <= '0;
      t_open  <= 1'b0;
      e_open  <= 1'b0;
    end else begin
      if (m_first) begin
        m_left <= m2p_i[7:4] inside {4'd1, 4'd2} ? 2'd2 : m2p_i[7:4] == 4'd3 ? 2'd1 : 2'd0;
        m_wr   <= m2p_i[7:4] inside {4'd1, 4'd2};
        m_com  <= m2p_i[7:4] == 4'd2;
        m_a[11:8] <= m2p_i[3:0];
      end else if (m_left != '0) begin
        m_left <= m_left - 2'd1;
        if (m_left == 2'd2) m_a[7:0] <= m2p_i;
      end
      if (m_last) begin
        m_unc_t <= !m_com && (m_unc_t || m_train);
        if (m_com) m_ev_u <= 1'b0;
        else if (m_a == 12'h006) {m_ev_u, m_ev_uv} <= {1'b1, m2p_i[0]};
      end
      m_ev <= m_ev_d;
      if (p_left == '0 && p2m != '0) begin
        p_left <= p2m[7:4] inside {4'd1, 4'd2} ? 2'd2 : p2m[7:4] == 4'd4 ? 2'd1 : 2'd0;
        p_wr   <= p2m[7:4] inside {4'd1, 4'd2};
        p_com  <= p2m[7:4] == 4'd2;
        p_a[11:8] <= p2m[3:0];
      end else if (p_left != '0) begin
        p_left <= p_left - 2'd1;
        if (p_left == 2'd2) p_a[7:0] <= p2m;
      end
      if (m_first && m2p_i[7:4] == 4'd5) p_wait <= '0;
      else if (p_last && p_com) p_wait <= 4'd1;
      else if (p_wait != '0) p_wait <= p_wait + 4'd1;
      if (m_go_t) t_open <= 1'b1;
      else if (p_ack_t) t_open <= 1'b0;
      if (m_ev_d && !m_ev) e_open <= 1'b1;
      else if (p_ack_e) e_open <= 1'b0;
    end
  end

  // ---------------- what the MAC keeps to ----------------
  // One training and one evaluation at a time, the next one only after the acknowledgment (PIPE Table 7-6 "full handshake",
  // §8.21; p6_eq does so for evaluations). write_ack within MAC_ACK clocks (PIPE §6.1.4: p6_msgbus takes 4 at most, proven
  // in p6_phy_pipe_regs), and only for a write.
  always_comb if (m_go_t) assume (!t_open);
  always_comb if (m_ev_d && !m_ev) assume (!e_open);
  always_comb if (m_first && m2p_i[7:4] == 4'd5) assume (p_wait != '0);
  always_comb assume (32'(p_wait) <= MAC_ACK);
  always_comb assume (u_pipe.f_sel == 3'd7);     // its own properties follow the register with RxEqEval here

  // ---------------- a change of PowerDown or RxStandby while a request is open ----------------
  logic [3:0] f_pd;
  logic f_stby, f_chg;
  always_ff @(posedge clk) begin
    f_pd   <= power_down_i;
    f_stby <= rx_standby_i;
  end
  assign f_chg = rx_standby_i != f_stby;
  // A new PowerDown is held until its PhyStatus (PIPE §8.3; p6_pipe_ctrl: proven in p6_mac_ctrl)
  always_comb if (rst_n && f_past && (f_pd != u_ctrl.pd_q || u_ctrl.st_q == 4'd3)) assume (power_down_i == f_pd);
  // t_pd, e_pd: open when the new PowerDown came (from the clock after its last byte on), not acknowledged yet. t_st, e_st: the same for RxStandby
  logic t_pd, e_pd, t_st, e_st, f_ab1;         // f_ab1: the clock after a change of RxStandby
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {t_pd, e_pd, t_st, e_st, f_ab1} <= '0;
    else begin
      t_pd  <= !p_ack_t && (t_pd || (t_open && power_down_i != f_pd));
      e_pd  <= !p_ack_e && (e_pd || (e_open && power_down_i != f_pd));
      t_st  <= !p_ack_t && (t_st || (t_open && f_chg));
      e_st  <= !p_ack_e && (e_st || (e_open && f_chg));
      f_ab1 <= f_chg;
    end
  end

  // ---------------- where a request is on its way ----------------
  logic f_sent_t, f_sent_e;                    // its acknowledgment is on the bus, last byte not seen yet
  assign f_sent_t = u_pipe.f_txn != '0 && u_pipe.f_ta == 12'h007;
  assign f_sent_e = u_pipe.f_txn != '0 && u_pipe.f_ta == 12'h00A;
  logic f_job_t, f_job_e;                      // it is ready to be sent
  assign f_job_t = u_pipe.pend_q[2] || (u_pipe.act_q && u_pipe.job_q == 2'd2);
  assign f_job_e = u_pipe.pend_q[1] || (u_pipe.act_q && u_pipe.job_q == 2'd1);
  logic f_pw_status;                           // PhyStatus for a new PowerDown
  assign f_pw_status = phy_status && u_ctrl.f_pw && u_ctrl.f_rst;

  always_comb begin
    if (rst_n && f_past) begin
      // one acknowledgment for each request, none without one
      if (p_ack_t) assert (t_open);
      if (p_ack_e) assert (e_open);
      assert (3'(train_start) + 3'(u_events.train_req_o) + 3'(f_job_t) + 3'(f_sent_t) == 3'(t_open));
      assert (3'(eval_start) + 3'(eval) + 3'(f_job_e) + 3'(f_sent_e) == 3'(e_open));
      // after an abort the firmware is not needed any more: the acknowledgment is ready or on the bus
      if (t_st && !f_ab1) assert (f_job_t || f_sent_t);
      if (e_st && !f_ab1) assert (f_job_e || f_sent_e);
      // PhyStatus for a new PowerDown: the MAC has the last byte of every acknowledgment, and nothing else is on the bus
      if (f_pw_status) assert (!t_pd && !e_pd);
    end
  end

  // ---------------- the bus becomes free: f_m falls in every clock in which no new work comes ----------------
  localparam int unsigned C = MAC_ACK + 4;     // a committed write until its write_ack
  logic [9:0] f_m, f_m_q;
  logic f_new, f_busy_q;
  always_comb begin
    f_m = 10'(u_pipe.u_bus.ack_pend_q) + (u_pipe.u_bus.cpl_pend_q ? 10'd2 : 10'd0);
    if (u_pipe.pend_q[0]) f_m += 10'(10 + C);
    if (u_pipe.pend_q[1]) f_m += 10'(1 + C);
    if (u_pipe.pend_q[2]) f_m += 10'(1 + C);
    if (u_pipe.pend_q[3]) f_m += 10'(4 + C);
    if (u_pipe.act_q) f_m += 10'(C) + 10'd3 * 10'(2'(u_pipe.last - u_pipe.step_q));
    if (!u_pipe.u_bus.wait_ack_q) f_m += 10'(u_pipe.u_bus.left_q);
    else f_m += 10'(MAC_ACK + 3) - (p_wait != '0 ? 10'(p_wait) + 10'd2 : 10'(2'd3 - u_pipe.f_txn));
  end
  // new work: a write or read of the MAC, or a new job
  assign f_new = m_left != '0 || (m_first && m2p_i[7:4] != 4'd5)
                 || limits_go || train_done || u_pipe.fom_go || u_pipe.get;
  logic f_new_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_m_q    <= '0;
      f_new_q  <= 1'b1;
      f_busy_q <= 1'b0;
    end else begin
      f_m_q    <= f_m;
      f_new_q  <= f_new;
      f_busy_q <= busy;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      if (f_busy_q && !f_new_q) assert (f_m < f_m_q);
      if (busy) assert (f_m != '0);
      assert (32'(f_m) <= 26 + 6 * C);
    end
  end

  // ---------------- invariants ----------------
  always_comb begin
    if (rst_n && f_past) begin
      assert (m_left == u_pipe.f_left && m_unc_t == u_pipe.f_trp);
      if (m_left != '0) assert (m_wr == u_pipe.f_isw && m_com == u_pipe.f_com && m_a[11:8] == u_pipe.f_wa[11:8]);
      if (m_left == 2'd1 && m_wr) assert (m_a == u_pipe.f_wa);
      assert (m_ev == u_pipe.f_cval[0] && m_ev_u == u_pipe.f_pv && (!m_ev_u || m_ev_uv == u_pipe.f_pval[0]));
      assert (p_left == (u_pipe.f_txn == 2'd2 ? 2'd2 : u_pipe.f_txn == 2'd1 ? 2'd1 : p_left & 2'd1));
      if (u_pipe.f_txn == '0 || u_pipe.f_txn == 2'd3) assert (p_left == '0 || (p_left == 2'd1 && !p_wr));
      if (u_pipe.f_txn == 2'd2) assert (p_wr && p_com == u_pipe.f_tcom && p_a[11:8] == u_pipe.f_ta[11:8]);
      if (u_pipe.f_txn == 2'd1) assert (p_wr && p_com == u_pipe.f_tcom && p_a == u_pipe.f_ta);
      if (u_pipe.f_txn == 2'd3) assert (p_left == '0);
      assert (u_pipe.u_bus.wait_ack_q == (p_wait != '0 || (u_pipe.f_txn != '0 && u_pipe.f_tcom)));
      if (u_pipe.f_txn != '0) assert (p_wait == '0);
      if (f_sent_t || f_sent_e) assert (u_pipe.f_tcom);
      assert (u_pipe.f_topen == u_events.train_req_o);
      assert (u_pipe.u_bus.group_q == (u_pipe.act_q && u_pipe.step_q != '0));
      if (t_pd || t_st) assert (t_open);
      if (t_pd || t_st) assert (!train_start);
      if (e_pd || e_st) assert (!eval_start);
      if (t_pd || e_pd) assert (u_ctrl.st_q == 4'd3 || f_pd != u_ctrl.pd_q);
      if (u_ctrl.st_q == 4'd3 && u_ctrl.f_age != '0 && t_pd) assert (f_job_t || f_sent_t);
      if (u_ctrl.st_q == 4'd3 && u_ctrl.f_age != '0 && e_pd) assert (f_job_e || f_sent_e);
      if (u_ctrl.st_q == 4'd3 && u_ctrl.f_age == '0) assert (abort);
      if (e_pd || e_st) assert (e_open);
      assert (u_ctrl.stby_q == f_stby || !u_ctrl.f_rst);
    end
  end

  logic f_two;                                 // both kinds were open when PowerDown changed
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_two <= 1'b0;
    else if (t_open && e_open && power_down_i != f_pd) f_two <= 1'b1;
  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_pw_status && f_two);
      cover (p_ack_t && t_st);
      cover (p_ack_e && e_st);
      cover (p_ack_t && !t_st && !t_pd);
    end
  end
endmodule
