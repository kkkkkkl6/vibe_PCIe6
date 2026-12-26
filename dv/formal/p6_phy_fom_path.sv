// Formal top: the figure of merit on its way from the firmware to the evaluation it was given for (p6_phy_cmd ->
// p6_phy_snapshot -> p6_phy_events, and the state of the evaluation back through p6_phy_snapshot, connected as in
// p6_phy_lane_csr). The two other commands and requests run beside it with free inputs. Each evaluation has a full
// number here (16 bits, formal only) that travels next to the 12 bits of the design.
module p6_phy_fom_path (
    input logic       clk,
    input logic       rst_n,
    input logic [2:0] cmd_i,            // {cal_done, train_done, fom}
    input logic [11:0] seq_i,           // register pipe_fom
    input logic [7:0] val_i,
    input logic       look_i,           // the firmware reads pipe_status and will answer what it sees
    input logic       pclk,
    input logic       prst_n,
    input logic       start_i,          // RxEqEval rises
    input logic       clear_i,          // the MAC clears RxEqEval
    input logic       cal_go_i,
    input logic       train_start_i,
    input logic [11:0] train_seq_i,
    input logic       abort_i
);

  logic [2:0] flip, open, echo, flip_p, echo_p;
  logic [11:0] seq_p, now_p, now;
  logic [7:0] val_p, fom;
  logic fom_valid, eval_p, eval;
  // formal only: full numbers
  logic [15:0] f_num, f_num_c, f_read, f_ans, f_ans_p;
  logic [7:0] f_val;

  p6_phy_cmd #(
      .N(3)
  ) u_cmd (
      .clk   (clk),
      .rst_n (rst_n),
      .cmd_i (cmd_i),
      .echo_i(echo),
      .down_i(1'b0),
      .flip_o(flip),
      .open_o(open)
  );
  p6_phy_snapshot #(
      .WIDTH(39)
  ) u_to_pclk (
      .src_clk  (clk),
      .src_rst_n(rst_n),
      .d_i      ({flip, seq_i, val_i, f_ans}),
      .dst_clk  (pclk),
      .dst_rst_n(prst_n),
      .q_o      ({flip_p, seq_p, val_p, f_ans_p}),
      .new_o    ()
  );
  p6_phy_events u_events (
      .clk          (pclk),
      .rst_n        (prst_n),
      .cal_go_i     (cal_go_i),
      .train_start_i(train_start_i),
      .eval_start_i (start_i),
      .abort_i      (abort_i),
      .flip_i       (flip_p),
      .fom_i        (val_p),
      .fom_seq_i    (seq_p),
      .train_seq_i  (train_seq_i),
      .train_seq_o  (),
      .echo_o       (echo_p),
      .cal_req_o    (),
      .train_req_o  (),
      .eval_seq_o   (now_p),
      .cal_done_o   (),
      .train_done_o (),
      .fom_valid_o  (fom_valid),
      .fom_o        (fom)
  );
  // eval_o of p6_phy_pipe_regs
  logic complete;
  assign complete = eval_p && fom_valid;
  always_ff @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      eval_p <= 1'b0;
      f_num  <= '0;
    end else begin
      if (start_i) eval_p <= 1'b1;
      else if (fom_valid || clear_i) eval_p <= 1'b0;
      if (start_i) f_num <= f_num + 16'd1;
    end
  end
  p6_phy_snapshot #(
      .WIDTH(32)
  ) u_from_pclk (
      .src_clk  (pclk),
      .src_rst_n(prst_n),
      .d_i      ({echo_p, eval_p, now_p, f_num}),
      .dst_clk  (clk),
      .dst_rst_n(rst_n),
      .q_o      ({echo, eval, now, f_num_c}),
      .new_o    ()
  );

  // ---------------- environment (as in p6_phy_cmd_path) ----------------
  // Both resets come from Reset# (p6_phy: u_prst, u_csr_rst): they start together and end in any order.
  (* gclk *) logic f_clk;
  logic f_r, f_pr, f_c, f_pc;
  logic [23:0] f_in;
  logic [4:0] f_pin;
  initial {f_r, f_pr} = 2'b00;
  initial assume (!rst_n && !prst_n);
  always_ff @(posedge f_clk) begin
    {f_r, f_pr, f_c, f_pc} <= {rst_n, prst_n, clk, pclk};
    f_in  <= {cmd_i, seq_i, val_i, look_i};
    f_pin <= {start_i, clear_i, cal_go_i, train_start_i, abort_i};
  end
  always_comb if ((f_r && !rst_n) || (f_pr && !prst_n)) assume (!rst_n && !prst_n);
  // The inputs come from flops of their clock: they change only with it.
  always_comb if (f_r && !(clk && !f_c)) assume ({cmd_i, seq_i, val_i, look_i} == f_in);
  always_comb if (f_pr && !(pclk && !f_pc)) assume ({start_i, clear_i, cal_go_i, train_start_i, abort_i} == f_pin);
  // An evaluation starts only when none is open: RxEqEval is the same register bit (p6_phy_pipe_regs).
  always_comb if (start_i) assume (prst_n && !eval_p);
  // The firmware reads a request with its number once or more, any time before it answers. It answers with the number it
  // read last, once, and leaves pipe_fom alone while the answer is on its way (lane_answer_fom in fw/drivers/lane.c).
  logic f_saw;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_saw  <= 1'b0;
      f_read <= '0;
      f_ans  <= '0;
      f_val  <= '0;
    end else begin
      f_saw <= !cmd_i[0] && (f_saw || (look_i && eval && !open[0]));
      if (look_i && eval && !open[0]) f_read <= {f_num_c[15:12], now};
      if (cmd_i[0]) {f_ans, f_val} <= {f_read, val_i};
    end
  end
  always_comb if (cmd_i != '0) assume (rst_n);
  always_comb if (cmd_i[0]) assume (f_saw && seq_i == f_read[11:0]);
  logic [19:0] f_reg;
  always_ff @(posedge clk) f_reg <= {seq_i, val_i};
  always_comb if (open[0] && !cmd_i[0]) assume ({seq_i, val_i} == f_reg);

  logic arrive;
  assign arrive = flip_p[0] != echo_p[0];
  // The limit of a number modulo 4096: fewer than 4096 evaluations start between the moment the firmware's status was taken
  // and the arrival of the answer. Two starts are at least 8 PCLKs apart (proven in p6_phy_pipe_regs), so this holds if all
  // that takes less than 32,760 PCLKs: 32 us at 1 GHz. The firmware takes about 19 us (two tries of 9348 blocks). (16 bits
  // here: also not 65,536 or more.)
  always_comb if (arrive) assume (16'(f_num - f_ans_p) < 16'd4096);

  // ---------------- properties ----------------
  logic f_mine;                         // the evaluation that is open is the one the answer was given for
  assign f_mine = eval_p && f_num == f_ans_p;
  always_comb begin
    if (rst_n && prst_n) begin
      if (complete) assert (f_mine);                                // never another evaluation
      if (fom_valid) assert (arrive && fom == f_val);               // one answer, one pulse, with its value
      if (arrive && f_mine) assert (complete);                      // and it is not lost
      if (arrive) assert (f_ans_p == f_ans && seq_p == f_ans[11:0] && val_p == f_val);
      if (!open[0]) assert (flip[0] == echo_p[0]);
    end
  end

  // ---------------- invariants (for the induction); the .sby file connects these wires ----------------
  (* keep *) wire [38:0] f_hold1;       // u_to_pclk.hold_q
  (* keep *) wire [31:0] f_hold2;       // u_from_pclk.hold_q
  (* keep *) wire [2:0] f_wait;         // u_cmd.wait_q
  logic [5:0] f_way;
  assign f_way = {flip[0], f_hold1[36], flip_p[0], echo_p[0], f_hold2[29], echo[0]};
  always_comb begin
    if (rst_n || prst_n) begin
      assert (f_way == 6'b000000 || f_way == 6'b100000 || f_way == 6'b110000 || f_way == 6'b111000
              || f_way == 6'b111100 || f_way == 6'b111110 || f_way == 6'b111111 || f_way == 6'b011111
              || f_way == 6'b001111 || f_way == 6'b000111 || f_way == 6'b000011 || f_way == 6'b000001);
      assert (!f_wait[0]);
      if (f_saw) assert (flip[0] == echo[0]);
      assert (now_p == f_num[11:0] && now == f_num_c[11:0] && f_hold2[27:16] == f_hold2[11:0]);
      if (flip[0] != echo[0]) begin
        assert ({seq_i, val_i} == {f_ans[11:0], f_val});
        if (f_hold1[36] == flip[0]) assert (f_hold1[35:0] == {f_ans[11:0], f_val, f_ans});
        if (flip_p[0] == flip[0]) assert ({seq_p, val_p, f_ans_p} == {f_ans[11:0], f_val, f_ans});
      end
    end
    if (rst_n != prst_n) assert (f_way == '0);
    if (!prst_n) assert (!f_hold2[28] && !eval && !f_saw);
  end

  logic f_late;                         // an answer came too late, while the next evaluation was open
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_late <= 1'b0;
    else if (arrive && eval_p && !f_mine) f_late <= 1'b1;
  always_comb begin
    cover (complete);
    cover (f_late && eval_p);
    cover (f_late && complete);         // the right answer after it
  end

endmodule
