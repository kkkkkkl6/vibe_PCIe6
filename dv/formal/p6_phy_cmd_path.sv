// Formal top: a command of the firmware on its way to PCLK and back, and the request of the MAC it answers
// (p6_phy_cmd -> p6_phy_snapshot -> p6_phy_events -> p6_phy_snapshot, connected as in p6_phy_lane_csr). One kind of
// request, chosen by TRAIN: calibration, or receiver training (which the MAC can also end with abort).
module p6_phy_cmd_path #(
    parameter int TRAIN = 0
) (
    input logic       clk,
    input logic       rst_n,
    input logic       cmd_i,
    input logic [1:0] val_i,
    input logic       pclk,
    input logic       prst_n,
    input logic       go_i,
    input logic       abort_i,
    input logic       reread_i,       // formal only: the firmware takes the number of the training again
    input logic [2:0] other_flip_i,   // the other commands and requests of p6_phy_events: free
    input logic       other_go_i,
    input logic       eval_start_i,
    input logic [7:0] fom_i,
    input logic [3:0] fom_seq_i
);

  logic flip, open, echo, flip_p, req_p, req, echo_p, done;
  logic [1:0] val_p;
  logic [2:0] echo3;
  logic cal_req, train_req, cal_done, train_done;
  logic [11:0] seq_p, seq, ans_p;             // number of the training: in PCLK, in pipe_status, with the answer
  logic [11:0] ans_q;                         // pipe_train.seq
  // formal only: the full number of each training (16 bits) travels next to the 12 bits of the design. f_num: the last one
  // started, f_num_c: with the status, f_num_q: with the number the firmware has read, f_num_a: with the answer
  logic [15:0] f_num, f_num_c, f_num_q, f_num_a;

  p6_phy_cmd #(
      .N(1)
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
      .WIDTH(31)
  ) u_to_pclk (
      .src_clk  (clk),
      .src_rst_n(rst_n),
      .d_i      ({f_num_q, ans_q, flip, val_i}),
      .dst_clk  (pclk),
      .dst_rst_n(prst_n),
      .q_o      ({f_num_a, ans_p, flip_p, val_p}),
      .new_o    ()
  );
  p6_phy_events u_events (
      .clk          (pclk),
      .rst_n        (prst_n),
      .cal_go_i     (TRAIN ? other_go_i : go_i),
      .train_start_i(TRAIN ? go_i : other_go_i),
      .eval_start_i (eval_start_i),
      .abort_i      (abort_i),
      .flip_i       ({TRAIN ? other_flip_i[2] : flip_p, TRAIN ? flip_p : other_flip_i[1], other_flip_i[0]}),
      .fom_i        (fom_i),
      .fom_seq_i    (fom_seq_i),
      .train_seq_i  (ans_p),
      .echo_o       (echo3),
      .cal_req_o    (cal_req),
      .train_req_o  (train_req),
      .eval_seq_o   (),
      .train_seq_o  (seq_p),
      .cal_done_o   (cal_done),
      .train_done_o (train_done),
      .fom_valid_o  (),
      .fom_o        ()
  );
  // The figure of merit has its own proof: p6_phy_fom_path.sv
  assign echo_p = TRAIN ? echo3[1] : echo3[2];
  assign req_p  = TRAIN ? train_req : cal_req;
  assign done   = TRAIN ? train_done : cal_done;
  p6_phy_snapshot #(
      .WIDTH(30)
  ) u_from_pclk (
      .src_clk  (pclk),
      .src_rst_n(prst_n),
      .d_i      ({f_num, seq_p, echo_p, req_p}),
      .dst_clk  (clk),
      .dst_rst_n(rst_n),
      .q_o      ({f_num_c, seq, echo, req}),
      .new_o    ()
  );

  logic shown, arrive;
  assign shown  = req && !open;               // what the firmware reads in pipe_status
  assign arrive = flip_p != echo_p;           // the pulse in PCLK

  // ---------------- environment ----------------
  // Both resets come from Reset# (p6_phy: u_prst, u_csr_rst): they start together and end in any order.
  (* gclk *) logic f_clk;
  logic f_r, f_pr;
  initial {f_r, f_pr} = 2'b00;
  initial assume (!rst_n && !prst_n);
  always_ff @(posedge f_clk) {f_r, f_pr} <= {rst_n, prst_n};
  always_comb if ((f_r && !rst_n) || (f_pr && !prst_n)) assume (!rst_n && !prst_n);
  // The inputs come from flops of their clock: they change only with it.
  logic f_c, f_pc, f_cmd, f_go, f_ab;
  logic [1:0] f_val;
  always_ff @(posedge f_clk) begin
    {f_c, f_pc, f_cmd, f_go, f_ab, f_val} <= {clk, pclk, cmd_i, go_i, abort_i, val_i};
  end
  always_comb if (f_r && !(clk && !f_c)) assume (cmd_i == f_cmd && val_i == f_val);
  always_comb if (f_pr && !(pclk && !f_pc)) assume (go_i == f_go && abort_i == f_ab);
  // The firmware answers a request once, any time after it has read it in pipe_status (phy_csr.md §3), and does not change
  // the value of an answer that is on its way.
  logic f_saw;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_saw <= 1'b0;
    else f_saw <= !cmd_i && (f_saw || shown);
  always_comb if (cmd_i) assume (rst_n && f_saw);
  // The answer to a training carries the number that the firmware has read with the request (phy_csr.md §3).
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {f_num_q, ans_q} <= '0;
    else if (shown && (!f_saw || reread_i)) {f_num_q, ans_q} <= {f_num_c, seq};
  logic [1:0] f_cval;
  always_ff @(posedge clk) f_cval <= val_i;
  always_comb if (open && !cmd_i) assume (val_i == f_cval);
  // p6_phy_ctrl asks for a calibration only when the one before has ended.
  always_comb if (go_i) assume (prst_n && (TRAIN || !req_p));

  // The limit of a number modulo 4096: fewer than 4096 trainings start between the moment the status was taken from which the
  // firmware read the number and the arrival of its answer. Two starts are at least 4 PCLKs apart (proven in
  // p6_phy_pipe_regs), so this holds if all that takes less than 16,380 PCLKs: 16.3 us at 1 GHz. The firmware takes about
  // 4 us (T_EVAL_LMS = 3500 blocks). (16 bits here: also not 65,536 or more.)
  logic [15:0] f_newer;                       // trainings started after the one the answer is for
  assign f_newer = f_num - f_num_q;
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_num <= '0;
    else if (TRAIN && go_i) f_num <= f_num + 16'd1;
  always_comb if (TRAIN && flip != echo_p) assume (f_newer < 16'd4096);

  // ---------------- properties ----------------
  logic f_due;                                // a command was given and has not arrived
  logic f_due_c, f_due_p;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_due_c <= 1'b0;
    else if (cmd_i && f_due_c == f_due_p) f_due_c <= !f_due_c;
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_due_p <= 1'b0;
    else if (arrive) f_due_p <= f_due_c;
  assign f_due = f_due_c != f_due_p;

  logic f_after;                              // the clock after an answer that no new request came with
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_after <= 1'b0;
    else f_after <= done && !go_i;

  // Training: train_done_o is the acknowledgment to the MAC. The open training ends with it, by its own answer, or by abort_i
  // (PowerDown or RxStandby has changed: PIPE 7.1 Table 6-5, "abort the request and return the handshake acknowledgment").
  // Nothing else ends it or gives it: a stale answer leaves the open training open, and a late answer after an abort gives
  // nothing.
  logic f_keep;                               // the training that was open stays open
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_keep <= 1'b0;
    else f_keep <= req_p && !done;
  always_comb begin
    if (TRAIN && (rst_n || prst_n)) begin
      if (!req_p) assert (!done);
      if (req_p) assert (done == (abort_i || (arrive && f_num_a == f_num)));
      if (arrive) assert (f_num_a == f_num_q && ans_p == ans_q);
      if (prst_n && f_keep) assert (req_p);
    end
  end

  logic [1:0] f_ans;
  always_ff @(posedge clk) if (cmd_i) f_ans <= val_i;

  always_comb begin
    if (rst_n || prst_n) begin
      if (!open) assert (!f_due);             // open = 0: the command has arrived
      if (arrive) assert (f_due);             // one pulse for one command, none without
      if (arrive) assert (val_p == f_ans);    // with the value given with it
      if (arrive && !TRAIN) assert (done);    // it answers the request that is open
      if (f_after) assert (!req_p);           // and ends it, so it is done once
    end
  end

  // ---------------- invariants (for the induction) ----------------
  // Along the way flip -> held word -> PCLK -> echo -> held word -> echo at most one change is on its way.
  // Yosys' parser has no references into instances: the .sby file connects these after flattening.
  (* keep *) wire [30:0] f_hold1;             // u_to_pclk.hold_q:   {full number, number, flip, value}
  (* keep *) wire [29:0] f_hold2;             // u_from_pclk.hold_q: {full number, number, echo, request}
  (* keep *) wire f_wait;                     // u_cmd.wait_q
  logic f_h1, f_h2;                           // the bits in the two held words
  assign f_h1 = f_hold1[2];
  assign f_h2 = f_hold2[1];
  logic [5:0] f_way;
  assign f_way = {flip, f_h1, flip_p, echo_p, f_h2, echo};
  always_comb begin
    if (rst_n || prst_n) begin
      assert (f_way == 6'b000000 || f_way == 6'b100000 || f_way == 6'b110000 || f_way == 6'b111000
              || f_way == 6'b111100 || f_way == 6'b111110 || f_way == 6'b111111 || f_way == 6'b011111
              || f_way == 6'b001111 || f_way == 6'b000111 || f_way == 6'b000011 || f_way == 6'b000001);
      assert (!f_wait);
      assert (f_due == (flip != echo_p));
      if (f_saw) assert (flip == echo);
      if (TRAIN) begin
        assert (seq_p == f_num[11:0] && seq == f_num_c[11:0] && ans_q == f_num_q[11:0]);
        assert (f_hold2[13:2] == f_hold2[25:14]);
        if (flip != echo && f_h1 == flip) assert (f_hold1[30:3] == {f_num_q, ans_q});
        if (flip != echo && flip_p == flip) assert ({f_num_a, ans_p} == {f_num_q, ans_q});
      end
      if (flip != echo) begin
        assert (val_i == f_ans);
        if (f_h1 == flip) assert (f_hold1[1:0] == f_ans);
        if (flip_p == flip) assert (val_p == f_ans);
      end
      if (!TRAIN) begin
        if (f_hold2[0] && f_h2 == echo_p) assert (req_p);
        if (req && echo == echo_p) assert (req_p);
        if (f_due || f_saw) assert (req_p);
      end
    end
    if (rst_n != prst_n) assert (f_way == '0 && !f_due);
    if (!prst_n) assert (f_hold2 == '0 && !req && !f_saw && f_num == '0);
  end

`ifdef STALE_ANSWER
  // An answer the firmware gave before the MAC ended the training (abort) does not end the next one
  // (dv/formal/p6_phy_train_stale.sby).
  logic f_void;
  always_ff @(posedge pclk or negedge prst_n)
    if (!prst_n) f_void <= 1'b0;
    else f_void <= !arrive && (f_void || (abort_i && f_due));
  always_comb begin
    if ((rst_n || prst_n) && f_void && !abort_i) assert (!done);
    if ((rst_n || prst_n) && f_void) assert (f_due && (!req_p || f_newer != '0));    // invariant
  end
  always_comb cover (f_void && arrive && req_p);
`endif

  // An answer arrives and the status shows no request afterwards.
  logic f_done1;
  initial f_done1 = 1'b0;
  always_ff @(posedge pclk) if (prst_n && done) f_done1 <= 1'b1;
  always_comb cover (f_done1 && rst_n && !open && !shown);
  logic f_stale1;                             // an answer that came too late, while the next training was open
  initial f_stale1 = 1'b0;
  always_ff @(posedge pclk) if (prst_n && arrive && req_p && !done) f_stale1 <= 1'b1;
  always_comb if (TRAIN) cover (f_stale1 && done);   // and the right one after it

endmodule
