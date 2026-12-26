// Formal top: the commands of the firmware on their way to the receiver clock and back, with a setting in the same snapshot:
// the real block p6_phy_rx_link. The receiver is reset alone in every rate change. All three commands are free; one of them,
// chosen freely, is followed (f_k: 0 load, 1 eye_start, 2 any write). load_o also comes with the first snapshot after a
// reset, eye_start_o does not; the third one gives no pulse, but its flip bit arrives in the same way.
module p6_phy_rx_cmd (
    input logic       clk,
    input logic       rst_n,
    input logic [2:0] cmd3_i,         // any time, also while one is on its way
    input logic       val_i,          // a setting: any value, any time
    input logic       mark_i,         // formal only: follow this command
    input logic       sts_i,
    input logic       rx_clk,
    input logic       rx_rst_n
);

  (* anyconst *) logic [1:0] f_k;
  always_comb assume (f_k != 2'd3);

  // Signals inside p6_phy_rx_link, connected in the .sby file after flattening
  (* keep *) wire [2:0] f_flip3, f_echo3, f_frx3, f_seen3, f_wait3, f_echoq3;
  (* keep *) wire up, set_new, first_q;

  logic [2:0] open3;
  logic load, eye_start;
  logic cmd_i, flip, open, echo, flip_rx, seen_q, pulse, eye, val_rx;
  assign cmd_i   = cmd3_i[f_k];
  assign flip    = f_flip3[f_k];
  assign open    = open3[f_k];
  assign echo    = f_echo3[f_k];
  assign flip_rx = f_frx3[f_k];
  assign seen_q  = f_seen3[f_k];
  assign pulse   = f_k == 2'd0 ? load : first_q ? set_new : flip_rx != seen_q;
  assign eye     = f_k == 2'd1 ? eye_start : !first_q && flip_rx != seen_q;

  // formal only: each word to the receiver carries the number of the receiver's reset (modulo 4), and if it had ended
  logic [1:0] f_ep, f_ep_rx;
  logic f_run_rx;
  logic with_q, with_rx;               // formal only: the flip bit includes the command that is followed

  p6_phy_rx_link #(
      .SET_W(5),
      .STS_W(1)
  ) u_link (
      .clk        (clk),
      .rst_n      (rst_n),
      .cmd_i      (cmd3_i),
      .open_o     (open3),
      .set_i      ({f_ep, rx_rst_n, with_q, val_i}),
      .sts_o      (),
      .rx_clk     (rx_clk),
      .rx_rst_n   (rx_rst_n),
      .set_o      ({f_ep_rx, f_run_rx, with_rx, val_rx}),
      .load_o     (load),
      .eye_start_o(eye_start),
      .sts_i      (sts_i)
  );

  // ---------------- environment ----------------
  // Reset# starts both resets; the receiver's one also comes alone (p6_phy_lane: dp_rst_n_i, every rate change).
  // p6_phy_snapshot holds the assumption on its length.
  (* gclk *) logic f_clk;
  logic f_r, f_c, f_mark;
  logic [2:0] f_cmd;
  logic f_val;
  initial f_r = 1'b0;
  initial assume (!rst_n && !rx_rst_n);
  always_ff @(posedge f_clk) {f_r, f_c, f_cmd, f_val, f_mark} <= {rst_n, clk, cmd3_i, val_i, mark_i};
  always_comb if (f_r && !rst_n) assume (!rx_rst_n);
  // The inputs come from flops of the register clock, which are in reset with it.
  always_comb if (f_r && !(clk && !f_c)) assume (cmd3_i == f_cmd && val_i == f_val && mark_i == f_mark);
  always_comb if (!rst_n) assume (cmd3_i == '0);

  // ---------------- one command, chosen freely with mark_i ----------------
  // Signals inside the blocks, connected in the .sby file
  logic f_wait, f_echo_q;
  assign f_wait = f_wait3[f_k];
  assign f_echo_q = f_echoq3[f_k];
  (* keep *) wire [7:0] f_hold1w;                               // u_to_rx.hold_q: {flip, reset, ended, with, value}
  logic [5:0] f_hold1;                                          // {reset, ended, flip, with, value}
  assign f_hold1 = {f_hold1w[4:2], f_hold1w[{1'b1, f_k} + 3'd1], f_hold1w[1:0]};
  (* keep *) wire [5:0] f_ring1;                                // u_to_rx.f_ring
  (* keep *) wire f_none1;                                      // u_to_rx.f_none
  (* keep *) wire f_old1;                                       // u_to_rx.f_old
  (* keep *) wire [4:0] f_hold2w;                               // u_from_rx.hold_q: {up, echo, status}
  logic [1:0] f_hold2;                                          // {up, echo}
  assign f_hold2 = {f_hold2w[4], f_hold2w[{1'b0, f_k} + 3'd1]};
  (* keep *) wire f_req, f_req_dst, f_ack, f_ack_src;           // u_from_rx
  (* keep *) wire f_alone1, f_alone2;                          // f_alone_q of the two snapshots
  logic f_given, f_got, f_got_eye;
  logic f_flip_q, f_moved;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_given  <= 1'b0;
      with_q   <= 1'b0;
      f_flip_q <= 1'b0;
      f_moved  <= 1'b0;
    end else begin
      if (cmd_i && mark_i) f_given <= 1'b1;
      if (up && flip == echo && (cmd_i || f_wait)) with_q <= with_q || f_given || (cmd_i && mark_i);
      f_moved  <= up && flip == echo && (cmd_i || f_wait);
      f_flip_q <= flip;
    end
  end
  always_ff @(posedge rx_clk or negedge rst_n) begin
    if (!rst_n) begin
      f_got     <= 1'b0;
      f_got_eye <= 1'b0;
    end else if (rx_rst_n && with_rx) begin
      if (pulse) f_got <= 1'b1;
      if (eye) f_got_eye <= 1'b1;
    end
  end

  always_comb begin
    // open_o (busy) = 0: the receiver has had both kinds of pulse for every command given, also for one that had to
    // wait and for one given before, during or after a reset of the receiver
    if (rst_n && f_given && !open) assert (f_got && f_got_eye);
    if (f_got) assert (f_given);
    // with_q moves exactly when the flip bit does
    if (rst_n) assert (f_moved == (flip != f_flip_q));
  end

  // The setting comes with the pulse: if it was written before the command that is followed (or with it) and not changed
  // since, the receiver has it from the pulse for this command on.
  logic f_kept, f_wval;               // val_i has not changed since the command; its value then
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_kept <= 1'b0;
    else if (cmd_i && mark_i && !f_given) f_kept <= 1'b1;
    else if (val_i != f_wval) f_kept <= 1'b0;
  end
  always_ff @(posedge clk) if (cmd_i && mark_i && !f_given) f_wval <= val_i;
  always_comb if (rst_n && f_given && f_kept && with_rx) assert (val_rx == f_wval);

  // No setting from before the end of a reset of the receiver is used after it: the outputs stay 0 until the receiver has a
  // word that was taken afterwards.
  logic f_rr, f_taken;                // f_taken: the register side has taken a word since the common reset
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_taken <= 1'b0;
    else f_taken <= 1'b1;
  logic [1:0] f_ep_q;
  initial {f_rr, f_ep_q} = 3'b000;
  always_ff @(posedge f_clk) {f_rr, f_ep_q} <= {rx_rst_n, f_ep};
  assign f_ep = f_ep_q + 2'(f_rr && !rx_rst_n);
  always_comb begin
    if (rst_n && rx_rst_n) begin
      if (first_q && !set_new) assert (!flip_rx && !with_rx && !val_rx);
      else assert (f_ep_rx == f_ep && f_run_rx);
      // invariants
      if (!f_old1 && f_taken) assert (f_hold1[5:4] == f_ep && f_hold1[3]);
    end
    if (first_q && !set_new) assert (f_none1);
    if (!f_taken) assert (f_ring1 == '0 || (!rst_n && !rx_rst_n) || f_rr != rx_rst_n);
  end

  // ---------------- how often a command arrives ----------------
  // Without a reset of the receiver alone: once. Each time the register side learns of such a reset, once more at most.
  // f_credit: pulses this command may still give.
  logic f_up_q, f_fell;
  logic [2:0] f_credit;
  initial {f_up_q, f_credit} = '0;
  assign f_fell = f_up_q && !up && f_given;
  logic f_eye_t, f_eye_tq;                    // flips with each eye pulse
  always_ff @(posedge rx_clk or negedge rst_n)
    if (!rst_n) f_eye_t <= 1'b0;
    else if (rx_rst_n && eye) f_eye_t <= !f_eye_t;
`ifdef ONE_COMMAND
  always_comb if (cmd_i) assume (mark_i && !f_given);           // the only command
  logic f_given_q;
  logic [3:0] f_left;                         // f_credit with the events of this moment
  initial f_given_q = 1'b0;
  assign f_left = !f_given ? 4'd0 : 4'(f_credit) + 4'(f_given && !f_given_q) + 4'(f_fell) - 4'(f_eye_t != f_eye_tq);
  always_ff @(posedge f_clk) begin
    f_up_q    <= up;
    f_eye_tq  <= f_eye_t;
    f_given_q <= f_given;
    f_credit  <= f_left > 4'd7 ? 3'd7 : f_left[2:0];
  end
  logic f_conf;                               // the command has been confirmed: busy went back to 0
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) f_conf <= 1'b0;
    else if (f_given && !open) f_conf <= 1'b1;
  logic f_way_on;                             // a change of the flip bit is on its way and will give a pulse
  assign f_way_on = first_q ? (set_new ? flip_rx != flip : f_hold1[2] != flip) : seen_q != flip;
  always_comb begin
    if (rst_n && f_given) begin
      assert (f_left <= 4'd8);
      assert (f_left >= 4'(f_wait || (!up && flip != f_echo_q)) + 4'(f_way_on));
      if (rx_rst_n && eye) assert (f_left != '0);
      if (f_conf) assert (!open && !(rx_rst_n && eye));         // a confirmed command never comes back
    end
    if (rst_n && !f_given) assert (!f_wait && !flip && !f_conf && !f_hold1[2] && !(rx_rst_n && eye));
    if (rst_n && !f_given) assert (!f_echo_q && !(up && echo) && !flip_rx && !seen_q && !f_hold2[0]);
    if (f_conf) assert (f_given);
    if (!rst_n) assert (!f_eye_t);
  end
`endif

  // ---------------- invariants (for the induction) ----------------
  // f_notice: the receiver has been in reset, and the register side has not seen it yet
  logic f_notice, f_notice_q, f_rxc;          // f_rxc: a receiver clock since its reset
  initial f_notice_q = 1'b0;
  always_ff @(posedge f_clk) f_notice_q <= f_notice;
  assign f_notice = up && (!rx_rst_n || f_notice_q);
  always_ff @(posedge rx_clk or negedge rx_rst_n)
    if (!rx_rst_n) f_rxc <= 1'b0;
    else f_rxc <= 1'b1;
  logic f_e;                                  // the echo that counts (p6_phy_cmd)
  assign f_e = up ? echo : f_echo_q;
  logic f_vrx;                                // flip_rx holds a word taken since the reset
  assign f_vrx = !first_q || set_new;
  // Along the way flip -> held word -> receiver -> echo -> held word -> echo, over the places that hold something valid, at
  // most one change is on its way.
  logic [2:0] f_chg;
  logic f_l1, f_l2, f_l3;
  always_comb begin
    f_l1 = f_vrx ? flip_rx : f_hold1[2];
    f_l2 = !first_q ? seen_q : f_l1;
    f_l3 = f_hold2[1] ? f_hold2[0] : f_l2;
    f_chg = 3'(flip != f_hold1[2]) + 3'(f_hold1[2] != f_l1) + 3'(f_l1 != f_l2) + 3'(f_l2 != f_l3) + 3'(f_l3 != f_e);
  end
  logic f_open;                               // open_o without the command of this moment
  assign f_open = f_wait || flip != f_e;
  always_comb begin
    if (rst_n) begin
      assert (f_chg <= 3'd1);
      // the first word back after a reset says "down", and no other one is sent before it has arrived
      if (f_notice) assert (!f_hold2[1]);
      if (f_notice && rx_rst_n && !f_rxc) assert (!f_req && !f_ack && !f_ack_src && first_q && !set_new);
      if (f_notice && rx_rst_n && f_rxc) assert (f_req != f_ack && f_ack_src != f_req);
      if (rx_rst_n && !f_rxc) assert (first_q && !set_new);
      if (first_q) assert (!f_hold2[1] && (!up || f_notice));
      // no word that says "up" is taken in the clock right after one that says "down"
      if (!up && flip != f_echo_q && !f_wait) assert (f_req_dst == f_ack || !f_hold2[1]);
      // the marker travels with the flip bit
      if (f_given) assert (with_q || f_wait);
      if (with_q) assert (f_given);
      if (f_hold1[1]) assert (with_q);
      if (with_rx) assert (f_hold1[1] && f_vrx);
      if (f_hold1[2] == flip) assert (f_hold1[1] == with_q);
      if (f_vrx && flip_rx == f_hold1[2]) assert (with_rx == f_hold1[1]);
      if (f_kept) assert (f_given);
      if (f_kept && f_hold1[1]) assert (f_hold1[0] == f_wval);
      // what the receiver has seen, and what the word on the way back says, was a pulse or will be given again
      if (f_got_eye) assert (f_got);
      if (with_q && !f_open) assert (f_got_eye);
      if (with_q && !f_wait && !f_notice && (up || flip == f_echo_q)) begin
        if (!first_q && seen_q == flip) assert (f_got_eye);
        if (f_hold2[1] && f_hold2[0] == flip) assert (f_got_eye);
      end
    end
    if (!rst_n) assert (!f_given && !f_got && !f_got_eye && !with_q && !with_rx && !flip_rx && !seen_q && !f_hold2[0]);
    if (!rst_n) assert (!f_hold1[2] && !f_hold1[1] && !flip);
    if (!rst_n && rx_rst_n) assert (!f_alone1 && !f_alone2);                // the register side is never in reset alone
    if (!rst_n) assert (first_q && !set_new && !up && !f_hold2[1] && !f_echo_q && !f_wait && !f_kept);
  end

`ifdef P6_COVER
  // Reached: a command given again after a reset, and one given while the receiver is in reset
  logic f_twice, f_in_rst;
  initial {f_twice, f_in_rst} = 2'b00;
  always_ff @(posedge rx_clk) if (rx_rst_n && eye && f_got_eye) f_twice <= 1'b1;
  always_ff @(posedge clk) if (rst_n && cmd_i && mark_i && !f_given && !rx_rst_n) f_in_rst <= 1'b1;
  always_comb begin
    cover (f_got_eye && !open);
    cover (f_twice);
    cover (f_in_rst && f_given && !open);
  end
`endif

endmodule
