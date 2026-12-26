// Error collection: Figure 6-2 of §6.2.5 in hardware, for one Function with Advanced Error Reporting.
//   * every error source has a pending bit; a TLP error also keeps its header
//   * one error per clock is taken through the figure: status bits, header log and First Error Pointer, message
//   * messages of one kind that wait are merged into one (§6.2.3.2)
// The registers are in p6_cfg. A status bit set here is visible one clock later, before the next error is judged,
// so two errors in a row see a consistent First Error Pointer.
module p6_err
  import p6_err_pkg::*;
(
    input  logic                   clk,
    input  logic                   rst_n,
    // errors without a header (pulses)
    input  logic                   rx_err_i,         // Receiver Error
    input  logic                   rollover_i,       // REPLAY_NUM Rollover
    input  logic                   replay_tmo_i,     // Replay Timer Timeout
    input  logic                   dl_proto_i,       // Data Link Protocol Error
    input  logic                   fc_proto_i,       // Flow Control Protocol Error
    input  logic                   overflow_i,       // Receiver Overflow
    input  logic                   cpl_tmo_i,        // Completion Timeout
    // error of a received TLP (pulse; at least 3 clocks apart)
    input  logic                   tlp_valid_i,
    input  tlp_err_t               tlp_err_i,
    // registers (p6_cfg)
    input  err_regs_t              regs_i,
    output err_set_t               set_o,
    // error messages to send
    output logic                   msg_valid_o,
    input  logic                   msg_ready_i,
    output logic [7:0]             msg_code_o
);

  // =================================================================== pending errors
  // position in the pending vector = priority (0 first)
  localparam int unsigned N = 8;
  localparam logic [N-1:0][4:0] BIT = '{COR_REPLAY_TMO, COR_ROLLOVER, COR_RX_ERR, UNC_CPL_TMO, UNC_FC_PROTO,
                                        UNC_OVERFLOW, UNC_DL_PROTO, 5'd0};
  logic [N-1:0] pend_q, in, take;
  tlp_err_t     tlp_q;

  assign in = {replay_tmo_i, rollover_i, rx_err_i, cpl_tmo_i, fc_proto_i, overflow_i, dl_proto_i, tlp_valid_i};
  assign take = pend_q & (~pend_q + 1'b1);  // lowest bit

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend_q <= '0;
      tlp_q  <= '0;
    end else begin
      pend_q <= (pend_q & ~take) | in;
      if (tlp_valid_i) tlp_q <= tlp_err_i;
    end
  end

  // =================================================================== Figure 6-2
  logic       go, is_cor, adv, fatal, cor_path, masked, ur, ur_quiet, record;
  logic [4:0] b;
  logic       send_cor, send_nf, send_f, fep_valid;
  logic [2:0] cur_q;   // message offered: {correctable, non-fatal, fatal}

  always_comb begin
    go = |pend_q;
    b = '0;
    for (int i = 1; i < int'(N); i++) if (take[i]) b = BIT[i];
    if (take[0]) b = tlp_q.err_bit;
    is_cor = |take[7:5];
    fatal = !is_cor && regs_i.unc_sever[b];
    adv = take[0] && tlp_q.advisory && !fatal;
    cor_path = is_cor || adv;
    ur = !is_cor && b == UNC_UR;
    fep_valid = regs_i.unc_status[regs_i.fep];

    set_o = '0;
    // §7.5.1.1.4: an ERR_FATAL or ERR_NONFATAL Message is sent while SERR# Enable is set
    set_o.sig_serr = msg_valid_o && msg_ready_i && !cur_q[2] && regs_i.serr;
    set_o.det_cor = go && cor_path;
    set_o.det_fatal = go && !cor_path && fatal;
    set_o.det_nonfatal = go && !cor_path && !fatal;
    set_o.det_ur = go && ur;
    masked = cor_path ? regs_i.cor_mask[adv ? COR_ADVISORY : b] : regs_i.unc_mask[b];
    if (go && cor_path) set_o.cor_set[adv ? COR_ADVISORY : b] = 1'b1;
    // an advisory error reaches the uncorrectable status only when Advisory Non-Fatal Error is not masked
    if (go && !is_cor && !(adv && masked)) set_o.unc_set[b] = 1'b1;
    record = |set_o.unc_set && !regs_i.unc_mask[b] && !fep_valid;

    send_cor = go && cor_path && !masked && regs_i.cere && !(ur && !regs_i.urre);
    ur_quiet = ur && !regs_i.urre && !regs_i.serr;
    send_f = go && !cor_path && fatal && !masked && (regs_i.serr || regs_i.fere) && !ur_quiet;
    send_nf = go && !cor_path && !fatal && !masked && (regs_i.serr || regs_i.nere) && !ur_quiet;

    // the pointer goes back to a reserved bit when software has cleared the error it names (§6.2.4.2)
    set_o.fep_we = record || (!fep_valid && regs_i.fep != FEP_NONE);
    set_o.fep = record ? b : FEP_NONE;
    set_o.log_we = record;
    set_o.log = take[0] ? tlp_q.hdr : '0;
    set_o.log_dw = take[0] ? 5'(tlp_q.hdr_dw) : 5'd0;
  end

  // =================================================================== messages: fatal, non-fatal, correctable
  logic [2:0] mp_q, mt;
  assign mt = mp_q & (~mp_q + 1'b1);
  // the message offered stays until it is taken, even if one of higher priority comes
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mp_q  <= '0;
      cur_q <= '0;
    end else begin
      if (cur_q == '0) begin
        cur_q <= mt;
        mp_q  <= (mp_q & ~mt) | {send_cor, send_nf, send_f};
      end else begin
        if (msg_ready_i) cur_q <= '0;
        mp_q <= mp_q | {send_cor, send_nf, send_f};
      end
    end
  end
  assign msg_valid_o = cur_q != '0;
  assign msg_code_o = cur_q[0] ? MSG_ERR_FATAL : cur_q[1] ? MSG_ERR_NONFATAL : MSG_ERR_COR;

`ifdef P6_CHECKS
  logic f_past = 1'b0;
  logic f_v, f_r;
  logic [7:0] f_c;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_v <= msg_valid_o;
    f_r <= msg_ready_i;
    f_c <= msg_code_o;
  end
  always_comb begin
    if (!f_past) assume (!rst_n);
    if (rst_n && f_past) begin
      if (f_v && !f_r) assert (msg_valid_o && msg_code_o == f_c);
      assert ($onehot0(cur_q));
      // one error at a time; a header is recorded only for an unmasked uncorrectable error
      assert ($onehot0(set_o.cor_set) && $onehot0(set_o.unc_set));
      if (set_o.log_we) assert (|(set_o.unc_set & ~regs_i.unc_mask) && set_o.fep_we && set_o.unc_set[set_o.fep]);
      if (send_f || send_nf) assert (|set_o.unc_set && !(|set_o.cor_set));
      if (set_o.det_cor) assert (|set_o.cor_set && !set_o.det_fatal && !set_o.det_nonfatal);
      // TLP errors are taken at once: the header register is never overwritten while in use
      if (tlp_valid_i) assert (!pend_q[0] || take[0]);
    end
  end
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_err.sby); errors, registers and the transmitter are free ---
  // One source of errors, chosen freely, and its place in the status registers (§7.8.4.2, §7.8.4.5), written apart from BIT
  logic [2:0] f_k;
  always_ff @(posedge clk) f_k <= f_k;
  logic f_in, f_due, f_set;
  tlp_err_t f_tlp;                       // the last TLP error
  always_comb begin
    f_in = 1'b0;
    f_set = 1'b0;
    case (f_k)
      3'd0: begin   // error of a TLP: its own bit, or Advisory Non-Fatal Error Status when that is masked
        f_in  = tlp_valid_i;
        f_set = set_o.unc_set[f_tlp.err_bit] || (f_tlp.advisory && set_o.cor_set[13] && regs_i.cor_mask[13]);
      end
      3'd1: {f_in, f_set} = {dl_proto_i, set_o.unc_set[4]};
      3'd2: {f_in, f_set} = {overflow_i, set_o.unc_set[17]};
      3'd3: {f_in, f_set} = {fc_proto_i, set_o.unc_set[13]};
      3'd4: {f_in, f_set} = {cpl_tmo_i, set_o.unc_set[14]};
      3'd5: {f_in, f_set} = {rx_err_i, set_o.cor_set[0]};
      3'd6: {f_in, f_set} = {rollover_i, set_o.cor_set[8]};
      default: {f_in, f_set} = {replay_tmo_i, set_o.cor_set[12]};
    endcase
  end
  // f_due: this error came and is not in a status register yet
  logic f_served;
  assign f_served = f_due && take[f_k];
  logic [2:0] f_new, f_newq, f_since;    // {correctable, non-fatal, fatal}: errors that ask for a message; since the
  logic [2:0] f_code, f_start;           // last offer of this kind. f_start: an offer starts now
  logic f_open;                          // the offer of the clock before was not taken
  assign f_new = {send_cor, send_nf, send_f};
  assign f_code = !msg_valid_o ? 3'b000 :
                  {msg_code_o == MSG_ERR_COR, msg_code_o == MSG_ERR_NONFATAL, msg_code_o == MSG_ERR_FATAL};
  assign f_start = f_open ? 3'b000 : f_code;
  logic f_wait;                          // a message is owed and none is offered: for one clock at most
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_due  <= 1'b0;
      f_newq  <= '0;
      f_since <= '0;
      f_open  <= 1'b0;
      f_wait <= 1'b0;
      f_tlp  <= '0;
    end else begin
      f_due <= f_in || (f_due && !take[f_k]);
      if (tlp_valid_i) f_tlp <= tlp_err_i;
      f_newq  <= f_new;
      f_since <= (f_since & ~f_start) | f_newq;
      f_open  <= msg_valid_o && !msg_ready_i;
      f_wait  <= mp_q != '0 && !msg_valid_o;
    end
  end
  always_comb begin
    if (rst_n && f_past) begin
      // no error is lost, and each one sets its own status bit when it is served
      assert (pend_q[f_k] == f_due);
      if (f_served) assert (f_set);
      if (pend_q == '0) assert (set_o.unc_set == '0 && set_o.cor_set == '0 && f_new == '0);
      if (pend_q != '0) assert (|set_o.unc_set || |set_o.cor_set);
      if (f_served && f_k == 3'd0 && set_o.log_we) assert (set_o.log == f_tlp.hdr && set_o.log_dw == 5'(f_tlp.hdr_dw));
      // no message is lost: each error that asks for one has an offer that starts after it. None is offered without such an
      // error since the last offer of its kind; waiting ones of the same kind are one (§6.2.3.2)
      assert (mp_q == ((f_since & ~f_start) | f_newq));
      assert ((f_start & ~f_since) == '0);
      assert ((msg_valid_o == $onehot(f_code)) && f_code == cur_q);
      if (f_wait) assert (msg_valid_o);
      // the First Error Pointer never moves while the error it names is still set
      if (set_o.fep_we) assert (!regs_i.unc_status[regs_i.fep]);
      // masked errors send nothing (§6.2.3.2.2)
      if (send_f || send_nf) assert (|(set_o.unc_set & ~regs_i.unc_mask));
      if (send_cor) assert (|(set_o.cor_set & ~regs_i.cor_mask));
    end
  end

  logic f_two;                           // two errors in the same clock
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_two <= 1'b0;
    else if (rx_err_i && dl_proto_i) f_two <= 1'b1;
  end
  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_two && f_code[2] && msg_ready_i && f_k == 3'd5);
      cover (f_code[0] && msg_ready_i && mp_q == 3'b111);
      cover (set_o.log_we && f_served && f_k == 3'd0);
    end
  end

  // Which message (err_arch.md §4, §6.2.3.2, §6.2.5), written apart from the logic above, for the error that is served
  logic [4:0] f_bit;
  logic f_cor, f_adv, f_fat, f_ur;
  logic [2:0] f_msg;
  always_comb begin
    case (f_k)
      3'd0:    f_bit = f_tlp.err_bit;
      3'd1:    f_bit = 5'd4;
      3'd2:    f_bit = 5'd17;
      3'd3:    f_bit = 5'd13;
      3'd4:    f_bit = 5'd14;
      3'd5:    f_bit = 5'd0;
      3'd6:    f_bit = 5'd8;
      default: f_bit = 5'd12;
    endcase
    f_cor = f_k >= 3'd5;
    f_fat = !f_cor && regs_i.unc_sever[f_bit];
    f_adv = f_k == 3'd0 && f_tlp.advisory && !f_fat;
    f_ur  = !f_cor && f_bit == 5'd20;                                          // Unsupported Request
    f_msg = '0;
    if (f_cor) f_msg[2] = !regs_i.cor_mask[f_bit] && regs_i.cere;
    else if (f_adv) f_msg[2] = !regs_i.cor_mask[13] && regs_i.cere && (!f_ur || regs_i.urre);
    else if (!regs_i.unc_mask[f_bit] && (!f_ur || regs_i.urre || regs_i.serr)) begin
      f_msg[0] = f_fat && (regs_i.fere || regs_i.serr);
      f_msg[1] = !f_fat && (regs_i.nere || regs_i.serr);
    end
    if (rst_n && f_past && f_served) begin
      assert (f_new == f_msg);
      assert (set_o.det_cor == (f_cor || f_adv) && set_o.det_fatal == f_fat && set_o.det_ur == f_ur);
      assert (set_o.det_nonfatal == !(f_cor || f_adv || f_fat));
      if (f_k != 3'd0) assert (set_o.log == '0 && set_o.log_dw == '0);
      // the header is recorded for the first unmasked uncorrectable error (§6.2.4.2)
      assert (set_o.log_we == (!f_cor && !(f_adv && regs_i.cor_mask[13]) && !regs_i.unc_mask[f_bit]
                               && !regs_i.unc_status[regs_i.fep]));
      if (set_o.log_we) assert (set_o.fep == f_bit);
    end
    if (rst_n && f_past)
      assert (set_o.sig_serr == (msg_valid_o && msg_ready_i && msg_code_o != MSG_ERR_COR && regs_i.serr));
  end
`endif

endmodule
