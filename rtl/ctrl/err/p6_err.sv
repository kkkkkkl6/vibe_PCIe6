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

endmodule
