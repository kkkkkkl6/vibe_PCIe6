// PHY registers of one Lane (defs/regs/phy_csr.rdl) and their way to the receiver clock, to PCLK, and back.
//   Settings and commands go over in one snapshot, status comes back in another (p6_phy_snapshot): always whole sets.
//   A command flips a bit; the receiver side makes a pulse from the change, together with the settings of the same
//   snapshot, and sends the bit back. A command given while the one before is on its way waits for it (several of the
//   same kind then become one). Every write is followed the same way: busy is 1 until the receiver has it.
//   After a reset of the receiver clock domain the first snapshot gives one load pulse, so that the receiver starts with
//   the start values of the registers.
module p6_phy_lane_csr (
    input  logic        clk,                // register clock
    input  logic        rst_n,
    input  logic        req_i,              // one clock per access, answered in the same clock
    input  logic        wr_i,
    input  logic [ 6:0] addr_i,
    input  logic [31:0] wdata_i,
    output logic        ack_o,
    output logic [31:0] rdata_o,

    input  logic                    rx_clk,           // everything below: RX DSP clock
    input  logic                    rx_rst_n,
    output logic        [ 1:0]      det_o,
    output logic                    pam4_o,
    output logic                    run_ffe_o,
    output logic                    run_dfe_o,
    output logic                    run_agc_o,
    output logic                    stable_o,
    output logic        [ 3:0]      mu_o,
    output logic        [ 3:0]      kp_o,
    output logic        [ 3:0]      ki_o,
    output logic signed [ 4:0]      beta_o,
    output logic                    load_o,
    output logic signed [11:0][7:0] taps_o,
    output logic signed [ 5:0]      d1_o,
    output logic        [ 5:0]      vga_o,
    output logic signed [26:0]      freq_o,
    output logic        [ 3:0]      ctle_o,
    output logic        [17:0]      agc_hi_o,
    output logic        [17:0]      agc_lo_o,
    output logic                    eye_start_o,
    output logic        [ 3:0]      eye_len_o,
    output logic        [ 6:0]      eye_off_o,

    input logic                    eye_done_i,
    input logic                    agc_settled_i,
    input logic signed [11:0][7:0] taps_i,
    input logic signed [ 5:0]      d1_i,
    input logic        [ 5:0]      vga_i,
    input logic        [ 5:0]      phase_i,
    input logic        [17:0]      agc_level_i,
    input logic signed [26:0]      integ_i,
    input logic        [ 2:0][9:0] eye_up_i,
    input logic        [ 2:0][9:0] eye_down_i,
    input logic        [33:0]      eye_mse_i,
    input logic [20:0]             eye_near_i,

    input  logic       pclk,                          // everything below: PCLK
    input  logic       prst_n,
    input  logic       cal_go_i,                      // requests, pulses
    input  logic       train_start_i,
    input  logic       eval_start_i,
    input  logic       abort_i,
    input  logic       eval_i,                        // state
    input  logic       invalid_i,
    input  logic       in_progress_i,
    input  logic       restricted_i,
    input  logic       p0_i,
    input  logic       standby_i,
    input  logic       rx_idle_i,
    input  logic [3:0] rate_i,
    input  logic [5:0] far_fs_i,
    input  logic [5:0] far_lf_i,
    output logic       cal_done_o,                    // answers, pulses
    output logic       train_done_o,
    output logic       fom_valid_o,
    output logic [7:0] fom_o
);

  import phy_csr_pkg::*;

  phy_csr__in_t hw_in;
  phy_csr__out_t hw_out;
  logic rd_ack, wr_ack;
  /* verilator lint_off UNUSEDSIGNAL */  // this block never stalls and has no address errors
  logic stall_wr, stall_rd, rd_err, wr_err;
  /* verilator lint_on UNUSEDSIGNAL */

  phy_csr u_regs (
      .clk                 (clk),
      .arst_n              (rst_n),
      .s_cpuif_req         (req_i),
      .s_cpuif_req_is_wr   (wr_i),
      .s_cpuif_addr        (addr_i),
      .s_cpuif_wr_data     (wdata_i),
      .s_cpuif_wr_biten    (32'hFFFF_FFFF),
      .s_cpuif_req_stall_wr(stall_wr),
      .s_cpuif_req_stall_rd(stall_rd),
      .s_cpuif_rd_ack      (rd_ack),
      .s_cpuif_rd_err      (rd_err),
      .s_cpuif_rd_data     (rdata_o),
      .s_cpuif_wr_ack      (wr_ack),
      .s_cpuif_wr_err      (wr_err),
      .hwif_in             (hw_in),
      .hwif_out            (hw_out)
  );
  assign ack_o = rd_ack || wr_ack;

  // ---------------- commands: [0] load, [1] eye_start, [2] any write ----------------
  logic [2:0] cmd, flip, open, echo;
  logic wr_q;
  assign cmd = {wr_q, hw_out.rx_cmd.eye_start.value, hw_out.rx_cmd.load.value};
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) wr_q <= 1'b0;
    else wr_q <= req_i && wr_i;                    // the fields change in the clock after the write
  end

  p6_phy_cmd #(
      .N(3)
  ) u_rx_cmd (
      .clk   (clk),
      .rst_n (rst_n),
      .cmd_i (cmd),
      .echo_i(echo),
      .flip_o(flip),
      .open_o(open)
  );

  // ---------------- settings to the receiver ----------------
  typedef struct packed {
    logic [2:0]       flip;
    logic [1:0]       det;
    logic             pam4;
    logic             run_ffe;
    logic             run_dfe;
    logic             run_agc;
    logic             stable;
    logic [3:0]       mu;
    logic [3:0]       kp;
    logic [3:0]       ki;
    logic [4:0]       beta;
    logic [11:0][7:0] taps;
    logic [5:0]       d1;
    logic [5:0]       vga;
    logic [26:0]      freq;
    logic [3:0]       ctle;
    logic [17:0]      agc_hi;
    logic [17:0]      agc_lo;
    logic [3:0]       eye_len;
    logic [6:0]       eye_off;
  } set_t;
  set_t set_src, set_rx;

  always_comb begin
    set_src = '0;
    set_src.flip    = flip;
    set_src.det     = hw_out.rx_ctrl.det.value;
    set_src.pam4    = hw_out.rx_ctrl.pam4.value;
    set_src.run_ffe = hw_out.rx_ctrl.run_ffe.value;
    set_src.run_dfe = hw_out.rx_ctrl.run_dfe.value;
    set_src.run_agc = hw_out.rx_ctrl.run_agc.value;
    set_src.stable  = hw_out.rx_ctrl.stable.value;
    set_src.mu      = hw_out.rx_ctrl.mu.value;
    set_src.kp      = hw_out.rx_ctrl.kp.value;
    set_src.ki      = hw_out.rx_ctrl.ki.value;
    set_src.beta    = hw_out.rx_ctrl.beta.value;
    for (int r = 0; r < 3; r++) begin
      set_src.taps[4*r]   = hw_out.rx_taps[r].t0.value;
      set_src.taps[4*r+1] = hw_out.rx_taps[r].t1.value;
      set_src.taps[4*r+2] = hw_out.rx_taps[r].t2.value;
      set_src.taps[4*r+3] = hw_out.rx_taps[r].t3.value;
    end
    set_src.d1      = hw_out.rx_start.d1.value;
    set_src.vga     = hw_out.rx_start.vga.value;
    set_src.freq    = hw_out.rx_freq.integ.value;
    set_src.ctle    = hw_out.rx_start.ctle.value;
    set_src.agc_hi  = hw_out.agc_hi.total.value;
    set_src.agc_lo  = hw_out.agc_lo.total.value;
    set_src.eye_len = hw_out.eye_ctrl.len.value;
    set_src.eye_off = hw_out.eye_ctrl.off.value;
  end

  logic set_new;
  p6_phy_snapshot #(
      .WIDTH($bits(set_t))
  ) u_to_rx (
      .src_clk  (clk),
      .src_rst_n(rst_n),
      .d_i      (set_src),
      .dst_clk  (rx_clk),
      .dst_rst_n(rx_rst_n),
      .q_o      (set_rx),
      .new_o    (set_new)
  );

  logic [2:0] seen_q;
  logic first_q;                                 // no snapshot since the reset
  always_ff @(posedge rx_clk or negedge rx_rst_n) begin
    if (!rx_rst_n) begin
      seen_q  <= '0;
      first_q <= 1'b1;
    end else begin
      if (!first_q || set_new) seen_q <= set_rx.flip;
      if (set_new) first_q <= 1'b0;
    end
  end

  assign load_o      = first_q ? set_new : set_rx.flip[0] != seen_q[0];
  assign eye_start_o = !first_q && set_rx.flip[1] != seen_q[1];
  assign det_o       = set_rx.det;
  assign pam4_o      = set_rx.pam4;
  assign run_ffe_o   = set_rx.run_ffe;
  assign run_dfe_o   = set_rx.run_dfe;
  assign run_agc_o   = set_rx.run_agc;
  assign stable_o    = set_rx.stable;
  assign mu_o        = set_rx.mu;
  assign kp_o        = set_rx.kp;
  assign ki_o        = set_rx.ki;
  assign beta_o      = set_rx.beta;
  assign taps_o      = set_rx.taps;
  assign d1_o        = set_rx.d1;
  assign vga_o       = set_rx.vga;
  assign freq_o      = set_rx.freq;
  assign ctle_o      = set_rx.ctle;
  assign agc_hi_o    = set_rx.agc_hi;
  assign agc_lo_o    = set_rx.agc_lo;
  assign eye_len_o   = set_rx.eye_len;
  assign eye_off_o   = set_rx.eye_off;

  // ---------------- status back ----------------
  typedef struct packed {
    logic [2:0]       echo;
    logic             eye_done;
    logic             agc_settled;
    logic [11:0][7:0] taps;
    logic [5:0]       d1;
    logic [5:0]       vga;
    logic [5:0]       phase;
    logic [17:0]      agc_level;
    logic [26:0]      integ;
    logic [2:0][9:0]  eye_up;
    logic [2:0][9:0]  eye_down;
    logic [33:0]      eye_mse;
    logic [20:0]      eye_near;
  } sts_t;
  sts_t sts_rx, sts;

  assign sts_rx = '{
          echo: seen_q,
          eye_done: eye_done_i,
          agc_settled: agc_settled_i,
          taps: taps_i,
          d1: d1_i,
          vga: vga_i,
          phase: phase_i,
          agc_level: agc_level_i,
          integ: integ_i,
          eye_up: eye_up_i,
          eye_down: eye_down_i,
          eye_mse: eye_mse_i,
          eye_near: eye_near_i
      };

  /* verilator lint_off PINCONNECTEMPTY */
  p6_phy_snapshot #(
      .WIDTH($bits(sts_t))
  ) u_from_rx (
      .src_clk  (rx_clk),
      .src_rst_n(rx_rst_n),
      .d_i      (sts_rx),
      .dst_clk  (clk),
      .dst_rst_n(rst_n),
      .q_o      (sts),
      .new_o    ()
  );
  assign echo = sts.echo;

  // ---------------- PIPE side: answers to PCLK, requests and state back ----------------
  logic [2:0] pflip, popen, pecho;               // {cal_done, train_done, fom}
  p6_phy_cmd #(
      .N(3)
  ) u_pipe_cmd (
      .clk   (clk),
      .rst_n (rst_n),
      .cmd_i ({hw_out.pipe_cmd.cal_done.value, hw_out.pipe_cmd.train_done.value, hw_out.pipe_cmd.fom.value}),
      .echo_i(pecho),
      .flip_o(pflip),
      .open_o(popen)
  );

  logic [14:0] ans_pclk;
  p6_phy_snapshot #(
      .WIDTH(15)
  ) u_to_pclk (
      .src_clk  (clk),
      .src_rst_n(rst_n),
      .d_i      ({pflip, hw_out.pipe_fom.seq.value, hw_out.pipe_fom.value.value}),
      .dst_clk  (pclk),
      .dst_rst_n(prst_n),
      .q_o      (ans_pclk),
      .new_o    ()
  );

  typedef struct packed {
    logic [2:0] echo;
    logic       eval;
    logic       invalid;
    logic       in_progress;
    logic       restricted;
    logic       train;
    logic       cal;
    logic       p0;
    logic       standby;
    logic       rx_idle;
    logic [3:0] rate;
    logic [3:0] seq;
    logic [5:0] fs;
    logic [5:0] lf;
  } ev_t;
  ev_t ev_pclk, ev;

  p6_phy_events u_events (
      .clk          (pclk),
      .rst_n        (prst_n),
      .cal_go_i     (cal_go_i),
      .train_start_i(train_start_i),
      .eval_start_i (eval_start_i),
      .abort_i      (abort_i),
      .flip_i       (ans_pclk[14:12]),
      .fom_i        (ans_pclk[7:0]),
      .fom_seq_i    (ans_pclk[11:8]),
      .echo_o       (ev_pclk.echo),
      .cal_req_o    (ev_pclk.cal),
      .train_req_o  (ev_pclk.train),
      .eval_seq_o   (ev_pclk.seq),
      .cal_done_o   (cal_done_o),
      .train_done_o (train_done_o),
      .fom_valid_o  (fom_valid_o),
      .fom_o        (fom_o)
  );
  assign ev_pclk.eval       = eval_i;
  assign ev_pclk.invalid    = invalid_i;
  assign ev_pclk.in_progress = in_progress_i;
  assign ev_pclk.restricted = restricted_i;
  assign ev_pclk.p0         = p0_i;
  assign ev_pclk.standby    = standby_i;
  assign ev_pclk.rx_idle    = rx_idle_i;
  assign ev_pclk.rate       = rate_i;
  assign ev_pclk.fs         = far_fs_i;
  assign ev_pclk.lf         = far_lf_i;

  p6_phy_snapshot #(
      .WIDTH($bits(ev_t))
  ) u_from_pclk (
      .src_clk  (pclk),
      .src_rst_n(prst_n),
      .d_i      (ev_pclk),
      .dst_clk  (clk),
      .dst_rst_n(rst_n),
      .q_o      (ev),
      .new_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */
  assign pecho = ev.echo;

  always_comb begin
    hw_in.rx_status.busy.next        = |open;
    hw_in.rx_status.eye_done.next    = sts.eye_done && !open[1];
    hw_in.rx_status.agc_settled.next = sts.agc_settled;
    for (int r = 0; r < 3; r++) begin
      hw_in.rx_taps_now[r].t0.next = sts.taps[4*r];
      hw_in.rx_taps_now[r].t1.next = sts.taps[4*r+1];
      hw_in.rx_taps_now[r].t2.next = sts.taps[4*r+2];
      hw_in.rx_taps_now[r].t3.next = sts.taps[4*r+3];
      hw_in.eye[r].up.next         = sts.eye_up[r];
      hw_in.eye[r].down.next       = sts.eye_down[r];
    end
    hw_in.rx_now.d1.next         = sts.d1;
    hw_in.rx_now.vga.next        = sts.vga;
    hw_in.rx_now.phase.next      = sts.phase;
    hw_in.agc_level.total.next   = sts.agc_level;
    hw_in.cdr_freq.integ.next    = sts.integ;
    hw_in.eye_mse_lo.mse.next    = sts.eye_mse[31:0];
    hw_in.eye_mse_hi.mse.next    = sts.eye_mse[33:32];
    hw_in.eye_near.count.next    = sts.eye_near;
    // a request is not shown while its answer is on the way: the firmware never sees it twice
    hw_in.pipe_status.eval.next       = ev.eval && !popen[0];
    hw_in.pipe_status.invalid.next    = ev.invalid;
    hw_in.pipe_status.restricted.next = ev.restricted;
    hw_in.pipe_status.train.next      = ev.train && !popen[1];
    hw_in.pipe_status.cal.next        = ev.cal && !popen[2];
    hw_in.pipe_status.p0.next         = ev.p0;
    hw_in.pipe_status.standby.next    = ev.standby;
    hw_in.pipe_status.rx_idle.next    = ev.rx_idle;
    hw_in.pipe_status.rate.next       = ev.rate;
    hw_in.pipe_status.eval_seq.next   = ev.seq;
    hw_in.pipe_status.busy.next       = |popen;
    hw_in.pipe_status.eq.next         = ev.in_progress;
    hw_in.pipe_far.fs.next            = ev.fs;
    hw_in.pipe_far.lf.next            = ev.lf;
  end

endmodule
