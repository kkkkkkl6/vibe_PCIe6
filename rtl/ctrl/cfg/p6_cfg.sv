// Configuration space of the Endpoint (Function 0): the generated register block (p6_cfg_regs,
// from defs/regs/p6_cfg.rdl) plus what the generator cannot describe:
//   * BAR size masking: address bits below the BAR size read as 0 (§7.5.1.2.1)
//   * Bus / Device Number capture from Type 0 Configuration Writes (§2.2.6.2)
//   * parameter and link-state values fed into the read-only fields
// One request at a time: req_valid_i is held until ack_o; rdata_o is valid with ack_o.
module p6_cfg
  import p6_err_pkg::*;
  import p6_intr_pkg::*;
  import p6_link_regs_pkg::*;
#(
    parameter logic [15:0] VENDOR_ID     = 16'h1234,  // replace with the integrator's PCI-SIG Vendor ID
    parameter logic [15:0] DEVICE_ID     = 16'h0006,
    parameter logic [7:0]  REVISION_ID   = 8'h01,
    parameter logic [23:0] CLASS_CODE    = 24'hFF0000,  // device does not fit a defined class
    parameter logic [15:0] SUBSYS_VID    = 16'h1234,
    parameter logic [15:0] SUBSYS_ID     = 16'h0006,
    parameter int unsigned BAR0_BITS     = 20,  // BAR0/1: 64-bit prefetchable, 2^BAR0_BITS bytes (12..31)
    parameter int unsigned BAR2_BITS     = 12,  // BAR2: 32-bit, 2^BAR2_BITS bytes (12..31)
    parameter logic [2:0]  MPS_SUPPORTED = 3'd2,  // 512 bytes
    parameter int unsigned MAX_WIDTH     = 16,
    parameter int unsigned NUM_IRQ       = 16,  // MSI vectors asked for and MSI-X Table entries (power of 2, <= 32)
    parameter logic [1:0]  EQ_CTRL       = 2'b01  // 10b: No Equalization Needed is supported (p6_mac)
) (
    input  logic        clk,
    input  logic        rst_n,           // power-on, Hot Reset and DL_Down
    input  logic        por_n,           // power-on only: sticky registers (§7.4)
    // request (from the TL receive path)
    input  logic        req_valid_i,
    input  logic        req_wr_i,
    input  logic [9:0]  req_reg_i,       // Register Number (DW index)
    input  logic [3:0]  req_be_i,
    input  logic [31:0] req_wdata_i,     // byte 0 = config byte at 4*reg in [7:0]
    input  logic [15:0] req_dest_i,      // Destination BDF of the request (for the capture)
    input  logic [8:0]  req_seg_i,       // {DSV, Destination Segment} of the request (for the capture)
    output logic        ack_o,
    output logic [31:0] rdata_o,
    // link state for the status fields
    input  logic [3:0]  link_speed_i,    // Current Link Speed: 1, 5, 6 = 2.5, 32, 64 GT/s
    input  logic [5:0]  link_width_i,
    input  logic        flit_mode_i,
    input  logic        dl_up_i,
    input  link_sts_t   link_sts_i,      // equalization results
    input  logic [1:0]  eq_request_i,    // Link Equalization Request: {64, 32} GT/s
    input  flitlog_sts_t flog_i,         // Flit Logging (p6_flit_log)
    output flitlog_ctl_t flog_o,
    output logic        eq_byp_dis_o,    // Equalization Bypass / No Equalization Needed Disable
    output logic        eq_noeq_dis_o,
    input  logic        tx_pending_i,    // Transactions Pending
    output logic        ext_synch_o,     // Extended Synch
    output logic        l0p_en_o,        // L0p Enable
    output logic        width_dis_o,     // Hardware Autonomous Width Disable
    output logic        l0p_req_o,       // pulse: Target Link Width was written
    output logic [2:0]  l0p_wl_o,        // ... its value (0-4: x1-x16)
    input  logic        remote_l0p_i,
    input  logic        pme_set_i,       // a wake-up event: sets PME_Status
    output logic        pme_sts_o,
    output logic        pme_en_o,
    output logic        d3_o,            // PowerState = D3Hot
    output logic        aspm_l1_o,       // ASPM Control: L1 enabled
    // errors (p6_err, p6_tl_rx)
    output err_regs_t   err_regs_o,
    input  err_set_t    err_set_i,
    input  logic        poison_rx_i,     // pulse: poisoned TLP received
    input  logic        poison_cpl_i,    // pulse: poisoned completion received
    input  logic        cpl_ur_i,        // pulse: completion with UR status received
    input  logic        cpl_ca_i,        // pulse: completion with CA status received
    input  logic        spl_valid_i,     // Set_Slot_Power_Limit Message (§2.2.8.5): {scale, value}
    input  logic [9:0]  spl_i,
    // control outputs
    output logic [15:0] own_id_o,        // Bus / Device / Function
    output logic [8:0]  own_seg_o,       // Segment (00h until captured)
    output logic        mse_o,
    output logic        bme_o,
    output logic [2:0]  mps_o,           // Max_Payload_Size encoding
    output logic [2:0]  mrrs_o,
    output logic [63:0] bar0_base_o,
    output logic [31:0] bar2_base_o,
    output logic [31:0] bar4_base_o,
    // interrupts (p6_intr)
    output intr_regs_t  intr_regs_o,
    input  logic [31:0] msi_pend_i,
    input  logic        intx_status_i,   // Interrupt Status: a source needs service
    output logic        cto_dis_o,       // Completion Timeout Disable
    // what the application may use in its requests
    output logic        ext_tag_en_o,    // 8-bit Tags (else 5 bits)
    output logic        tag10_en_o,      // 10-bit Tags
    output logic        tag14_en_o,      // 14-bit Tags
    output logic        ro_en_o,         // Relaxed Ordering
    output logic        ns_en_o,         // No Snoop
    output logic        rcb128_o         // Read Completion Boundary of the Root Port: 128 bytes (else 64)
);

  import p6_cfg_regs_pkg::*;

  p6_cfg_regs__in_t  hwif_in;
  // not every register output is used by the core yet (power state, link control, ...)
  /* verilator lint_off UNUSEDSIGNAL */
  p6_cfg_regs__out_t hwif_out;
  /* verilator lint_on UNUSEDSIGNAL */

  logic        busy_q;
  logic        rd_ack, wr_ack, rd_err, wr_err, stall_rd, stall_wr;
  logic [31:0] rd_data, biten;

  // one access per request: issue in the first cycle, then wait for the acknowledge
  logic issue;
  assign issue = req_valid_i && !busy_q;
  always_comb begin
    for (int i = 0; i < 4; i++) biten[8*i+:8] = {8{req_be_i[i]}};
    // PMCSR (44h): a write of an unsupported power state (D1 = 01b, D2 = 10b) is discarded and the
    // state does not change (§7.5.2.2)
    if (req_reg_i == 10'h011 && (req_wdata_i[1:0] == 2'b01 || req_wdata_i[1:0] == 2'b10)) biten[1:0] = 2'b00;
  end

  p6_cfg_regs u_regs (
      .clk                 (clk),
      .arst_n              (rst_n),
      .s_cpuif_req         (issue),
      .s_cpuif_req_is_wr   (req_wr_i),
      .s_cpuif_addr        ({req_reg_i, 2'b00}),
      .s_cpuif_wr_data     (req_wdata_i),
      .s_cpuif_wr_biten    (biten),
      .s_cpuif_req_stall_wr(stall_wr),
      .s_cpuif_req_stall_rd(stall_rd),
      .s_cpuif_rd_ack      (rd_ack),
      .s_cpuif_rd_err      (rd_err),
      .s_cpuif_rd_data     (rd_data),
      .s_cpuif_wr_ack      (wr_ack),
      .s_cpuif_wr_err      (wr_err),
      .hwif_in             (hwif_in),
      .hwif_out            (hwif_out)
  );

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) busy_q <= 1'b0;
    else if (ack_o) busy_q <= 1'b0;
    else if (issue) busy_q <= 1'b1;
  end

  // ---- BAR size masks
  localparam logic [31:0] MASK0 = 32'hFFFF_FFFF << BAR0_BITS;
  localparam logic [31:0] MASK2 = 32'hFFFF_FFFF << BAR2_BITS;
  localparam logic [31:0] VMASK = 32'((33'd1 << NUM_IRQ) - 33'd1);

  // the generated block (passthrough interface) acknowledges in the cycle of the request
  assign ack_o = rd_ack || wr_ack;
  always_comb begin
    rdata_o = rd_data;
    if (req_reg_i == 10'h004) rdata_o = rd_data & (MASK0 | 32'hF);  // BAR0
    if (req_reg_i == 10'h006) rdata_o = rd_data & (MASK2 | 32'hF);  // BAR2
    if (req_reg_i == 10'h028) rdata_o = rd_data & VMASK;            // MSI Mask Bits of missing vectors
    if (req_reg_i == 10'h066 && EQ_CTRL != 2'b10) rdata_o = rd_data & ~32'h2;     // No Equalization Needed Disable
    // Margining Lane Control of Lanes that do not exist
    if (req_reg_i >= 10'h08E && req_reg_i < 10'h09E && 32'(req_reg_i - 10'h08E) >= MAX_WIDTH) rdata_o = '0;
  end

  // ---- Bus / Device Number capture (every Type 0 Configuration Write completed by Function 0)
  logic [7:0] bus_q;
  logic [4:0] dev_q;
  logic       dsv_q;
  logic [7:0] seg_q;
  logic [2:0] iw_q;             // Initial Link Width
  logic       iw_v_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bus_q <= '0;
      dev_q <= '0;
      dsv_q <= 1'b0;
      seg_q <= '0;
      iw_q   <= '0;
      iw_v_q <= 1'b0;
    end else begin
      if (issue && req_wr_i) begin
        bus_q <= req_dest_i[15:8];
        dev_q <= req_dest_i[7:3];
        // Segment: with every Configuration Write; Segment Captured follows its DSV bit (Table 7-110)
        dsv_q <= req_seg_i[8];
        seg_q <= req_seg_i[8] ? req_seg_i[7:0] : '0;
      end
      if (dl_up_i && !iw_v_q) begin
        iw_v_q <= 1'b1;
        case (link_width_i)
          6'd2:    iw_q <= 3'd1;
          6'd4:    iw_q <= 3'd2;
          6'd8:    iw_q <= 3'd3;
          6'd16:   iw_q <= 3'd4;
          default: iw_q <= 3'd0;
        endcase
      end
    end
  end

  // ---- hardware inputs
  always_comb begin
    hwif_in = '{default: '0};
    hwif_in.por_n = por_n;
    hwif_in.id.vendor_id.next = VENDOR_ID;
    hwif_in.id.device_id.next = DEVICE_ID;
    hwif_in.class_rev.revision_id.next = REVISION_ID;
    hwif_in.class_rev.class_code.next = CLASS_CODE;
    hwif_in.subsys.subsys_vendor_id.next = SUBSYS_VID;
    hwif_in.subsys.subsys_id.next = SUBSYS_ID;
    hwif_in.devcap.mps_supported.next = MPS_SUPPORTED;
    hwif_in.devcap.slot_power_value.we = spl_valid_i;
    hwif_in.devcap.slot_power_value.next = spl_i[7:0];
    hwif_in.devcap.slot_power_scale.we = spl_valid_i;
    hwif_in.devcap.slot_power_scale.next = spl_i[9:8];
    hwif_in.cmd_sts.intx_status.next = intx_status_i;
    hwif_in.msi_cap.mm_capable.next = 3'($clog2(NUM_IRQ));
    hwif_in.msi_pend.pend.next = msi_pend_i;
    hwif_in.msix_cap.table_size.next = 11'(NUM_IRQ - 1);
    // 32.0 and 64.0 GT/s, Flit Logging, Device 3
    hwif_in.pl32_cap.noeq_supported.next = EQ_CTRL == 2'b10;
    hwif_in.pl32_sts.complete.next = link_sts_i.eq[0].complete;
    hwif_in.pl32_sts.ph1.next = link_sts_i.eq[0].ph1;
    hwif_in.pl32_sts.ph2.next = link_sts_i.eq[0].ph2;
    hwif_in.pl32_sts.ph3.next = link_sts_i.eq[0].ph3;
    hwif_in.pl32_sts.eq_request.hwset = eq_request_i[0];
    {hwif_in.linkctl2.two_retimers.next, hwif_in.linkctl2.retimer.next} = link_sts_i.retimer;
    hwif_in.pl32_sts.enh_ctrl.next = link_sts_i.enh_ctrl;
    hwif_in.pl32_sts.precode_on.next = link_sts_i.eq[0].precode_on;
    hwif_in.pl32_sts.precode_req.next = link_sts_i.eq[0].precode_req;
    hwif_in.pl32_sts.noeq_received.next = link_sts_i.enh_ctrl == 2'b10;
    hwif_in.pl64_sts.complete.next = link_sts_i.eq[1].complete;
    hwif_in.pl64_sts.ph1.next = link_sts_i.eq[1].ph1;
    hwif_in.pl64_sts.ph2.next = link_sts_i.eq[1].ph2;
    hwif_in.pl64_sts.ph3.next = link_sts_i.eq[1].ph3;
    hwif_in.pl64_sts.eq_request.hwset = eq_request_i[1];
    hwif_in.pl64_sts.precode_on.next = link_sts_i.eq[1].precode_on;
    hwif_in.pl64_sts.precode_req.next = link_sts_i.eq[1].precode_req;
    hwif_in.pl64_sts.noeq_received.next = link_sts_i.enh_ctrl == 2'b10;
    // one byte per Lane: [7:4] Upstream Port preset as received, [3:0] Reserved for an Upstream Port
    for (int d = 0; d < 4; d++) begin
      hwif_in.pl32_eq[d].lanes.next = '0;
      hwif_in.pl64_eq[d].lanes.next = '0;
      for (int l = 0; l < 4; l++) begin
        if (4 * d + l < int'(MAX_WIDTH)) begin
          hwif_in.pl32_eq[d].lanes.next[8*l+4+:4] = link_sts_i.eq[0].preset[4*d+l];
          hwif_in.pl64_eq[d].lanes.next[8*l+4+:4] = link_sts_i.eq[1].preset[4*d+l];
        end
      end
    end
    hwif_in.fl_log1.log.next = flog_i.log1;
    hwif_in.fl_log2.log.next = flog_i.log2;
    hwif_in.fl_cnt.width.next = flog_i.cnt_width;
    hwif_in.fl_cnt.int_gen.next = flog_i.cnt_int;
    hwif_in.fl_cnt.count.next = flog_i.cnt;
    hwif_in.fl_flits.flits.next = flog_i.flits;
    hwif_in.fl_invalid.invalid.next = flog_i.invalid;
    for (int d = 0; d < 8; d++) hwif_in.fl_lane[d].lanes.next = {flog_i.lane[2*d+1], flog_i.lane[2*d]};
    hwif_in.dev3_sts.initial_width.next = iw_q;
    hwif_in.dev3_sts.segment_captured.next = dsv_q;
    hwif_in.dev3_sts.remote_l0p.next = remote_l0p_i;
    // Device Status and Status (§7.5.3.5, §7.5.1.1.4)
    hwif_in.devctl.cor_err_det.hwset = err_set_i.det_cor;
    hwif_in.devctl.nonfatal_err_det.hwset = err_set_i.det_nonfatal;
    hwif_in.devctl.fatal_err_det.hwset = err_set_i.det_fatal;
    hwif_in.devctl.ur_det.hwset = err_set_i.det_ur;
    hwif_in.cmd_sts.sig_system_err.hwset = err_set_i.sig_serr;
    hwif_in.cmd_sts.detected_parity_err.hwset = poison_rx_i;
    hwif_in.cmd_sts.master_data_parity_err.hwset = poison_cpl_i && hwif_out.cmd_sts.parity_err_resp.value;
    hwif_in.cmd_sts.rcv_master_abort.hwset = cpl_ur_i;
    hwif_in.cmd_sts.rcv_target_abort.hwset = cpl_ca_i;
    // AER (§7.8.4)
    hwif_in.aer_unc_status.dl_protocol.hwset = err_set_i.unc_set[4];
    hwif_in.aer_unc_status.poisoned.hwset = err_set_i.unc_set[12];
    hwif_in.aer_unc_status.fc_protocol.hwset = err_set_i.unc_set[13];
    hwif_in.aer_unc_status.cpl_timeout.hwset = err_set_i.unc_set[14];
    hwif_in.aer_unc_status.unexpected_cpl.hwset = err_set_i.unc_set[16];
    hwif_in.aer_unc_status.rx_overflow.hwset = err_set_i.unc_set[17];
    hwif_in.aer_unc_status.malformed.hwset = err_set_i.unc_set[18];
    hwif_in.aer_unc_status.unsupported_req.hwset = err_set_i.unc_set[20];
    hwif_in.aer_cor_status.receiver_err.hwset = err_set_i.cor_set[0];
    hwif_in.aer_cor_status.rollover.hwset = err_set_i.cor_set[8];
    hwif_in.aer_cor_status.replay_timeout.hwset = err_set_i.cor_set[12];
    hwif_in.aer_cor_status.advisory.hwset = err_set_i.cor_set[13];
    hwif_in.aer_ctl.first_error_ptr.we = err_set_i.fep_we;
    hwif_in.aer_ctl.first_error_ptr.next = err_set_i.fep;
    hwif_in.aer_ctl.logged_flit_mode.we = err_set_i.log_we;
    hwif_in.aer_ctl.logged_flit_mode.next = flit_mode_i;
    hwif_in.aer_ctl.logged_tlp_size.we = err_set_i.log_we;
    hwif_in.aer_ctl.logged_tlp_size.next = err_set_i.log_dw;
    for (int i = 0; i < 4; i++) begin
      hwif_in.aer_log_lo[i].dw.we = err_set_i.log_we;
      hwif_in.aer_log_lo[i].dw.next = err_set_i.log[i];
    end
    for (int i = 0; i < 10; i++) begin
      hwif_in.aer_log_hi[i].dw.we = err_set_i.log_we;
      hwif_in.aer_log_hi[i].dw.next = err_set_i.log[4+i];
    end
    hwif_in.pmcsr.pme_status.hwset = pme_set_i;
    hwif_in.devctl.transactions_pending.next = tx_pending_i;
    hwif_in.linkcap.max_link_speed.next = 4'd6;          // 64.0 GT/s
    hwif_in.linkcap.max_link_width.next = 6'(MAX_WIDTH);
    hwif_in.linkctl.current_link_speed.next = link_speed_i;
    hwif_in.linkctl.negotiated_link_width.next = link_width_i;
    hwif_in.linkcap2.supported_speeds.next = 7'b0110001;  // 2.5, 32.0, 64.0 GT/s
    hwif_in.linkctl2.flit_mode_status.next = flit_mode_i;
  end

  // ---- outputs
  assign own_id_o     = {bus_q, dev_q, 3'd0};
  assign mse_o        = hwif_out.cmd_sts.mem_space.value;
  assign bme_o        = hwif_out.cmd_sts.bus_master.value;
  assign mps_o        = hwif_out.devctl.max_payload_size.value;
  assign mrrs_o       = hwif_out.devctl.max_read_req_size.value;
  assign bar0_base_o  = {hwif_out.bar1.base.value, hwif_out.bar0.base.value, 4'd0} & {32'hFFFF_FFFF, MASK0};
  assign bar2_base_o  = {hwif_out.bar2.base.value, 4'd0} & MASK2;
  assign own_seg_o    = {dsv_q, seg_q};
  assign eq_byp_dis_o  = hwif_out.pl32_ctl.bypass_disable.value;
  assign eq_noeq_dis_o = hwif_out.pl32_ctl.noeq_disable.value;
  // Flit Logging: write-1 bits whose state is in p6_flit_log
  always_comb begin
    flog_o.cnt_en = hwif_out.fl_cnt.cnt_en.value;
    flog_o.cnt_events = hwif_out.fl_cnt.events.value;
    flog_o.cnt_trigger = hwif_out.fl_cnt.trigger.value;
    flog_o.fber_en = hwif_out.fl_fber.fber_en.value;
    flog_o.fber_gran = hwif_out.fl_fber.granularity.value;
    flog_o.log_pop = issue && req_wr_i && req_reg_i == 10'h079 && req_be_i[0] && req_wdata_i[0];
    flog_o.int_clr = issue && req_wr_i && req_reg_i == 10'h07B && req_be_i[2] && req_wdata_i[19];
    flog_o.fber_clr = issue && req_wr_i && req_reg_i == 10'h07C && req_be_i[0] && req_wdata_i[1];
  end
  assign bar4_base_o  = {hwif_out.bar4.base.value, 12'd0};
  always_comb begin
    intr_regs_o.intx_dis = hwif_out.cmd_sts.intx_disable.value;
    intr_regs_o.bme = bme_o;
    intr_regs_o.msi_en = hwif_out.msi_cap.msi_en.value;
    intr_regs_o.msi_mme = hwif_out.msi_cap.mm_enable.value;
    intr_regs_o.msi_addr = {hwif_out.msi_addr_hi.addr.value, hwif_out.msi_addr.addr.value, 2'b00};
    intr_regs_o.msi_data = hwif_out.msi_data.data.value;
    intr_regs_o.msi_mask = hwif_out.msi_mask.mask.value & VMASK;
    intr_regs_o.msix_en = hwif_out.msix_cap.msix_en.value;
    intr_regs_o.msix_fmask = hwif_out.msix_cap.func_mask.value;
  end
  assign d3_o         = hwif_out.pmcsr.power_state.value == 2'd3;
  assign pme_en_o     = hwif_out.pmcsr.pme_en.value;
  assign pme_sts_o    = hwif_out.pmcsr.pme_status.value;
  assign aspm_l1_o    = hwif_out.linkctl.aspm_control.value[1];
  assign l0p_en_o     = hwif_out.dev3_ctl.l0p_en.value;
  assign width_dis_o  = hwif_out.linkctl.hw_auto_width_dis.value;
  assign l0p_req_o    = issue && req_wr_i && req_reg_i == 10'h08A && req_be_i[0] && req_wdata_i[6:4] <= 3'd4;
  assign l0p_wl_o     = req_wdata_i[6:4];
  assign ext_synch_o  = hwif_out.linkctl.extended_synch.value;
  assign cto_dis_o    = hwif_out.devctl2.cpl_timeout_dis.value;
  assign ext_tag_en_o = hwif_out.devctl.ext_tag_en.value;
  assign tag10_en_o   = hwif_out.devctl2.tag10_requester_en.value;
  assign tag14_en_o   = hwif_out.dev3_ctl.tag14_requester_en.value;
  assign ro_en_o      = hwif_out.devctl.relaxed_ordering_en.value;
  assign ns_en_o      = hwif_out.devctl.no_snoop_en.value;
  assign rcb128_o     = hwif_out.linkctl.rcb.value;
  always_comb begin
    err_regs_o = '0;
    err_regs_o.unc_status[4] = hwif_out.aer_unc_status.dl_protocol.value;
    err_regs_o.unc_mask[4] = hwif_out.aer_unc_mask.dl_protocol.value;
    err_regs_o.unc_sever[4] = hwif_out.aer_unc_sever.dl_protocol.value;
    err_regs_o.unc_status[12] = hwif_out.aer_unc_status.poisoned.value;
    err_regs_o.unc_mask[12] = hwif_out.aer_unc_mask.poisoned.value;
    err_regs_o.unc_sever[12] = hwif_out.aer_unc_sever.poisoned.value;
    err_regs_o.unc_status[13] = hwif_out.aer_unc_status.fc_protocol.value;
    err_regs_o.unc_mask[13] = hwif_out.aer_unc_mask.fc_protocol.value;
    err_regs_o.unc_sever[13] = hwif_out.aer_unc_sever.fc_protocol.value;
    err_regs_o.unc_status[14] = hwif_out.aer_unc_status.cpl_timeout.value;
    err_regs_o.unc_mask[14] = hwif_out.aer_unc_mask.cpl_timeout.value;
    err_regs_o.unc_sever[14] = hwif_out.aer_unc_sever.cpl_timeout.value;
    err_regs_o.unc_status[16] = hwif_out.aer_unc_status.unexpected_cpl.value;
    err_regs_o.unc_mask[16] = hwif_out.aer_unc_mask.unexpected_cpl.value;
    err_regs_o.unc_sever[16] = hwif_out.aer_unc_sever.unexpected_cpl.value;
    err_regs_o.unc_status[17] = hwif_out.aer_unc_status.rx_overflow.value;
    err_regs_o.unc_mask[17] = hwif_out.aer_unc_mask.rx_overflow.value;
    err_regs_o.unc_sever[17] = hwif_out.aer_unc_sever.rx_overflow.value;
    err_regs_o.unc_status[18] = hwif_out.aer_unc_status.malformed.value;
    err_regs_o.unc_mask[18] = hwif_out.aer_unc_mask.malformed.value;
    err_regs_o.unc_sever[18] = hwif_out.aer_unc_sever.malformed.value;
    err_regs_o.unc_status[20] = hwif_out.aer_unc_status.unsupported_req.value;
    err_regs_o.unc_mask[20] = hwif_out.aer_unc_mask.unsupported_req.value;
    err_regs_o.unc_sever[20] = hwif_out.aer_unc_sever.unsupported_req.value;
    err_regs_o.cor_mask[0] = hwif_out.aer_cor_mask.receiver_err.value;
    err_regs_o.cor_mask[8] = hwif_out.aer_cor_mask.rollover.value;
    err_regs_o.cor_mask[12] = hwif_out.aer_cor_mask.replay_timeout.value;
    err_regs_o.cor_mask[13] = hwif_out.aer_cor_mask.advisory.value;
    err_regs_o.fep = hwif_out.aer_ctl.first_error_ptr.value;
    err_regs_o.cere = hwif_out.devctl.cor_err_en.value;
    err_regs_o.nere = hwif_out.devctl.nonfatal_err_en.value;
    err_regs_o.fere = hwif_out.devctl.fatal_err_en.value;
    err_regs_o.urre = hwif_out.devctl.ur_report_en.value;
    err_regs_o.serr = hwif_out.cmd_sts.serr_en.value;
  end

  // unused outputs of the generated block
  logic unused;
  assign unused = ^{rd_err, wr_err, stall_rd, stall_wr, req_dest_i[2:0], err_set_i};

endmodule
