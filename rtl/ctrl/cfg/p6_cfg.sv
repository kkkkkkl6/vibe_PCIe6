// Configuration space of the Endpoint (Function 0): the generated register block (p6_cfg_regs,
// from defs/regs/p6_cfg.rdl) plus what the generator cannot describe:
//   * BAR size masking: address bits below the BAR size read as 0 (§7.5.1.2.1)
//   * Bus / Device Number capture from Type 0 Configuration Writes (§2.2.6.2)
//   * parameter and link-state values fed into the read-only fields
// One request at a time: req_valid_i is held until ack_o; rdata_o is valid with ack_o.
module p6_cfg #(
    parameter logic [15:0] VENDOR_ID     = 16'h1234,  // replace with the integrator's PCI-SIG Vendor ID
    parameter logic [15:0] DEVICE_ID     = 16'h0006,
    parameter logic [7:0]  REVISION_ID   = 8'h01,
    parameter logic [23:0] CLASS_CODE    = 24'hFF0000,  // device does not fit a defined class
    parameter logic [15:0] SUBSYS_VID    = 16'h1234,
    parameter logic [15:0] SUBSYS_ID     = 16'h0006,
    parameter int unsigned BAR0_BITS     = 20,  // BAR0/1: 64-bit prefetchable, 2^BAR0_BITS bytes (12..31)
    parameter int unsigned BAR2_BITS     = 12,  // BAR2: 32-bit, 2^BAR2_BITS bytes (12..31)
    parameter logic [2:0]  MPS_SUPPORTED = 3'd2,  // 512 bytes
    parameter int unsigned MAX_WIDTH     = 16
) (
    input  logic        clk,
    input  logic        rst_n,
    // request (from the TL receive path)
    input  logic        req_valid_i,
    input  logic        req_wr_i,
    input  logic [9:0]  req_reg_i,       // Register Number (DW index)
    input  logic [3:0]  req_be_i,
    input  logic [31:0] req_wdata_i,     // byte 0 = config byte at 4*reg in [7:0]
    input  logic [15:0] req_dest_i,      // Destination BDF of the request (for the capture)
    output logic        ack_o,
    output logic [31:0] rdata_o,
    // link state for the status fields
    input  logic [3:0]  link_speed_i,    // Current Link Speed encoding (1 = 2.5 GT/s)
    input  logic [5:0]  link_width_i,
    input  logic        flit_mode_i,
    input  logic        tx_pending_i,    // Transactions Pending
    input  logic        ur_det_i,        // pulse: Unsupported Request detected
    // control outputs
    output logic [15:0] own_id_o,        // Bus / Device / Function
    output logic        mse_o,
    output logic        bme_o,
    output logic [2:0]  mps_o,           // Max_Payload_Size encoding
    output logic [2:0]  mrrs_o,
    output logic [63:0] bar0_base_o,
    output logic [31:0] bar2_base_o,
    output logic        ext_tag_en_o,
    output logic        tag10_en_o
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

  // the generated block (passthrough interface) acknowledges in the cycle of the request
  assign ack_o = rd_ack || wr_ack;
  always_comb begin
    rdata_o = rd_data;
    if (req_reg_i == 10'h004) rdata_o = rd_data & (MASK0 | 32'hF);  // BAR0
    if (req_reg_i == 10'h006) rdata_o = rd_data & (MASK2 | 32'hF);  // BAR2
  end

  // ---- Bus / Device Number capture (every Type 0 Configuration Write completed by Function 0)
  logic [7:0] bus_q;
  logic [4:0] dev_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bus_q <= '0;
      dev_q <= '0;
    end else if (issue && req_wr_i) begin
      bus_q <= req_dest_i[15:8];
      dev_q <= req_dest_i[7:3];
    end
  end

  // ---- hardware inputs
  always_comb begin
    hwif_in = '{default: '0};
    hwif_in.id.vendor_id.next = VENDOR_ID;
    hwif_in.id.device_id.next = DEVICE_ID;
    hwif_in.class_rev.revision_id.next = REVISION_ID;
    hwif_in.class_rev.class_code.next = CLASS_CODE;
    hwif_in.subsys.subsys_vendor_id.next = SUBSYS_VID;
    hwif_in.subsys.subsys_id.next = SUBSYS_ID;
    hwif_in.devcap.mps_supported.next = MPS_SUPPORTED;
    hwif_in.devctl.ur_det.hwset = ur_det_i;
    hwif_in.devctl.transactions_pending.next = tx_pending_i;
    hwif_in.linkcap.max_link_speed.next = 4'd1;          // 2.5 GT/s until 64 GT/s works (M8)
    hwif_in.linkcap.max_link_width.next = 6'(MAX_WIDTH);
    hwif_in.linkctl.current_link_speed.next = link_speed_i;
    hwif_in.linkctl.negotiated_link_width.next = link_width_i;
    hwif_in.linkcap2.supported_speeds.next = 7'b0000001;  // 2.5 GT/s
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
  assign ext_tag_en_o = hwif_out.devctl.ext_tag_en.value;
  assign tag10_en_o   = hwif_out.devctl2.tag10_requester_en.value;

  // unused outputs of the generated block
  logic unused;
  assign unused = ^{rd_err, wr_err, stall_rd, stall_wr, req_dest_i[2:0]};

endmodule
