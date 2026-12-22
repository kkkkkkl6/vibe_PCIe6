// Interrupts of the application: INTx messages, MSI or MSI-X, whichever software has enabled (§6.1).
//   * irq_i: one level per interrupt source, high as long as the source needs service
//   * INTx: the virtual wire INTA follows the OR of all sources (§2.2.8.1)
//   * MSI / MSI-X: every time a source becomes active, its vector gets an event. An event is a message to send; while
//     the vector is masked it is held as the Pending bit, and it is dropped if all sources of the vector become
//     inactive before it is unmasked (§6.1.4.5). With fewer MSI vectors than sources, sources share vectors (modulo).
//   * The MSI-X Table and Pending Bit Array are here, in a memory BAR of their own (Table at 000h, PBA at 800h).
module p6_intr
  import p6_tl_pkg::*;
  import p6_fields_pkg::*;
  import p6_intr_pkg::*;
#(
    parameter int unsigned NV = 16   // sources = MSI vectors asked for = MSI-X Table entries; 1, 2, 4, 8, 16 or 32
) (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [NV-1:0] irq_i,
    input  logic          core_irq_i,     // a source inside the core (Flit Error Counter): vector 0
    input  intr_regs_t    regs_i,
    output logic [31:0]   msi_pend_o,     // Pending Bits register of MSI
    // accesses to the MSI-X BAR: 1 or 2 DW, one at a time; answered in the same clock
    input  logic          reg_valid_i,
    input  logic          reg_wr_i,
    input  logic [11:0]   reg_addr_i,
    input  logic [1:0]    reg_dw_i,       // DW valid
    input  logic [7:0]    reg_be_i,
    input  logic [63:0]   reg_wdata_i,
    output logic [63:0]   reg_rdata_o,
    // TLP to send
    output logic          tx_valid_o,
    input  logic          tx_ready_i,
    output tl_hdr_t       tx_hdr_o,
    output logic [31:0]   tx_data_o
);

  localparam int unsigned VW = (NV > 1) ? $clog2(NV) : 1;
  localparam logic [7:0] ASSERT_INTA = 8'h20, DEASSERT_INTA = 8'h24;  // Table 2-21

  // =================================================================== MSI-X Table and PBA
  logic [NV-1:0][3:0][31:0] tab_q;   // Address, Upper Address, Data, Vector Control
  logic [NV-1:0] pend_q;
  logic [NV-1:0] xmask;

  always_comb for (int v = 0; v < int'(NV); v++) xmask[v] = tab_q[v][3][0];

  logic [1:0][9:0] ra;               // DW address of each DW of the access
  always_comb begin
    ra[0] = reg_addr_i[11:2];
    ra[1] = reg_addr_i[11:2] + 10'd1;
    reg_rdata_o = '0;
    for (int d = 0; d < 2; d++) begin
      if (32'(ra[d]) < 4 * NV) reg_rdata_o[32*d+:32] = tab_q[ra[d][2+:VW]][ra[d][1:0]];
      if (ra[d] == 10'h200) reg_rdata_o[32*d+:32] = regs_i.msix_en ? 32'(pend_q) : '0;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int v = 0; v < int'(NV); v++) tab_q[v] <= {32'd1, 96'd0};   // masked (Table 7-55)
    end else if (reg_valid_i && reg_wr_i) begin
      for (int d = 0; d < 2; d++)
        if (reg_dw_i[d] && 32'(ra[d]) < 4 * NV)
          for (int b = 0; b < 4; b++)
            if (reg_be_i[4*d+b]) begin
              case (ra[d][1:0])
                2'd3:    if (b == 0) tab_q[ra[d][2+:VW]][3][0] <= reg_wdata_i[32*d];  // the other bits read 0
                2'd0:    tab_q[ra[d][2+:VW]][0][8*b+:8] <= reg_wdata_i[32*d+8*b+:8] & (b == 0 ? 8'hFC : 8'hFF);
                default: tab_q[ra[d][2+:VW]][ra[d][1:0]][8*b+:8] <= reg_wdata_i[32*d+8*b+:8];
              endcase
            end
    end
  end

  // =================================================================== events and Pending bits
  logic          on;                 // MSI or MSI-X
  logic [NV-1:0] irq_q, rise, ev, lvl, masked, ready, pick;
  logic          core_q;
  logic [4:0]    vmask;              // vector = source & vmask
  assign on = regs_i.msi_en || regs_i.msix_en;
  assign rise = irq_i & ~irq_q;

  always_comb begin
    vmask = regs_i.msix_en ? 5'h1F : 5'((6'd1 << regs_i.msi_mme) - 6'd1);
    if (regs_i.msi_mme > 3'd5) vmask = 5'h1F;                       // Reserved values
    ev = '0;
    lvl = '0;
    for (int s = 0; s < int'(NV); s++) begin
      ev[VW'(5'(s) & vmask)]  |= rise[s];
      lvl[VW'(5'(s) & vmask)] |= irq_i[s];
    end
    ev[0] |= core_irq_i && !core_q;       // Interrupt Message Number 0 (PCI Express Capabilities Register)
    lvl[0] |= core_irq_i;
    masked = regs_i.msix_en ? (xmask | {NV{regs_i.msix_fmask}}) : regs_i.msi_mask[NV-1:0];
    ready = pend_q & ~masked & {NV{on && regs_i.bme}};
    pick = ready & (~ready + 1'b1);
  end

  // The message is chosen in the clock in which it is taken. If software masks its vector first, it is not sent: the
  // completion of that write goes into the transmit queue later, so no message can follow it (§6.1.4.5, §2.4.1)
  logic          wire_q, want_wire, send_msi, send_intx;
  logic [VW-1:0] pv;
  assign want_wire = (|irq_i || core_irq_i) && !regs_i.intx_dis && !on;
  assign send_msi = |pick && tx_ready_i;
  assign send_intx = !(|pick) && want_wire != wire_q && tx_ready_i;
  always_comb begin
    pv = '0;
    for (int v = 0; v < int'(NV); v++) if (pick[v]) pv = VW'(v);
    tx_hdr_o = '0;
    if (|pick) begin
      tx_hdr_o.kind = K_MWR;
      tx_hdr_o.len = 10'd1;
      tx_hdr_o.first_be = 4'hF;
      tx_hdr_o.addr = regs_i.msix_en ? {tab_q[pv][1], tab_q[pv][0]} : regs_i.msi_addr;
      tx_data_o = regs_i.msix_en ? tab_q[pv][2] :
                  {16'd0, regs_i.msi_data[15:5], (regs_i.msi_data[4:0] & ~vmask) | (5'(pv) & vmask)};
    end else begin
      tx_hdr_o.kind = K_MSG;
      tx_hdr_o.tlp_type = TLP_MSG_LOCAL;
      tx_hdr_o.tag = 14'(want_wire ? ASSERT_INTA : DEASSERT_INTA);
      tx_data_o = '0;
    end
  end
  assign tx_valid_o = |pick || want_wire != wire_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      irq_q  <= '0;
      core_q <= 1'b0;
      pend_q <= '0;
      wire_q <= 1'b0;
    end else begin
      // while neither is enabled, a source counts as inactive: it gives an event when software enables MSI or MSI-X
      irq_q <= on ? irq_i : '0;
      core_q <= on && core_irq_i;
      for (int v = 0; v < int'(NV); v++) begin
        if (!on) pend_q[v] <= 1'b0;
        else if (ev[v]) pend_q[v] <= 1'b1;
        else if (send_msi && pick[v]) pend_q[v] <= 1'b0;
        else if (masked[v] && !lvl[v]) pend_q[v] <= 1'b0;
      end
      if (send_intx) wire_q <= want_wire;
    end
  end
  assign msi_pend_o = regs_i.msi_en ? 32'(pend_q) : '0;

  logic unused;
  assign unused = ^{reg_addr_i[1:0], regs_i.msi_mask};

`ifdef P6_CHECKS
  always_ff @(posedge clk) begin
    if (rst_n) begin
      assert ($onehot0(pick) && (pick & masked) == '0);
      if (send_msi) assert (on && regs_i.bme && tx_hdr_o.addr[1:0] == 2'd0);
      if (send_intx && want_wire) assert (!on && !regs_i.intx_dis);
    end
  end
`endif

endmodule
