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

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_intr.sby); sources, registers, table writes and the transmitter are free ---
  logic f_past = 1'b0;
  logic f_rst;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_rst  <= rst_n;
  end
  always_comb if (!f_past) assume (!rst_n);
  always_comb assume (regs_i.msi_addr[1:0] == 2'd0);        // read-only 0 in the capability (Table 7-49, p6_cfg)

  // One source and its vector, chosen freely (registers that hold a free start value)
  logic [4:0] f_s;
  always_ff @(posedge clk) f_s <= f_s;
  always_comb assume (32'(f_s) < NV);
  logic [4:0] f_vv;                      // its vector: modulo the number allocated (MSI), or its own (MSI-X)
  logic [VW-1:0] f_v;
  assign f_vv = regs_i.msix_en || regs_i.msi_mme >= 3'd5 ? f_s : f_s & 5'((6'd1 << regs_i.msi_mme) - 6'd1);
  assign f_v = f_vv[VW-1:0];
  logic f_on;
  assign f_on = regs_i.msi_en || regs_i.msix_en;

  // f_ev: the source became active (or was active when MSI or MSI-X was enabled); f_msg: a message for vector f_k goes out
  logic f_was, f_ev;
  assign f_ev = f_on && irq_i[f_s[VW-1:0]] && !f_was;
  logic [VW-1:0] f_k;
  always_ff @(posedge clk) f_k <= f_k;
  always_comb assume (32'(f_k) < NV);
  logic f_msg, f_wire_msg, f_level;
  assign f_msg = tx_valid_o && tx_ready_i && tx_hdr_o.kind == K_MWR;
  assign f_wire_msg = tx_valid_o && tx_ready_i && tx_hdr_o.kind == K_MSG;
  always_comb begin                      // some source of vector f_k is active
    f_level = f_k == '0 && core_irq_i;
    for (int s = 0; s < int'(NV); s++)
      if (irq_i[s] && VW'(5'(s) & (regs_i.msix_en ||
          regs_i.msi_mme >= 3'd5 ? 5'h1F : 5'((6'd1 << regs_i.msi_mme) - 6'd1))) == f_k)
        f_level = 1'b1;
  end

  logic f_evq, f_pend, f_mine, f_mask, f_lvl, f_onq, f_inta;
  logic [VW-1:0] f_vq;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_was  <= 1'b0;
      f_evq  <= 1'b0;
      f_inta <= 1'b0;
    end else begin
      f_was <= f_on && irq_i[f_s[VW-1:0]];
      f_evq <= f_ev;
      if (f_wire_msg) f_inta <= tx_hdr_o.tag[7:0] == ASSERT_INTA;
    end
  end
  always_ff @(posedge clk) begin
    f_vq   <= f_v;
    f_pend <= pend_q[f_k];
    f_mine <= f_msg && pv == f_k;
    f_mask <= masked[f_k];
    f_lvl  <= f_level;
    f_onq  <= f_on;
  end

  always_comb begin
    if (rst_n && f_past) begin
      for (int v = 0; v < int'(NV); v++) assert (tab_q[v][0][1:0] == 2'd0);
      assert (irq_q[f_s[VW-1:0]] == f_was);
      // an event is never lost: its vector is pending in the next clock
      if (f_evq) assert (pend_q[f_vq]);
      // a pending vector ends only with its message, with MSI and MSI-X off, or masked with no active source (§6.1.4.5)
      if (f_rst && f_pend && !pend_q[f_k]) assert (f_mine || !f_onq || (f_mask && !f_lvl));
      // a message: only for a pending vector that is not masked, with Bus Master Enable, to the address of the vector
      if (f_msg) begin
        assert (pend_q[pv] && !masked[pv] && f_on && regs_i.bme);
        assert (!(regs_i.msix_en && (regs_i.msix_fmask || tab_q[pv][3][0])));
        assert (tx_hdr_o.addr == (regs_i.msix_en ? {tab_q[pv][1], tab_q[pv][0]} : regs_i.msi_addr));
        assert (32'(pv) < NV && pick == NV'(1) << pv);
        if (regs_i.msix_en) assert (tx_data_o == tab_q[pv][2]);
        else begin   // the low bits of the data are the vector, as many as were allocated (§7.7.1)
          assert (tx_data_o[31:16] == '0);
          for (int b = 0; b < 16; b++)
            assert (tx_data_o[b]
                    == ((b < 5 && 3'(b) < regs_i.msi_mme) ? (b < int'(VW)) && NV > 1 && pv[b%VW] : regs_i.msi_data[b]));
        end
      end
      // INTA: assert and deassert messages take turns; nothing to send means that the wire is right
      assert (wire_q == f_inta);
      if (f_wire_msg) assert ((tx_hdr_o.tag[7:0] == ASSERT_INTA) == !f_inta);
      if (!tx_valid_o) assert (f_inta == ((|irq_i || core_irq_i) && !regs_i.intx_dis && !f_on));
    end
  end

  always_ff @(posedge clk) begin
    if (rst_n && f_past) begin
      cover (f_msg && regs_i.msix_en && f_mine);
      cover (f_wire_msg && f_inta);
      cover (f_rst && f_pend && !pend_q[f_k] && f_onq && f_mask);
    end
  end

  // A pending vector that may be sent is offered at once
  always_comb begin
    if (rst_n && f_past) begin
      if (pend_q[f_k] && f_on && regs_i.bme
          && !(regs_i.msix_en ? tab_q[f_k][3][0] || regs_i.msix_fmask : regs_i.msi_mask[f_k]))
        assert (tx_valid_o && tx_hdr_o.kind == K_MWR && tx_hdr_o.len == 10'd1 && tx_hdr_o.first_be == 4'hF);
      assert (msi_pend_o == (regs_i.msi_en ? 32'(pend_q) : 32'd0));
    end
  end

  // One DW of the MSI-X Table, chosen freely: software reads what it wrote; reserved bits stay 0 (§7.7.2)
  logic [9:0] f_dw;
  logic [31:0] f_dwv, f_keep, f_sel0, f_sel1;
  always_ff @(posedge clk) f_dw <= f_dw;
  always_comb assume (32'(f_dw) < 4 * NV);
  assign f_keep = f_dw[1:0] == 2'd3 ? 32'd1 : f_dw[1:0] == 2'd0 ? 32'hFFFF_FFFC : 32'hFFFF_FFFF;
  always_comb begin
    for (int b = 0; b < 32; b++) begin
      f_sel0[b] = reg_valid_i && reg_wr_i && reg_dw_i[0] && reg_be_i[b/8] && reg_addr_i[11:2] == f_dw && f_keep[b];
      f_sel1[b] = reg_valid_i && reg_wr_i && reg_dw_i[1] && reg_be_i[4+b/8] && 10'(reg_addr_i[11:2] + 10'd1) == f_dw &&
                  f_keep[b];
    end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_dwv <= f_dw[1:0] == 2'd3 ? 32'd1 : 32'd0;
    else f_dwv <= (f_dwv & ~(f_sel0 | f_sel1)) | (reg_wdata_i[31:0] & f_sel0) | (reg_wdata_i[63:32] & f_sel1);
  end
  always_comb begin
    if (rst_n && f_past) begin
      assert (tab_q[f_dw[2+:VW]][f_dw[1:0]] == f_dwv);
      if (reg_addr_i[11:2] == f_dw) assert (reg_rdata_o[31:0] == f_dwv);
      if (10'(reg_addr_i[11:2] + 10'd1) == f_dw) assert (reg_rdata_o[63:32] == f_dwv);
      if (reg_addr_i[11:2] == 10'h200) assert (reg_rdata_o[31:0] == (regs_i.msix_en ? 32'(pend_q) : '0));
    end
  end
`endif

endmodule
