// Transaction Layer receive path (Flit Mode, VC0, Endpoint).
//   1. Split: each 236-byte TLP area is taken as two chunks (32 and 27 DW), one per clock: x16 at
//      64 GT/s brings a flit every 2 clocks. Each DW is a NOP, a local TLP prefix (dropped, counted), the first DW of a TLP (size from that DW,
//      §2.2.1.2) or part of the TLP in progress, which may have started in an earlier flit.
//   2. Store: the DW of each class (P, NP, Cpl) are packed into that class's ring buffer. Rings are
//      sized from the advertised credits (+ RX_SLACK, see refmodel/fc.py), so a sender that obeys
//      its credits can never overflow them. NP and Cpl TLPs carry the number of Posted TLPs that
//      arrived before them (ordering stamp).
//   3. Output, one TLP at a time: Posted first; NP and Cpl only after all older Posted TLPs (§2.4.1);
//      NP to the application only while app_np_ok_i. The header is decoded and checked (§2.3) and
//      the TLP goes to the application, to the configuration space, to a UR completion, or is
//      dropped. Its credits are then released (blocks of 4, mirroring the sender).
//   4. Errors: at most one per TLP, the one with the highest precedence (§6.2.3.2.3): malformed, Unsupported
//      Request or Unexpected Completion (dropped; p6_tl_cpl_track decides), poisoned. It is reported with the header of the TLP (docs/design/err_arch.md).
module p6_tl_rx
  import p6_fields_pkg::*;
  import p6_tl_pkg::*;
  import p6_err_pkg::*;
#(
    parameter logic [7:0]  P_HDR     = 8'd8,   // p6_core sets the real values; small defaults keep
                                              // the stand-alone unit quick to synthesize
    parameter logic [11:0] P_DATA    = 12'd40,
    parameter logic [7:0]  NP_HDR    = 8'd4,
    parameter logic [11:0] NP_DATA   = 12'd4,
    parameter logic [7:0]  CPL_HDR   = 8'd8,
    parameter logic [11:0] CPL_DATA  = 12'd40,
    parameter int unsigned BAR0_BITS = 20,
    parameter int unsigned BAR2_BITS = 12     // BAR4: 4 KB, registers of the core (MSI-X)
) (
    input  logic                   clk,
    input  logic                   rst_n,
    // TLP areas of received Payload Flits
    input  logic                   rx_tlp_valid_i,
    output logic                   rx_tlp_ready_o,
    input  logic [8*236-1:0]       rx_tlp_i,
    // configuration state
    input  logic [15:0]            own_id_i,
    input  logic                   mse_i,
    input  logic [2:0]             mps_i,
    input  logic [63:0]            bar0_base_i,
    input  logic [31:0]            bar2_base_i,
    input  logic [31:0]            bar4_base_i,
    // application
    output logic                   app_valid_o,
    input  logic                   app_ready_i,
    output logic                   app_sop_o,
    output logic                   app_eop_o,
    output tl_hdr_t                app_hdr_o,
    output logic [32*BEAT_DW-1:0]  app_data_o,
    input  logic                   app_np_ok_i,
    // configuration requests
    output logic                   cfg_valid_o,
    output logic                   cfg_wr_o,
    output logic [9:0]             cfg_reg_o,
    output logic [3:0]             cfg_be_o,
    output logic [31:0]            cfg_wdata_o,
    output logic [15:0]            cfg_dest_o,
    output logic [8:0]             cfg_seg_o,      // {Destination Segment Valid, Destination Segment}
    input  logic                   d3_i,           // D3Hot: only Configuration Requests and Messages are taken
    input  logic                   cfg_go_i,       // the Function is ready for Configuration Requests
    input  logic                   cfg_ack_i,
    input  logic [31:0]            cfg_rdata_i,
    // accesses to BAR4: 1 or 2 DW, answered in the same clock
    output logic                   reg_valid_o,
    output logic                   reg_wr_o,
    output logic [11:0]            reg_addr_o,
    output logic [1:0]             reg_dw_o,       // DW valid
    output logic [7:0]             reg_be_o,
    output logic [63:0]            reg_wdata_o,
    input  logic [63:0]            reg_rdata_i,
    // core completions (config, UR, BAR4)
    output logic                   ic_valid_o,
    input  logic                   ic_ready_i,
    output tl_hdr_t                ic_hdr_o,
    output logic [63:0]            ic_data_o,
    // credits for UpdateFC (CREDITS_ALLOCATED): P, NP, Cpl
    output logic [2:0][7:0]        alloc_h_o,
    output logic [2:0][11:0]       alloc_d_o,
    output logic                   fi2_o,          // a TLP was received (FI2)
    // a completion is judged (pulse; header on app_hdr's decoder), and whether it matches a request
    output logic                   cpl_chk_o,
    output tl_hdr_t                cpl_hdr_o,
    input  logic                   cpl_ok_i,
    // error of a TLP (pulse), and what the Status register needs (§7.5.1.1.4)
    output logic                   err_valid_o,
    output tlp_err_t               err_o,
    output logic                   poison_rx_o,    // poisoned TLP received
    output logic                   poison_cpl_o,   // ... a completion
    output logic                   cpl_ur_o,       // completion with UR status (or a Reserved one)
    output logic                   cpl_ca_o,       // completion with CA status
    // Set_Slot_Power_Limit Message (§2.2.8.5): value for the Device Capabilities register
    output logic                   spl_valid_o,
    output logic [9:0]             spl_o,          // {scale, value}
    // events (pulses)
    output logic                   ev_malformed_o,
    output logic                   ev_ur_o,
    output logic                   pm_nak_o,       // PM_Active_State_Nak received
    output logic                   turn_off_o,     // PME_Turn_Off received
    output logic                   ev_msg_o,
    output logic                   ev_overflow_o,
    output logic                   ev_prefix_o
);

  localparam int unsigned HDR_DW_PER_CREDIT = 8;
  localparam int unsigned SLACK = 3;
  function automatic int unsigned ring_depth(input int unsigned h, input int unsigned d);
    int unsigned need, r;
    need = (h + SLACK) * HDR_DW_PER_CREDIT + (d + SLACK) * 4;
    r = 64;
    while (r < need) r = r * 2;
    ring_depth = r;
  endfunction
  localparam int unsigned DEP_P = ring_depth(int'(P_HDR), int'(P_DATA));
  localparam int unsigned DEP_NP = ring_depth(int'(NP_HDR), int'(NP_DATA));
  localparam int unsigned DEP_CPL = ring_depth(int'(CPL_HDR), int'(CPL_DATA));
  localparam int unsigned DEP_MAX = (DEP_P > DEP_NP) ? ((DEP_P > DEP_CPL) ? DEP_P : DEP_CPL) :
                                    ((DEP_NP > DEP_CPL) ? DEP_NP : DEP_CPL);
  localparam int unsigned LW = $clog2(DEP_MAX) + 1;   // level / size width
  localparam int unsigned SB = 9;                     // sideband: [8] TLP start, [7:0] stamp

  // =================================================================== input buffer (2 flits)
  logic [1:0][8*236-1:0] ib_q;
  logic [1:0] ib_n_q;          // flits held (0..2)
  logic       chunk_q;         // chunk of the head flit being split
  logic       ib_rd_q;         // which slot is the head
  logic       split, flit_done;
  assign split = ib_n_q != 0;
  assign flit_done = split && chunk_q;
  assign rx_tlp_ready_o = !ib_n_q[1] || flit_done;
  logic ib_in;
  assign ib_in = rx_tlp_valid_i && rx_tlp_ready_o;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ib_q    <= '0;
      ib_n_q  <= '0;
      chunk_q <= 1'b0;
      ib_rd_q <= 1'b0;
    end else begin
      if (ib_in) ib_q[ib_rd_q ^ ib_n_q[0]] <= rx_tlp_i;  // tail slot = head + count
      if (split) chunk_q <= !chunk_q;
      if (flit_done) ib_rd_q <= !ib_rd_q;
      ib_n_q <= ib_n_q + 2'(ib_in) - 2'(flit_done);
    end
  end

  // the chunk: 32 DW (27 in the second chunk)
  logic [31:0][31:0] w;
  logic [5:0] m;
  always_comb begin
    w = '0;
    m = chunk_q ? 6'd27 : 6'd32;
    for (int j = 0; j < 32; j++)
      if (j < int'(m)) w[j] = ib_q[ib_rd_q][32*(32*int'(chunk_q)+j)+:32];
  end

  // =================================================================== split
  logic [10:0] rem_q;         // DW still to come of the TLP in progress
  tl_class_e   cls_q;
  logic [7:0]  p_in_q;        // Posted TLPs that have arrived
  logic [31:0] v, st;
  tl_class_e [31:0] cl;
  logic [31:0][7:0] stamp;
  logic [10:0] rem_d;
  tl_class_e   cls_d;
  logic [7:0]  p_in_d;
  logic        any_prefix;
  logic [2:0][5:0] rx_h;      // header credits arriving this chunk, per class
  logic [2:0][9:0] rx_d;      // data credits

  always_comb begin
    logic [10:0] r;
    tl_class_e c;
    logic [7:0] pc;
    tlp_dw0_t d0;
    r = rem_q;
    d0 = '0;
    c = cls_q;
    pc = p_in_q;
    v = '0;
    st = '0;
    for (int j = 0; j < 32; j++) cl[j] = C_NONE;
    stamp = '0;
    any_prefix = 1'b0;
    rx_h = '0;
    rx_d = '0;
    for (int j = 0; j < 32; j++) begin
      if (split && j < int'(m)) begin
        d0 = bswap(w[j]);
        if (r == 0) begin
          if (w[j] == 32'd0) begin
            // NOP TLP
          end else if (is_prefix(d0.tlp_type)) begin
            any_prefix = 1'b1;
          end else begin
            c = tlp_class(d0.tlp_type);
            if (c == C_NONE) c = C_P;  // cannot happen for non-NOP types; keeps the DW somewhere
            v[j] = 1'b1;
            st[j] = 1'b1;
            cl[j] = c;
            stamp[j] = pc;
            r = tlp_size_dw(d0) - 11'd1;
            rx_h[c] = rx_h[c] + 6'd1;
            rx_d[c] = rx_d[c] + 10'(data_credits(payload_dw(d0.tlp_type, d0.length)));
            if (c == C_P) pc = pc + 8'd1;
          end
        end else begin
          v[j] = 1'b1;
          cl[j] = c;
          r = r - 11'd1;
        end
      end
    end
    rem_d = r;
    cls_d = c;
    p_in_d = pc;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rem_q  <= '0;
      cls_q  <= C_P;
      p_in_q <= '0;
    end else if (split) begin
      rem_q  <= rem_d;
      cls_q  <= cls_d;
      p_in_q <= p_in_d;
    end
  end

  // pack the DW of each class into its ring
  logic [2:0][5:0] wr_n;
  logic [2:0][31:0][31:0] wr_dw;
  logic [2:0][31:0][SB-1:0] wr_sb;
  always_comb begin
    for (int c = 0; c < 3; c++) begin
      automatic logic [5:0] k = '0;
      wr_dw[c] = '0;
      wr_sb[c] = '0;
      for (int j = 0; j < 32; j++) begin
        if (v[j] && cl[j] == tl_class_e'(c)) begin
          wr_dw[c][k[4:0]] = w[j];
          wr_sb[c][k[4:0]] = {st[j], stamp[j]};
          k = k + 6'd1;
        end
      end
      wr_n[c] = k;
    end
  end

  // =================================================================== rings
  logic [2:0][15:0][31:0]   win;
  logic [2:0][15:0][SB-1:0] win_sb;
  logic [2:0][LW-1:0]       level;
  logic [2:0]               pop;
  logic [LW-1:0]            pop_n;
  logic [LW-2:0]            rd_off;   // window offset for the class being output
  logic [1:0]               cur_q;

  for (genvar c = 0; c < 3; c++) begin : g_ring
    localparam int unsigned D = (c == 0) ? DEP_P : (c == 1) ? DEP_NP : DEP_CPL;
    localparam int unsigned A = $clog2(D);
    logic [A:0] lvl;
    p6_tl_ring #(
        .DEPTH(D),
        .SB   (SB)
    ) u_ring (
        .clk     (clk),
        .rst_n   (rst_n),
        .wr_n_i  (wr_n[c]),
        .wr_dw_i (wr_dw[c]),
        .wr_sb_i (wr_sb[c]),
        .rd_off_i(cur_q == 2'(c) ? A'(rd_off) : '0),
        .rd_dw_o (win[c]),
        .rd_sb_o (win_sb[c]),
        .pop_i   (pop[c]),
        .pop_n_i ((A + 1)'(pop_n)),
        .level_o (lvl)
    );
    assign level[c] = LW'(lvl);
  end

  // =================================================================== output
  typedef enum logic [2:0] {
    S_SEL  = 3'd0,
    S_HDR  = 3'd1,
    S_APP  = 3'd2,
    S_CFG  = 3'd3,
    S_ICPL = 3'd4,
    S_DONE = 3'd5,
    S_REG  = 3'd6
  } ost_t;
  ost_t ost_q;

  // per-class head: size, complete, stamp, goes to the application
  logic [2:0][10:0] hsize;
  logic [2:0]       hready;
  logic [7:0]       p_out_q;
  always_comb begin
    for (int c = 0; c < 3; c++) begin
      hsize[c] = tlp_size_dw(bswap(win[c][0]));
      hready[c] = level[c] != 0 && LW'(hsize[c]) <= level[c] && (cur_q != 2'(c) || ost_q == S_SEL);
    end
  end

  function automatic logic order_ok(input logic [7:0] stp, input logic [7:0] done);
    order_ok = 8'(done - stp) < 8'd128;
  endfunction

  logic np_to_app;   // NP head is a memory read (goes to the application); byte 0 = Type
  assign np_to_app = win[1][0][7:0] == TLP_MRD32 || win[1][0][7:0] == TLP_MRD64;

  logic [2:0] elig;
  assign elig[0] = hready[0];
  assign elig[1] = hready[1] && order_ok(win_sb[1][0][7:0], p_out_q) && (!np_to_app || app_np_ok_i);
  assign elig[2] = hready[2] && order_ok(win_sb[2][0][7:0], p_out_q);

  // round robin over Posted / Completion / Non-Posted heads that ordering allows (p6_tl_arb)
  logic [2:0] arb_gnt;
  p6_tl_arb #(.N(3)) u_arb (
      .clk   (clk),
      .rst_n (rst_n),
      .req_i ({elig[1], elig[2], elig[0]} & {3{ost_q == S_SEL}}),
      .gnt_o (arb_gnt),
      .take_i(ost_q == S_SEL)
  );

  // ---- header decode of the selected class (window at offset 0). Each header format is
  //      unpacked whole and only the fields the TLP kind needs are used.
  /* verilator lint_off UNUSEDSIGNAL */
  tl_hdr_t     dh;
  logic        d_malformed, d_ur, d_msg, d_cfg, d_app, d_np, d_poison, d_spl, d_cpl, d_cpl_type, d_unexp, d_reg, d_lock;
  tlp_err_t    d_err;
  logic [3:0]  d_pre;
  logic [10:0] d_pdw;
  always_comb begin
    tlp_dw0_t       d0;
    tlp_type_info_t ti;
    tlp_mem32_t     m32;
    tlp_mem64_t     m64;
    tlp_cfg_t       cf;
    tlp_cpl_t       cp;
    tlp_msg_t       ms;
    logic           msg_ok, msg_tc0;
    ohc_a1_t        a1;
    ohc_a3_t        a3;
    ohc_a5_t        a5;
    ohc_c_t         oc;
    logic [31:0]    ohc0;
    logic [63:0]    last;
    logic [95:0]    h96;
    logic [10:0]    mlen;
    logic           mem, hit0, hit2, hit4, lbe_imp_bad;
    logic [15:0][31:0] hw;
    hw = win[cur_q];
    d0 = bswap(hw[0]);
    ti = tlp_type_info(d0.tlp_type);
    h96 = {bswap(hw[0]), bswap(hw[1]), bswap(hw[2])};
    m32 = h96;
    m64 = {h96, bswap(hw[3])};
    ms = {h96, bswap(hw[3])};
    cf = h96;
    cp = h96;
    mlen = (d0.length == 10'd0) ? 11'd1024 : 11'(d0.length);
    ohc0 = bswap(hw[ti.hdr_dw]);
    a1 = ohc0;
    a3 = ohc0;
    a5 = ohc0;
    oc = bswap(hw[4'(ti.hdr_dw) + 4'(d0.ohc[0]) + 4'(d0.ohc[1])]);
    d_pre = pre_dw(d0);
    d_pdw = payload_dw(d0.tlp_type, d0.length);
    d_np = ti.fc == FC_NPR;

    dh = '0;
    dh.tlp_type = d0.tlp_type;
    dh.tc = d0.tc;
    dh.attr = d0.attr;
    dh.len = d0.length;
    dh.kind = K_OTHER;
    // Requester ID, Tag and EP are at the same place in every Non-Posted request and completion (Figures 2-41 to
    // 2-76): the UR completion of an unsupported request needs them
    if (d_np) begin
      dh.req_id = cf.requester_id;
      dh.tag = cf.tag;
    end
    dh.ep = ti.defined && cf.ep;
    d_lock = d0.tlp_type == TLP_MRDLK32 || d0.tlp_type == TLP_MRDLK64;    // not supported: UR with CplLk (§6.5.2)
    mem = 1'b0;
    case (d0.tlp_type)
      TLP_MRD32, TLP_MRDLK32, TLP_MWR32: begin
        mem = 1'b1;
        dh.kind = (d0.tlp_type == TLP_MWR32) ? K_MWR : d_lock ? K_OTHER : K_MRD;
        dh.req_id = m32.requester_id;
        dh.tag = m32.tag;
        dh.ep = m32.ep;
        dh.addr = {32'd0, m32.addr, 2'b00};
      end
      TLP_MRD64, TLP_MRDLK64, TLP_MWR64: begin
        mem = 1'b1;
        dh.kind = (d0.tlp_type == TLP_MWR64) ? K_MWR : d_lock ? K_OTHER : K_MRD;
        dh.req_id = m64.requester_id;
        dh.tag = m64.tag;
        dh.ep = m64.ep;
        dh.addr = {m64.addr_hi, m64.addr_lo, 2'b00};
      end
      TLP_CFGRD0, TLP_CFGWR0: begin
        dh.kind = (d0.tlp_type == TLP_CFGWR0) ? K_CFGWR : K_CFGRD;
        dh.req_id = cf.requester_id;
        dh.tag = cf.tag;
        dh.ep = cf.ep;
        dh.addr = {35'd0, a3.dsv, a3.dest_seg, cf.dest_bdf, 4'd0};   // not used as an address
        dh.first_be = a3.first_be;
        dh.last_be = a3.last_be;
      end
      TLP_CPL, TLP_CPLD: begin
        dh.kind = (d0.tlp_type == TLP_CPLD) ? K_CPLD : K_CPL;
        dh.cpl_id = cp.completer_id;
        dh.req_id = cp.dest_bdf;
        dh.tag = cp.tag;
        dh.ep = cp.ep;
        dh.byte_count = (cp.byte_count == 12'd0) ? 13'd4096 : 13'(cp.byte_count);
        dh.lower_addr = {tlp_cpl_get_lower_addr(cp), d0.ohc[0] ? a5.lower_addr_lo : 2'b00};
        dh.cpl_status = d0.ohc[0] ? a5.cpl_status : CPL_SC;
      end
      default: if (ti.defined && ti.route == ROUTE_MSG) begin
        dh.kind = K_MSG;
        dh.tag = 14'(ms.msg_code);
        dh.req_id = ms.requester_id;
        dh.ep = ms.ep;
      end
    endcase
    // Requester Segment of a Non-Posted memory request: goes back in its completions (§2.2.1.2)
    if (mem && d_np && d0.ohc[2] && oc.rsv) begin
      dh.seg_v = 1'b1;
      dh.seg = oc.req_seg;
    end
    if (mem) begin
      dh.first_be = d0.ohc[0] ? a1.first_be : 4'hF;
      dh.last_be = d0.ohc[0] ? a1.last_be : ((d0.length == 10'd1) ? 4'h0 : 4'hF);
    end
    // BAR decode: the whole request must fall inside the BAR
    last = dh.addr + 64'({mlen, 2'b00}) - 64'd1;
    hit0 = (dh.addr >> BAR0_BITS) == (bar0_base_i >> BAR0_BITS) && (last >> BAR0_BITS) == (bar0_base_i >> BAR0_BITS);
    hit2 = dh.addr[63:32] == 0 && (dh.addr[31:0] >> BAR2_BITS) == (bar2_base_i >> BAR2_BITS) &&
           (last[31:0] >> BAR2_BITS) == (bar2_base_i >> BAR2_BITS) && last[63:32] == 0;
    hit4 = dh.addr[63:12] == {32'd0, bar4_base_i[31:12]} && last[63:12] == {32'd0, bar4_base_i[31:12]};
    dh.bar = hit0 ? 3'd0 : hit4 ? 3'd4 : 3'd2;
    // Messages an Endpoint accepts (§2.3.1, Table F-1). The rest are Unsupported Requests
    // TC0 only, and Receivers must check it, supported or not: Unlock, INTx, error, power management and slot power
    // messages (§2.2.8.1 to §2.2.8.5)
    msg_tc0 = ms.msg_code inside {8'h00, 8'h14, 8'h18, 8'h19, 8'h1B, [8'h20:8'h27], 8'h30, 8'h31, 8'h33, 8'h50};
    msg_ok = 1'b0;
    d_spl = 1'b0;
    case ({d0.tlp_type, ms.msg_code})
      {TLP_MSG_BCAST, 8'h00}, {TLP_MSG_LOCAL, 8'h14}, {TLP_MSG_BCAST, 8'h19}: msg_ok = 1'b1;
      // ^ Unlock, PM_Active_State_Nak, PME_Turn_Off (power management: M10)
      {TLP_MSGD_LOCAL, 8'h50}: begin
        msg_ok = d0.length == 10'd1;
        d_spl = msg_ok;
      end
      {TLP_MSG_LOCAL, 8'h40}, {TLP_MSG_LOCAL, 8'h41}, {TLP_MSG_LOCAL, 8'h43}, {TLP_MSG_LOCAL, 8'h44},
      {TLP_MSG_LOCAL, 8'h45}, {TLP_MSG_LOCAL, 8'h47}, {TLP_MSG_LOCAL, 8'h48}: msg_ok = 1'b1;  // ignored, §2.2.8.7
      default: msg_ok = ms.msg_code == 8'h7F;  // Vendor_Defined Type 1: dropped without an error (§2.2.8.6)
    endcase
    // Routed by ID: only Function 0 exists (§2.3.1)
    if ((d0.tlp_type == TLP_MSG_ID || d0.tlp_type == TLP_MSGD_ID) && ms.msg_dw2[18:16] != 3'd0) msg_ok = 1'b0;
    // checks (§2.3, §2.2)
    lbe_imp_bad = (d0.length == 10'd1) ? dh.last_be != 4'h0 : (dh.first_be == 4'h0 || dh.last_be == 4'h0);
    // a Reserved Type is not malformed in Flit Mode: Unsupported Request or Unexpected Completion (§2.2.1.2)
    d_malformed = (ti.has_data && (13'(d_pdw) << 2) > (13'd128 << mps_i)) ||
                  (mem && 13'(dh.addr[11:0]) + {mlen, 2'b00} > 13'd4096) ||
                  (mem && lbe_imp_bad) ||
                  ((dh.kind == K_CFGRD || dh.kind == K_CFGWR) && d0.length != 10'd1) ||  // §2.2.7.2
                  (dh.kind == K_MSG && msg_tc0 && d0.tc != 3'd0);
    d_msg = dh.kind == K_MSG && msg_ok;
    // a Cfg request without the OHC-A3 it must carry is an Unsupported Request (§2.2.1.2)
    d_cfg = (dh.kind == K_CFGRD || dh.kind == K_CFGWR) && cf.dest_bdf[2:0] == 3'd0 && d0.ohc[0];
    d_cpl = dh.kind == K_CPL || dh.kind == K_CPLD;
    d_cpl_type = ti.fc == FC_CPL;
    d_app = (mem && !d_lock && mse_i && !d3_i && (hit0 || hit2)) || d_cpl;
    // MSI-X structures: software uses a DWORD or QWORD (§7.7.2); a longer access is an Unsupported Request
    d_reg = mem && !d_lock && mse_i && !d3_i && hit4 && !hit0 && !hit2 && (d0.length == 10'd1 || d0.length == 10'd2);
    d_ur = !d_malformed && !d_msg && !d_cfg && !d_app && !d_reg && !d_cpl_type;
    // EP is Reserved in TLPs without data (§2.7.2)
    d_poison = dh.ep && ti.has_data;
    // the error record. Advisory cases (§6.2.3.2.4): a Non-Posted request that gets a UR completion, an Unexpected
    // Completion, and a poisoned completion (the poison is passed on). A poisoned write is not one: its target may be a control register (§2.7.2.1)
    d_err.err_bit = d_malformed ? UNC_MALFORMED : d_ur ? UNC_UR : UNC_POISONED;
    d_err.advisory = !d_malformed && (d_ur ? d_np : ti.fc == FC_CPL);
    d_err.hdr_dw = d_pre;
    for (int i = 0; i < int'(LOG_DW); i++) d_err.hdr[i] = (4'(i) < d_pre) ? bswap(hw[i]) : '0;
  end
  /* verilator lint_on UNUSEDSIGNAL */

  // apart: cpl_ok_i depends on the header decoded above. CplLk, CplDLk and Reserved ones match no request of ours
  assign d_unexp = d_cpl_type && !d_malformed && (!d_cpl || !cpl_ok_i);

  // ---- output state machine
  tl_hdr_t     oh_q;
  logic [3:0]  opre_q;
  logic [10:0] opdw_q, osize_q;
  logic [6:0]  obeat_q;      // payload beat being output
  logic [2:0]  ocst_q;
  logic [63:0] ocdata_q;
  logic        ocdata_v_q;
  logic [8:0]  odc_q;
  logic        ev_mal_q, ev_ur_q, ev_msg_q;

  logic [6:0] nbeats;
  assign nbeats = (opdw_q == 0) ? 7'd1 : 7'((opdw_q + 11'd15) >> 4);

  assign rd_off = (ost_q == S_APP) ? (LW - 1)'(11'(opre_q) + {obeat_q, 4'd0}) : '0;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ost_q     <= S_SEL;
      cur_q     <= '0;
      oh_q      <= '0;
      opre_q    <= '0;
      opdw_q    <= '0;
      osize_q   <= '0;
      obeat_q   <= '0;
      ocst_q    <= '0;
      ocdata_q  <= '0;
      ocdata_v_q <= 1'b0;
      odc_q     <= '0;
      p_out_q   <= '0;
      ev_mal_q  <= 1'b0;
      ev_ur_q   <= 1'b0;
      ev_msg_q  <= 1'b0;
    end else begin
      ev_mal_q <= 1'b0;
      ev_ur_q  <= 1'b0;
      ev_msg_q <= 1'b0;
      case (ost_q)
        S_SEL: begin
          if (arb_gnt != '0) begin
            cur_q <= arb_gnt[0] ? 2'd0 : arb_gnt[1] ? 2'd2 : 2'd1;
            ost_q <= S_HDR;
          end
        end
        S_HDR: begin
          oh_q    <= dh;
          opre_q  <= d_pre;
          opdw_q  <= d_pdw;
          osize_q <= hsize[cur_q];
          odc_q   <= data_credits(d_pdw);
          obeat_q <= '0;
          ocdata_v_q <= 1'b0;
          if (d_malformed) begin
            ev_mal_q <= 1'b1;
            ost_q <= S_DONE;
          end else if (d_msg) begin
            ev_msg_q <= 1'b1;
            ost_q <= S_DONE;
          end else if (d_cfg) ost_q <= (d_poison && dh.kind == K_CFGWR) ? S_ICPL : S_CFG;  // §2.7.2.1: not written
          else if (d_reg) ost_q <= (d_poison) ? S_DONE : S_REG;    // a poisoned write is not done (§2.7.2.1)
          else if (d_unexp) ost_q <= S_DONE;
          else if (d_app) ost_q <= S_APP;
          else begin
            ev_ur_q <= 1'b1;
            ost_q <= d_np ? S_ICPL : S_DONE;
          end
          ocst_q <= (d_ur || (d_cfg && d_poison)) ? CPL_UR : CPL_SC;
        end
        S_APP: begin
          if (app_ready_i) begin
            obeat_q <= obeat_q + 7'd1;
            if (obeat_q + 7'd1 == nbeats) ost_q <= S_DONE;
          end
        end
        S_CFG: begin
          if (cfg_ack_i) begin
            ocdata_q <= {32'd0, cfg_rdata_i};
            ocdata_v_q <= oh_q.kind == K_CFGRD;
            ost_q <= S_ICPL;
          end
        end
        S_REG: begin
          ocdata_q <= reg_rdata_i;
          ocdata_v_q <= oh_q.kind == K_MRD;
          ost_q <= (oh_q.kind == K_MRD) ? S_ICPL : S_DONE;
        end
        S_ICPL: if (ic_ready_i) ost_q <= S_DONE;
        default: begin  // S_DONE
          if (cur_q == 2'd0) p_out_q <= p_out_q + 8'd1;
          ost_q <= S_SEL;
        end
      endcase
    end
  end

  // errors and message contents, taken in the clock in which the header is judged
  logic hdr_now;
  assign hdr_now = ost_q == S_HDR;
  assign err_valid_o = hdr_now && (d_malformed || d_ur || d_unexp || d_poison);
  assign cpl_chk_o = hdr_now && d_cpl && !d_malformed;
  assign cpl_hdr_o = dh;
  always_comb begin
    err_o = d_err;
    if (d_unexp) err_o.err_bit = UNC_UNEXP_CPL;
  end
  assign poison_rx_o = hdr_now && d_poison;
  assign poison_cpl_o = poison_rx_o && cur_q == 2'd2;
  // §2.3.2: a Reserved Completion Status counts as UR; RRS (010b) is only for Configuration Requests, which an
  // Endpoint does not send, so it counts as Reserved too
  assign cpl_ur_o = cpl_chk_o && cpl_ok_i && !(dh.cpl_status inside {CPL_SC, CPL_CA});
  assign cpl_ca_o = cpl_chk_o && cpl_ok_i && dh.cpl_status == CPL_CA;
  assign pm_nak_o = hdr_now && d_msg && !d_malformed && dh.tag[7:0] == 8'h14;
  assign turn_off_o = hdr_now && d_msg && !d_malformed && dh.tag[7:0] == 8'h19;
  assign spl_valid_o = hdr_now && d_msg && d_spl && !d_malformed && !d_poison;
  assign spl_o = win[0][d_pre][9:0];   // byte 0: value, byte 1 bits 1:0: scale

  // ring pop and credit release at S_DONE
  always_comb begin
    pop = '0;
    if (ost_q == S_DONE) pop[cur_q] = 1'b1;
  end
  assign pop_n = LW'(osize_q);

  // =================================================================== receive credit accounting
  logic ovf;
  logic [2:0][7:0] alloc_h;
  logic [2:0][11:0] alloc_d;
  p6_tl_fc_rx #(
      .P_HDR   (P_HDR),
      .P_DATA  (P_DATA),
      .NP_HDR  (NP_HDR),
      .NP_DATA (NP_DATA),
      .CPL_HDR (CPL_HDR),
      .CPL_DATA(CPL_DATA)
  ) u_fc (
      .clk         (clk),
      .rst_n       (rst_n),
      .rx_valid_i  (split),
      .rx_h_i      (rx_h),
      .rx_d_i      (rx_d),
      .free_i      (ost_q == S_DONE),
      .free_class_i(cur_q),
      .free_d_i    (odc_q),
      .alloc_h_o   (alloc_h),
      .alloc_d_o   (alloc_d),
      .ovf_o       (ovf)
  );

  // =================================================================== outputs
  // Register Number of the config request in the NP head (Ext Reg Number + Reg Number)
  logic [9:0] win_reg;
  /* verilator lint_off UNUSEDSIGNAL */
  always_comb begin
    tlp_cfg_t cf;
    cf = {bswap(win[1][0]), bswap(win[1][1]), bswap(win[1][2])};
    win_reg = cf.reg_num;
  end
  /* verilator lint_on UNUSEDSIGNAL */

  assign app_valid_o = ost_q == S_APP;
  assign app_sop_o   = obeat_q == 0;
  assign app_eop_o   = obeat_q + 7'd1 == nbeats;
  assign app_hdr_o   = oh_q;
  always_comb begin  // payload DW of this beat; DW past the end of the payload read as 0
    for (int k = 0; k < BEAT_DW; k++)
      app_data_o[32*k+:32] = (11'({obeat_q, 4'd0}) + 11'(k) < opdw_q) ? win[cur_q][k] : 32'd0;
  end

  assign cfg_valid_o = ost_q == S_CFG && cfg_go_i;
  assign cfg_wr_o    = oh_q.kind == K_CFGWR;
  assign cfg_reg_o   = win_reg;
  assign cfg_be_o    = oh_q.first_be;
  assign cfg_wdata_o = win[1][opre_q];   // the 1 DW of a CfgWr0, just after its header + OHC-A3
  assign cfg_dest_o  = oh_q.addr[19:4];
  assign cfg_seg_o   = oh_q.addr[28:20];


  logic ic_lock;
  always_comb begin
    ic_hdr_o = '0;
    ic_hdr_o.kind = ocdata_v_q ? K_CPLD : K_CPL;
    ic_hdr_o.tc = oh_q.tc;
    ic_hdr_o.attr = oh_q.attr;
    ic_hdr_o.len = !ocdata_v_q ? 10'd0 : (oh_q.kind == K_MRD) ? oh_q.len : 10'd1;
    ic_hdr_o.tag = oh_q.tag;
    ic_hdr_o.req_id = oh_q.req_id;
    ic_hdr_o.seg_v = oh_q.seg_v;
    ic_hdr_o.seg = oh_q.seg;
    ic_hdr_o.cpl_status = ocst_q;
    // memory reads: Byte Count and Lower Address of the request (§2.3.1.1), also with UR status
    ic_lock = oh_q.tlp_type == TLP_MRDLK32 || oh_q.tlp_type == TLP_MRDLK64;
    ic_hdr_o.tlp_type = ic_lock ? TLP_CPLLK : TLP_CPL;
    case (oh_q.tlp_type)                              // AtomicOps: the operand size, CAS has two operands (§2.2.9)
      TLP_FETCHADD32, TLP_FETCHADD64, TLP_SWAP32, TLP_SWAP64: ic_hdr_o.byte_count = {1'b0, oh_q.len, 2'b00};
      TLP_CAS32, TLP_CAS64: ic_hdr_o.byte_count = {2'b00, oh_q.len, 1'b0};
      default: ic_hdr_o.byte_count = (oh_q.kind == K_MRD || ic_lock) ?
                                     rd_bytes(oh_q.len, oh_q.first_be, oh_q.last_be) : 13'd4;
    endcase
    if (oh_q.kind == K_MRD || ic_lock) ic_hdr_o.lower_addr = {oh_q.addr[6:2], low_be(oh_q.first_be)};
    ic_hdr_o.first_be = 4'hF;
  end
  assign reg_valid_o = ost_q == S_REG;
  assign reg_wr_o = oh_q.kind == K_MWR;
  assign reg_addr_o = oh_q.addr[11:0];
  assign reg_dw_o = {oh_q.len == 10'd2, 1'b1};
  assign reg_be_o = {oh_q.last_be, oh_q.first_be};
  assign reg_wdata_o = {win[cur_q][opre_q + 4'd1], win[cur_q][opre_q]};
  assign ic_valid_o = ost_q == S_ICPL;
  assign ic_data_o  = ocdata_q;

  assign alloc_h_o = alloc_h;
  assign alloc_d_o = alloc_d;
  assign fi2_o = split && |v;
  assign ev_malformed_o = ev_mal_q;
  assign ev_ur_o = ev_ur_q;
  assign ev_msg_o = ev_msg_q;
  assign ev_overflow_o = ovf;
  assign ev_prefix_o = split && any_prefix;

  logic unused;
  assign unused = ^{bar4_base_i[11:0], own_id_i, win_sb, osize_q};  // osize_q: only LW bits are used with small rings

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Assertions, checked every clock in the block and core simulations (FORMAL defined) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  logic f_av, f_ar, f_cv, f_ca, f_iv, f_ir;
  logic f_sop, f_eop;
  tl_hdr_t f_hdr, f_ich;
  logic [32*BEAT_DW-1:0] f_data;
  logic [63:0] f_icd;
  logic [9:0] f_creg;
  always_ff @(posedge clk) begin
    f_av <= app_valid_o;
    f_ar <= app_ready_i;
    f_sop <= app_sop_o;
    f_eop <= app_eop_o;
    f_hdr <= app_hdr_o;
    f_data <= app_data_o;
    f_cv <= cfg_valid_o;
    f_ca <= cfg_ack_i;
    f_creg <= cfg_reg_o;
    f_iv <= ic_valid_o;
    f_ir <= ic_ready_i;
    f_ich <= ic_hdr_o;
    f_icd <= ic_data_o;
  end

  localparam int unsigned DEP[3] = '{DEP_P, DEP_NP, DEP_CPL};

  always_comb begin
    if (rst_n && f_past) begin
      // outputs hold still until taken
      if (f_av && !f_ar)
        assert (app_valid_o && app_sop_o == f_sop && app_eop_o == f_eop && app_hdr_o == f_hdr && app_data_o == f_data);
      if (f_cv && !f_ca) assert (cfg_valid_o && cfg_reg_o == f_creg);
      if (f_iv && !f_ir) assert (ic_valid_o && ic_hdr_o == f_ich && ic_data_o == f_icd);
    end
    if (rst_n) begin
      assert (ib_n_q <= 2'd2);
      for (int c = 0; c < 3; c++) begin
        // rings never overflow (sized from the credits; a sender within its credits cannot fill them)
        assert (int'(level[c]) + int'(wr_n[c]) <= int'(DEP[c]));
        if (pop[c]) assert (int'(pop_n) <= int'(level[c]));
      end
      // only one output at a time, and only for the class being output
      assert (32'(app_valid_o) + 32'(cfg_valid_o) + 32'(ic_valid_o) <= 1);
      if (cfg_valid_o) assert (cur_q == 2'd1);
      if (ost_q != S_SEL) assert (cur_q != 2'd3);
      assert (ost_q inside {S_SEL, S_HDR, S_APP, S_CFG, S_REG, S_ICPL, S_DONE});
    end
  end
`endif

endmodule
