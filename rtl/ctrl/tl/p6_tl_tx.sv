// Transaction Layer transmit path (Flit Mode, VC0).
//   1. Application TLPs (decoded header + payload beats) are encoded into a Flit Mode Header Base
//      + OHC and stored whole (header entry + payload beats) in the Posted, Non-Posted or Completion
//      queue. The core's own completions (config, UR) go into a separate small queue; its Posted TLPs
//      (messages, MSI) share the Posted queue with the application, so they stay in order with its writes.
//   2. Ordering (§2.4.1): an NP / Cpl entry leaves only after every Posted TLP queued before it. Each Posted entry carries
//      the number of entries of the other queues before it, and its head tells which of them are older. Posted TLPs may
//      pass NP and Cpl without a limit.
//   3. Arbiter: Posted, then completions, then Non-Posted, among heads allowed by ordering and by the
//      shared credit gate (p6_tl_fc_tx).
//   4. Packer (§4.2.3.4.1): writes the chosen TLP into the 59-DW TLP area of a flit, up to 16 DW per
//      clock. A TLP that would be the 9th in a flit half is moved to the next half (NOPs in between).
//      When nothing can be sent and the flit layer is waiting, the rest of the flit is NOPs.
module p6_tl_tx
  import p6_fields_pkg::*;
  import p6_tl_pkg::*;
#(
    parameter int unsigned P_HQ   = 8,   // header entries per queue
    parameter int unsigned NP_HQ  = 8,
    parameter int unsigned CPL_HQ = 8,
    parameter int unsigned P_DQ   = 32,  // payload beats per queue (>= Max_Payload_Size / 64 B)
    parameter int unsigned NP_DQ  = 2,
    parameter int unsigned CPL_DQ = 32,
    parameter int unsigned IC_Q   = 4    // core completions
) (
    input  logic                   clk,
    input  logic                   rst_n,
    input  logic                   dl_up_i,       // queues and credits reset while DL is down
    input  logic [15:0]            own_id_i,
    input  logic [8:0]             own_seg_i,     // Completer Segment (00h: not captured)
    input  logic                   bme_i,
    // application TLPs
    input  logic                   app_valid_i,
    output logic                   app_ready_o,
    input  logic                   app_sop_i,
    input  logic                   app_eop_i,
    input  tl_hdr_t                app_hdr_i,
    input  logic [32*BEAT_DW-1:0]  app_data_i,
    // memory reads: p6_tl_cpl_track keeps them until they are completed
    input  logic                   rd_free_i,     // the Tag of the read offered now is free
    output logic                   rd_take_o,     // the read offered now is taken
    output logic                   rd_sent_o,     // a read goes out (pulse) ...
    output logic [13:0]            rd_sent_tag_o, // ... with this Tag
    // core completions (config, UR, MSI-X registers): header + at most 2 DW of data
    input  logic                   ic_valid_i,
    output logic                   ic_ready_o,
    input  tl_hdr_t                ic_hdr_i,
    input  logic [63:0]            ic_data_i,     // 1 or 2 DW
    // core Posted TLPs: Msg without data (Type in tlp_type, Message Code in tag[7:0]) or MWr of 1 DW
    input  logic                   cp_valid_i,
    output logic                   cp_ready_o,
    input  tl_hdr_t                cp_hdr_i,
    input  logic [31:0]            cp_data_i,
    // credits
    input  logic                   fc_init_i,
    input  dllp_fc_t [2:0]         fc_init_val_i,
    input  logic                   fc_upd_valid_i,
    input  dllp_fc_t               fc_upd_i,
    input  logic                   fc_opt_valid_i,
    input  opt_update_fc_t         fc_opt_i,
    output logic                   fc_err_o,
    // TLP area of the next Payload Flit
    output logic                   tx_tlp_valid_o,
    output logic [8*236-1:0]       tx_tlp_o,
    input  logic                   tx_tlp_ready_i,
    // status
    input  logic [2:0]             mps_i,         // Max_Payload_Size
    output logic                   max_ok_o,      // credits for the largest TLP of every type
    output logic                   pending_o,     // TLPs waiting
    output logic [31:0]            sent_o         // TLPs sent (wraps)
);

  localparam int unsigned PRE_DW = 6;  // Header Base + OHC (+ data of core TLPs)

  typedef struct packed {
    logic [32*PRE_DW-1:0] pre;      // bus order, DW 0 in [31:0]
    logic [2:0]           pre_dw;
    logic [10:0]          pay_dw;   // payload DW in the data queue (0 for core completions)
    logic [8:0]           dcred;    // data credits
  } entry_t;

  localparam int unsigned EW = $bits(entry_t);

  logic [1:0] sel;
  logic       pick;
  logic       cpl_from_core;   // which completion queue is offered to the Cpl gate
  logic       core_turn_q;
  // [q]: entries of queue q (1 NP, 2 Cpl, 3 core completions) queued and sent, modulo 256
  typedef logic [3:1][7:0] ord_t;
  ord_t queued_q, queued_d, sent_cnt_q, p_before;    // p_before: queued before the head of the Posted queue
  logic [3:1] older_gone;                                 // no Posted TLP queued before the head of queue q is waiting

  // =================================================================== header encode
  function automatic logic [32*PRE_DW-1:0] put_dws(input logic [32*PRE_DW-1:0] acc, input int at,
                                                   input logic [127:0] s, input int n);
    // s holds n DW, DW 0 in [32*n-1 -: 32] (field-struct order); placed at DW `at` in bus order
    logic [32*PRE_DW-1:0] r;
    r = acc;
    for (int k = 0; k < 4; k++) if (k < n) r[32*(at+k)+:32] = bswap(s[32*(n-1-k)+:32]);
    put_dws = r;
  endfunction

  // encode() reads only the header fields that the TLP kind uses
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic entry_t encode(input tl_hdr_t h, input logic [15:0] id, input logic [8:0] seg,
                                    input logic [63:0] data, input logic core);
    entry_t e;
    tlp_mem32_t m32;
    tlp_mem64_t m64;
    tlp_cpl_t   cp;
    tlp_msg_t   ms;
    ohc_a1_t    a1;
    ohc_a5_t    a5;
    ohc_c_t     oc;
    logic       need_a1, need_a5, is64;
    logic [3:0] lbe_imp;
    logic [10:0] pdw;
    e = '0;
    is64 = h.addr[63:32] != 0;
    lbe_imp = (h.len == 10'd1) ? 4'h0 : 4'hF;
    need_a1 = h.first_be != 4'hF || h.last_be != lbe_imp;
    // seg: {Segment Captured, Segment}. OHC-A5 also when the request came from another Segment (§2.2.9.2)
    need_a5 = h.cpl_status != CPL_SC || h.lower_addr[1:0] != 0 || (h.seg_v && seg[8] && h.seg != seg[7:0]);
    pdw = (h.len == 0) ? 11'd1024 : 11'(h.len);
    a1 = '0;
    a1.first_be = h.first_be;
    a1.last_be = h.last_be;
    a5 = '0;
    a5.cpl_status = h.cpl_status;
    a5.cpl_seg = seg[7:0];    // §2.2.9.2
    a5.dsv = h.seg_v;
    a5.dest_seg = h.seg_v ? h.seg : 8'h00;
    oc = '0;
    oc.req_seg = seg[7:0];
    oc.rsv = 1'b1;
    oc.sub_stream = 4'b0111;  // not an IDE TLP
    a5.lower_addr_lo = h.lower_addr[1:0];
    case (h.kind)
      K_MRD, K_MWR: begin
        if (is64) begin
          m64 = '0;
          m64.tlp_type = (h.kind == K_MWR) ? TLP_MWR64 : TLP_MRD64;
          m64.tc = h.tc;
          m64.attr = h.attr;
          m64.length = h.len;
          m64.ohc = {4'd0, need_a1};
          m64.requester_id = id;
          m64.ep = h.ep;
          m64.tag = h.tag;
          m64.addr_hi = h.addr[63:32];
          m64.addr_lo = h.addr[31:2];
          e.pre = put_dws(e.pre, 0, m64, 4);
          if (need_a1) e.pre = put_dws(e.pre, 4, {96'd0, a1}, 1);
          e.pre_dw = need_a1 ? 3'd5 : 3'd4;
        end else begin
          m32 = '0;
          m32.tlp_type = (h.kind == K_MWR) ? TLP_MWR32 : TLP_MRD32;
          m32.tc = h.tc;
          m32.attr = h.attr;
          m32.length = h.len;
          m32.ohc = {4'd0, need_a1};
          m32.requester_id = id;
          m32.ep = h.ep;
          m32.tag = h.tag;
          m32.addr = h.addr[31:2];
          e.pre = put_dws(e.pre, 0, {32'd0, m32}, 3);
          if (need_a1) e.pre = put_dws(e.pre, 3, {96'd0, a1}, 1);
          e.pre_dw = need_a1 ? 3'd4 : 3'd3;
        end
        if (core) begin  // core write (MSI): its 1 DW of data sits after the header
          e.pre[32*e.pre_dw+:32] = data[31:0];
          e.pre_dw = e.pre_dw + 3'd1;
          e.pay_dw = '0;
        end else e.pay_dw = (h.kind == K_MWR) ? pdw : 11'd0;
      end
      K_MSG: begin
        ms = '0;
        ms.tlp_type = h.tlp_type;
        ms.tc = h.tc;
        ms.requester_id = id;
        ms.msg_code = h.tag[7:0];
        ms.msg_dw2 = h.addr[63:32];
        ms.msg_dw3 = h.addr[31:0];
        // every Message carries the Requester Segment once it is captured (§2.2.1.2)
        if (seg[8]) ms.ohc = 5'b00100;
        e.pre = put_dws(e.pre, 0, ms, 4);
        if (seg[8]) e.pre = put_dws(e.pre, 4, {96'd0, oc}, 1);
        e.pre_dw = seg[8] ? 3'd5 : 3'd4;
        e.pay_dw = '0;
      end
      default: begin  // K_CPL, K_CPLD
        cp = '0;
        cp.tlp_type = (h.kind == K_CPLD) ? TLP_CPLD :
                      (core && h.tlp_type == TLP_CPLLK) ? TLP_CPLLK : TLP_CPL;   // CplLk: UR of a MRdLk (§6.5.2)
        cp.tc = h.tc;
        cp.attr = h.attr;
        cp.length = (h.kind == K_CPLD) ? h.len : 10'd0;
        cp.ohc = {4'd0, need_a5};
        cp.completer_id = id;
        cp.ep = h.ep;
        cp.tag = h.tag;
        cp.dest_bdf = h.req_id;
        cp.byte_count = h.byte_count[11:0];
        cp = tlp_cpl_set_lower_addr(cp, h.lower_addr[6:2]);
        e.pre = put_dws(e.pre, 0, {32'd0, cp}, 3);
        if (need_a5) e.pre = put_dws(e.pre, 3, {96'd0, a5}, 1);
        e.pre_dw = need_a5 ? 3'd4 : 3'd3;
        if (core) begin  // core completion: its 1 or 2 DW of data sit after the header (at most 3 + 1 + 2 DW)
          if (h.kind == K_CPLD) begin
            if (need_a5) e.pre[32*4+:64] = data;
            else e.pre[32*3+:64] = data;
            e.pre_dw = e.pre_dw + 3'(h.len[1:0]);
          end
          e.pay_dw = '0;
        end else e.pay_dw = (h.kind == K_CPLD) ? pdw : 11'd0;
      end
    endcase
    e.dcred = data_credits((h.kind == K_MWR || h.kind == K_CPLD) ? pdw : 11'd0);
    encode = e;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // =================================================================== queues
  // q index: 0 P, 1 NP, 2 Cpl (application), 3 core completions
  logic [3:0]        hq_push, hq_pop, hq_full, hq_empty;
  entry_t [3:0]      hq_head;
  entry_t            app_entry, ic_entry, cp_entry;
  logic [2:0]        dq_push, dq_pop, dq_full, dq_empty;
  logic [2:0][32*BEAT_DW-1:0] dq_head;

  logic in_tlp_q;
  tl_hdr_t cur_hdr_q;
  logic [1:0] app_q;  // queue of the application TLP in progress

  tl_hdr_t hdr_now;
  logic [1:0] q_now;
  assign hdr_now = (app_sop_i && !in_tlp_q) ? app_hdr_i : cur_hdr_q;
  always_comb begin
    case (hdr_now.kind)
      K_MWR:   q_now = 2'd0;
      K_MRD:   q_now = 2'd1;
      default: q_now = 2'd2;
    endcase
  end

  logic has_data, is_req, beat_ok;
  assign has_data = hdr_now.kind inside {K_MWR, K_CPLD};
  assign is_req = hdr_now.kind inside {K_MRD, K_MWR};
  // without Bus Master Enable no new request; one that has begun may end
  assign beat_ok = dl_up_i && !hq_full[q_now] && (!has_data || !dq_full[q_now]) && (!is_req || bme_i || in_tlp_q) &&
                   (hdr_now.kind != K_MRD || rd_free_i);
  assign app_ready_o = beat_ok;

  logic app_fire;
  assign app_fire = app_valid_i && app_ready_o;
  assign rd_take_o = app_fire && hdr_now.kind == K_MRD;
  assign app_entry = encode(hdr_now, own_id_i, own_seg_i, 64'd0, 1'b0);
  assign ic_entry = encode(ic_hdr_i, own_id_i, own_seg_i, ic_data_i, 1'b1);
  assign cp_entry = encode(cp_hdr_i, own_id_i, own_seg_i, {32'd0, cp_data_i}, 1'b1);

  always_comb begin
    hq_push = '0;
    dq_push = '0;
    if (app_fire && app_eop_i) hq_push[q_now] = 1'b1;
    if (cp_valid_i && cp_ready_o) hq_push[0] = 1'b1;
    if (app_fire && has_data) dq_push[q_now] = 1'b1;
    if (ic_valid_i && ic_ready_o) hq_push[3] = 1'b1;
  end
  assign ic_ready_o = dl_up_i && !hq_full[3];
  // the Posted queue takes one entry per clock; the application goes first
  assign cp_ready_o = dl_up_i && !hq_full[0] && !(app_fire && app_eop_i && q_now == 2'd0);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      in_tlp_q   <= 1'b0;
      cur_hdr_q  <= '0;
      app_q      <= '0;
      queued_q   <= '0;
    end else if (!dl_up_i) begin
      in_tlp_q   <= 1'b0;
      queued_q   <= '0;
    end else begin
      if (app_fire) begin
        if (app_sop_i && !in_tlp_q) begin
          cur_hdr_q <= app_hdr_i;
          app_q <= q_now;
        end
        in_tlp_q <= !app_eop_i;
      end
      queued_q <= queued_d;
    end
  end

  // An entry pushed in the same clock as a Posted TLP counts as queued before it (it is not behind it)
  always_comb for (int q = 1; q < 4; q++) queued_d[q] = queued_q[q] + 8'(hq_push[q]);

  if (NP_HQ > 255 || CPL_HQ > 255 || IC_Q > 255) begin : g_bad_depth
    $error("p6_tl_tx: the ordering counts need queues of at most 255 entries");
  end

  localparam int unsigned HQD[4] = '{P_HQ, NP_HQ, CPL_HQ, IC_Q};
  localparam int unsigned DQD[3] = '{P_DQ, NP_DQ, CPL_DQ};

  /* verilator lint_off PINCONNECTEMPTY */
  for (genvar q = 0; q < 4; q++) begin : g_hq
    logic wr_rdy, rd_vld;
    p6_fifo_sync #(
        .WIDTH(EW),
        .DEPTH(HQD[q])
    ) u_hq (
        .clk       (clk),
        .rst_n     (rst_n),
        .wr_valid_i(hq_push[q]),
        .wr_ready_o(wr_rdy),
        .wr_data_i (q == 3 ? ic_entry : (q == 0 && cp_valid_i && cp_ready_o) ? cp_entry : app_entry),
        .rd_valid_o(rd_vld),
        .rd_ready_i(hq_pop[q]),
        .rd_data_o (hq_head[q]),
        .count_o   ()
    );
    assign hq_full[q]  = !wr_rdy;
    assign hq_empty[q] = !rd_vld;
  end
  p6_fifo_sync #(
      .WIDTH($bits(ord_t)),
      .DEPTH(P_HQ)
  ) u_p_before (
      .clk       (clk),
      .rst_n     (rst_n),
      .wr_valid_i(hq_push[0]),
      .wr_ready_o(),
      .wr_data_i (queued_d),
      .rd_valid_o(),
      .rd_ready_i(hq_pop[0]),
      .rd_data_o (p_before),
      .count_o   ()
  );
  for (genvar q = 0; q < 3; q++) begin : g_dq
    logic wr_rdy, rd_vld;
    p6_fifo_sync #(
        .WIDTH(32 * BEAT_DW),
        .DEPTH(DQD[q])
    ) u_dq (
        .clk       (clk),
        .rst_n     (rst_n),
        .wr_valid_i(dq_push[q]),
        .wr_ready_o(wr_rdy),
        .wr_data_i (app_data_i),
        .rd_valid_o(rd_vld),
        .rd_ready_i(dq_pop[q]),
        .rd_data_o (dq_head[q]),
        .count_o   ()
    );
    assign dq_full[q]  = !wr_rdy;
    assign dq_empty[q] = !rd_vld;
  end
  /* verilator lint_on PINCONNECTEMPTY */

  // =================================================================== credits
  logic [2:0] fc_ok;
  logic [2:0][8:0] need_d;
  logic consume;
  logic [1:0] consume_class;
  logic fc_inited;

  // class of each queue head: queue 3 (core completions) is a Cpl
  always_comb begin
    need_d[0] = hq_head[0].dcred;
    need_d[1] = hq_head[1].dcred;
    // the Cpl gate is asked for the head that would go next (application or core completion)
    need_d[2] = cpl_from_core ? hq_head[3].dcred : hq_head[2].dcred;
  end

  p6_tl_fc_tx u_fc (
      .clk            (clk),
      .rst_n          (rst_n),
      .clear_i        (!dl_up_i),
      .init_i         (fc_init_i),
      .init_fc_i      (fc_init_val_i),
      .upd_valid_i    (fc_upd_valid_i),
      .upd_i          (fc_upd_i),
      .opt_valid_i    (fc_opt_valid_i),
      .opt_i          (fc_opt_i),
      .need_d_i       (need_d),
      .ok_o           (fc_ok),
      .consume_i      (consume),
      .consume_class_i(consume_class),
      .max_d_i        (9'd8 << mps_i),
      .max_ok_o       (max_ok_o),
      .inited_o       (fc_inited),
      .fc_err_o       (fc_err_o)
  );

  // =================================================================== arbiter
  // ordering: the head of queue q is behind the oldest waiting Posted TLP if that many entries of q have been sent as were
  // queued before the Posted TLP. (More cannot be: they would have passed it. So the counts are never far apart.)
  always_comb for (int q = 1; q < 4; q++) older_gone[q] = hq_empty[0] || p_before[q] != sent_cnt_q[q];

  logic ic_rdy, ac_rdy;
  assign ic_rdy = !hq_empty[3] && older_gone[3];
  assign ac_rdy = !hq_empty[2] && older_gone[2] &&
                  (hq_head[2].pay_dw == 0 || !dq_empty[2]);
  assign cpl_from_core = ic_rdy && (!ac_rdy || core_turn_q);

  logic [3:0] elig;
  always_comb begin
    elig[0] = !hq_empty[0] && fc_ok[0] && (hq_head[0].pay_dw == 0 || !dq_empty[0]);
    elig[1] = !hq_empty[1] && fc_ok[1] && older_gone[1];
    elig[2] = ac_rdy && !cpl_from_core && fc_ok[2];
    elig[3] = ic_rdy && cpl_from_core && fc_ok[2];
  end

  // =================================================================== packer
  typedef enum logic [1:0] {
    S_IDLE = 2'd0,
    S_PRE  = 2'd1,
    S_PAY  = 2'd2
  } st_t;
  st_t st_q;

  logic [FLIT_DW-1:0][31:0] fill_q;
  logic [5:0]  pos_q;                // next free DW of the fill buffer (59 = full)
  logic [3:0]  cnt0_q, cnt1_q;       // TLPs (incl. partial) in flit half 0 / 1
  logic        m0_q, m1_q;           // current TLP already counted in half 0 / 1 of this flit
  logic        out_v_q;
  logic [8*236-1:0] out_q;
  entry_t      cur_q;
  logic [1:0]  curq_q;               // queue of the current TLP (0..3)
  logic [2:0]  pre_off_q;
  logic [10:0] pay_rem_q;
  logic [4:0]  boff_q;               // DW offset in the current payload beat
  logic [31:0] sent_q;

  // segment written this cycle
  logic [BEAT_DW-1:0][31:0] src;
  logic [5:0] n;                    // DW written (0..16)
  logic [5:0] room;
  logic seg_v;
  logic handoff, out_free;

  assign out_free = !out_v_q || tx_tlp_ready_i;
  assign room = 6'(FLIT_DW) - pos_q;
  assign handoff = pos_q == 6'(FLIT_DW) && out_free;

  // choose the next TLP: round robin over Posted / Completion / Non-Posted among the heads that
  // ordering and credits allow (p6_tl_arb). The 8-TLPs-per-half rule may first move pos_q to the
  // next half.
  logic need_skip, can_pick;
  logic [2:0] arb_req, arb_gnt;
  assign can_pick = st_q == S_IDLE && pos_q != 6'(FLIT_DW) && fc_inited;
  assign need_skip = can_pick && (pos_q < 6'd32 ? cnt0_q == 4'd8 : cnt1_q == 4'd8) && |elig;
  assign arb_req = {elig[1], elig[2] || elig[3], elig[0]} & {3{can_pick && !need_skip}};
  p6_tl_arb #(.N(3)) u_arb (
      .clk   (clk),
      .rst_n (rst_n),
      .req_i (arb_req),
      .gnt_o (arb_gnt),
      .take_i(pick)
  );
  always_comb begin
    pick = arb_gnt != '0;
    sel = 2'd0;
    if (arb_gnt[1]) sel = elig[3] ? 2'd3 : 2'd2;
    if (arb_gnt[2]) sel = 2'd1;
  end

  always_comb begin
    hq_pop = '0;
    if (pick) hq_pop[sel] = 1'b1;
  end
  assign consume = pick;
  assign rd_sent_o = pick && sel == 2'd1;
  assign rd_sent_tag_o = {hq_head[1].pre[32+16+:6], hq_head[1].pre[32+24+:8]};  // header bytes 6, 7
  assign consume_class = (sel == 2'd3) ? 2'd2 : sel;

  // segment source and length
  logic [10:0] pay_left;
  logic [4:0] beat_left;
  always_comb begin
    src = '0;
    n = '0;
    seg_v = 1'b0;
    pay_left = pay_rem_q;
    beat_left = 5'(BEAT_DW) - boff_q;
    if (pos_q != 6'(FLIT_DW)) begin
      if (st_q == S_PRE) begin
        seg_v = 1'b1;
        for (int j = 0; j < BEAT_DW; j++)
          if (j + int'(pre_off_q) < PRE_DW) src[j] = cur_q.pre[32*(j+int'(pre_off_q))+:32];
        n = 6'(cur_q.pre_dw - pre_off_q);
      end else if (st_q == S_PAY && !dq_empty[curq_q[1:0]]) begin
        seg_v = 1'b1;
        for (int j = 0; j < BEAT_DW; j++)
          if (j + int'(boff_q) < BEAT_DW) src[j] = dq_head[curq_q[1:0]][32*(j+int'(boff_q))+:32];
        n = (11'(beat_left) < pay_left) ? 6'(beat_left) : 6'(pay_left);
      end
      if (n > room) n = room;
    end
  end

  // payload beat pop
  always_comb begin
    dq_pop = '0;
    if (seg_v && st_q == S_PAY && (5'(boff_q) + 5'(n) == 5'(BEAT_DW) || 11'(n) == pay_rem_q))
      dq_pop[curq_q[1:0]] = 1'b1;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q      <= S_IDLE;
      fill_q    <= '0;
      pos_q     <= '0;
      cnt0_q    <= '0;
      cnt1_q    <= '0;
      m0_q      <= 1'b0;
      m1_q      <= 1'b0;
      out_v_q   <= 1'b0;
      out_q     <= '0;
      cur_q     <= '0;
      curq_q    <= '0;
      pre_off_q <= '0;
      pay_rem_q <= '0;
      boff_q    <= '0;
      sent_cnt_q <= '0;
      sent_q    <= '0;
      core_turn_q <= 1'b0;
    end else if (!dl_up_i) begin
      st_q     <= S_IDLE;
      fill_q   <= '0;
      pos_q    <= '0;
      cnt0_q   <= '0;
      cnt1_q   <= '0;
      m0_q     <= 1'b0;
      m1_q     <= 1'b0;
      out_v_q  <= 1'b0;
      sent_cnt_q <= '0;
    end else begin
      if (tx_tlp_ready_i) out_v_q <= 1'b0;
      // full flit -> output buffer, start an empty one
      if (handoff) begin
        out_v_q <= 1'b1;
        out_q   <= fill_q;
        fill_q  <= '0;
        pos_q   <= '0;
        cnt0_q  <= '0;
        cnt1_q  <= '0;
        m0_q    <= 1'b0;
        m1_q    <= 1'b0;
      end else begin
        // nothing to send and the flit layer is waiting: the rest of this flit is NOPs (zeros)
        if (st_q == S_IDLE && !pick && !need_skip && pos_q != 0 && pos_q != 6'(FLIT_DW) && out_free)
          pos_q <= 6'(FLIT_DW);
        if (need_skip) pos_q <= (pos_q < 6'd32) ? 6'd32 : 6'(FLIT_DW);
        if (pick) begin
          cur_q <= hq_head[sel];
          curq_q <= sel;
          pre_off_q <= '0;
          pay_rem_q <= hq_head[sel].pay_dw;
          boff_q <= '0;
          st_q <= S_PRE;
          m0_q <= 1'b0;
          m1_q <= 1'b0;
          for (int q = 1; q < 4; q++) if (sel == 2'(q)) sent_cnt_q[q] <= sent_cnt_q[q] + 8'd1;
          if (sel == 2'd3 || sel == 2'd2) core_turn_q <= sel == 2'd2;
          sent_q <= sent_q + 32'd1;
        end
        if (seg_v && n != 0) begin
          for (int i = 0; i < FLIT_DW; i++)
            if (i >= int'(pos_q) && i < int'(pos_q) + int'(n)) fill_q[i] <= src[i-int'(pos_q)];
          pos_q <= pos_q + n;
          if (pos_q < 6'd32 && !m0_q) begin
            cnt0_q <= cnt0_q + 4'd1;
            m0_q <= 1'b1;
          end
          if (pos_q + n > 6'd32 && !m1_q) begin
            cnt1_q <= cnt1_q + 4'd1;
            m1_q <= 1'b1;
          end
          if (st_q == S_PRE) begin
            pre_off_q <= pre_off_q + 3'(n);
            if (3'(n) + pre_off_q == cur_q.pre_dw) st_q <= (cur_q.pay_dw != 0) ? S_PAY : S_IDLE;
          end else begin
            pay_rem_q <= pay_rem_q - 11'(n);
            boff_q <= (5'(boff_q) + 5'(n) == 5'(BEAT_DW)) ? 5'd0 : boff_q + 5'(n);
            if (11'(n) == pay_rem_q) begin
              st_q <= S_IDLE;
              boff_q <= '0;
            end
          end
        end
      end
    end
  end

  // a TLP continuing into a new flit counts again in that flit's halves
  // (m0_q / m1_q are cleared by the handoff above)

  assign tx_tlp_valid_o = out_v_q;
  assign tx_tlp_o = out_q;
  assign pending_o = ~&hq_empty || st_q != S_IDLE || pos_q != 0 || out_v_q;
  assign sent_o = sent_q;

  logic unused;
  assign unused = ^{app_q, cur_q.dcred};

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Assertions, checked every clock in the block and core simulations (FORMAL defined) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  logic [31:0] f_p_in, f_p_sent;               // Posted TLPs queued, sent
  logic [31:0] f_stamp[4][256];                // of each entry: Posted TLPs queued before it
  logic [3:0][7:0] f_wr, f_rd;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_p_in   <= '0;
      f_p_sent <= '0;
      f_wr     <= '0;
      f_rd     <= '0;
    end else begin
      f_p_in   <= f_p_in + 32'(hq_push[0]);
      f_p_sent <= f_p_sent + 32'(hq_pop[0]);
      for (int q = 1; q < 4; q++) begin
        if (hq_push[q]) f_stamp[q][f_wr[q]] <= f_p_in;
        f_wr[q] <= f_wr[q] + 8'(hq_push[q]);
        f_rd[q] <= f_rd[q] + 8'(hq_pop[q]);
      end
    end
  end

  logic f_v, f_rdy;
  logic [8*236-1:0] f_area;
  always_ff @(posedge clk) begin
    f_v    <= tx_tlp_valid_o;
    f_rdy  <= tx_tlp_ready_i;
    f_area <= tx_tlp_o;
  end

  always_comb begin
    if (rst_n && f_past) begin
      // the offered TLP area stays the same until the flit layer takes it
      if (f_v && !f_rdy) assert (tx_tlp_valid_o && tx_tlp_o == f_area);
    end
    if (rst_n) begin
      // queues: no push when full, no pop when empty
      for (int q = 0; q < 4; q++) begin
        if (hq_push[q]) assert (!hq_full[q]);
        if (hq_pop[q]) assert (!hq_empty[q]);
      end
      for (int q = 0; q < 3; q++) begin
        if (dq_push[q]) assert (!dq_full[q]);
        if (dq_pop[q]) assert (!dq_empty[q]);
      end
      // a TLP is chosen only with credits (Equation 2-8) and when ordering allows it (§2.4.1)
      if (pick) begin
        assert (fc_ok[consume_class] && elig[sel]);
      end
      // ordering, with counts that do not wrap: an entry may go exactly when every older Posted TLP was sent
      for (int q = 1; q < 4; q++)
        if (!hq_empty[q]) assert (older_gone[q] == (f_p_sent >= f_stamp[q][f_rd[q]]));
      // flit area bookkeeping (§4.2.3.4.1): position in range, at most 8 TLPs per half
      assert (pos_q <= 6'(FLIT_DW));
      assert (cnt0_q <= 4'd8 && cnt1_q <= 4'd8);
      if (st_q == S_PRE) assert (pre_off_q < cur_q.pre_dw);
      if (st_q == S_PAY) assert (pay_rem_q != 0);
    end
  end
`endif

`ifdef P6_F_ORDER
  // --- Ordering (§2.4.1, Table 2-42), dv/formal/p6_tl_order.sby. Counts nothing but the TLPs that are there: one Non-Posted
  // or Completion entry Y of queue f_c, chosen freely, is followed from its arrival on. f_old: Posted entries waiting that
  // were queued before Y; f_ahead: entries of its own queue in front of it. No numbers, no wrap-around. The contents of the
  // entries and the credits are free ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  logic f_up;                                  // p6_core: DL_Down resets this block
  always_ff @(posedge clk) f_up <= rst_n && dl_up_i;
  always_comb if (f_past && f_up) assume (dl_up_i || !rst_n);

  logic [1:0] f_c;
  always_ff @(posedge clk) f_c <= f_c;
  always_comb assume (f_c != 2'd0);
  logic f_go;                                  // free: the entry that comes now is the one to follow
  localparam int unsigned CW = $clog2(P_HQ) + 1, YW = 9;
  logic [CW-1:0] f_np, f_old;                  // Posted entries waiting: all, those older than Y
  logic [YW-1:0] f_n[4];                       // entries waiting of the other queues
  logic [YW-1:0] f_ahead;
  logic f_y;                                   // Y waits
  logic f_yout;
  assign f_yout = f_y && f_ahead == '0 && hq_pop[f_c];
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_np    <= '0;
      f_old   <= '0;
      f_ahead <= '0;
      f_y     <= 1'b0;
      for (int q = 0; q < 4; q++) f_n[q] <= '0;
    end else begin
      f_np <= f_np + CW'(hq_push[0]) - CW'(hq_pop[0]);
      for (int q = 1; q < 4; q++) f_n[q] <= f_n[q] + YW'(hq_push[q]) - YW'(hq_pop[q]);
      if (!f_y) begin
        if (f_go && hq_push[f_c]) begin
          f_y     <= 1'b1;
          f_old   <= f_np - CW'(hq_pop[0]);    // a Posted entry of the same clock is not older
          f_ahead <= f_n[f_c] - YW'(hq_pop[f_c]);
        end
      end else begin
        if (f_yout) f_y <= 1'b0;
        if (hq_pop[0] && f_old != '0) f_old <= f_old - CW'(1);
        if (hq_pop[f_c] && f_ahead != '0) f_ahead <= f_ahead - YW'(1);
      end
    end
  end

  always_comb begin
    if (rst_n && f_past) begin
      if (f_yout) assert (f_old == '0);                                    // never passes an older Posted TLP
      if (f_y && f_ahead == '0 && f_old == '0) assert (older_gone[f_c]);   // nor held back by one younger or gone
      if (f_y && f_ahead == '0 && f_old != '0) assert (!older_gone[f_c]);
    end
  end

  logic [3:1][8:0] f_ptr;                      // fill level of each queue from its pointers
  for (genvar q = 1; q < 4; q++) begin : g_f_ptr
    localparam int unsigned PW = $clog2(HQD[q]) + 1;
    assign f_ptr[q] = 9'(PW'(g_hq[q].u_hq.wr_ptr_q - g_hq[q].u_hq.rd_ptr_q));
  end
  // helper invariants, over the whole Posted queue: entries of each queue in front of a Posted entry
  logic [P_HQ-1:0][3:1][7:0] f_d;
  always_comb begin
    for (int p = 0; p < int'(P_HQ); p++)
      for (int q = 1; q < 4; q++)
        f_d[p][q] = u_p_before.mem[$clog2(P_HQ)'(u_p_before.rd_ptr_q+CW'(p))][8*(q-1)+:8] - sent_cnt_q[q];
    if (rst_n && f_past) begin
      assert (CW'(u_p_before.wr_ptr_q - u_p_before.rd_ptr_q) == f_np && 32'(f_np) <= P_HQ);
      assert (CW'(g_hq[0].u_hq.wr_ptr_q - g_hq[0].u_hq.rd_ptr_q) == f_np);
      assert (hq_empty[0] == (f_np == '0) && hq_full[0] == (32'(f_np) == P_HQ));
      for (int q = 1; q < 4; q++) begin
        assert (hq_empty[q] == (f_n[q] == '0) && hq_full[q] == (32'(f_n[q]) == HQD[q]) && 32'(f_n[q]) <= HQD[q]);
        assert (8'(f_ptr[q]) == f_n[q][7:0]);
        assert (8'(queued_q[q] - sent_cnt_q[q]) == f_n[q][7:0]);
      end
      for (int p = 0; p < int'(P_HQ); p++) begin
        if (p < int'(f_np)) begin
          for (int q = 1; q < 4; q++) begin
            assert (YW'(f_d[p][q]) <= f_n[q]);
            if (p > 0) assert (f_d[p][q] >= f_d[p-1][q]);
          end
          if (f_y) assert ((p < int'(f_old)) == (YW'(f_d[p][f_c]) <= f_ahead));
        end
      end
      if (f_y) assert (f_ahead < f_n[f_c] && f_old <= f_np);
    end
  end
  always_ff @(posedge clk) begin
    cover (rst_n && f_yout && f_c == 2'd1 && sent_q >= 32'd4);
    cover (rst_n && f_yout && f_c == 2'd3 && f_np != '0);         // it goes although a younger Posted one waits
    cover (rst_n && f_y && f_ahead == '0 && f_old != '0 && pick);          // it waits, the older Posted one goes
  end
`endif

endmodule
