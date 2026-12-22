// Outstanding memory reads of the application: completion matching and Completion Timeout (§2.3.2, §2.8).
//   * One entry per value of Tag[7:0]; the whole tag is kept, so 8-, 10- and 14-bit Tags work as long as their low
//     8 bits differ. A read whose entry is in use waits.
//   * The entry holds what is still owed: remaining bytes and the next Lower Address (Tables 2-40 and 2-41).
//     A completion that does not match in every field is an Unexpected Completion and changes nothing.
//   * The timer of a request starts when the request is sent. One entry is looked at per clock. The limit is 43 to
//     44 ms (required: 40 to 50 ms, Completion Timeout Value 0000b). While the timeout is disabled, the start time
//     of every entry is moved along, so requests that are still waiting start again when it is enabled.
module p6_tl_cpl_track
  import p6_tl_pkg::*;
#(
    parameter bit FAST_SIM = 1'b0   // 100 times shorter
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [3:0]  rate_i,          // PIPE rate: 0, 4, 5 = PCLK of 16, 2, 1 ns
    input  logic        disable_i,       // Completion Timeout Disable
    // a read of the application (header) is offered and taken
    input  tl_hdr_t     req_i,
    output logic        req_free_o,      // its entry is free
    input  logic        req_take_i,
    // a read went out on the link
    input  logic        sent_i,
    input  logic [13:0] sent_tag_i,
    // a completion is judged this clock (decoded header, addressed to this Function or not)
    input  logic        cpl_valid_i,
    input  tl_hdr_t     cpl_i,
    input  logic [15:0] own_id_i,
    output logic        cpl_ok_o,        // it matches an outstanding request
    // status
    output logic        pending_o,       // Transactions Pending
    output logic        tmo_o,           // pulse: Completion Timeout ...
    output logic [13:0] tmo_tag_o        // ... of the request with this Tag (free again)
);

  localparam int unsigned NT = 256;
  localparam logic [15:0] MS = FAST_SIM ? 16'd625 : 16'd62_500;   // 1 ms in units of 16 ns
  localparam logic [5:0]  LIMIT = 6'd44;                          // ms

  typedef struct packed {
    logic [13:0] tag;
    logic [2:0]  tc;
    logic [1:0]  attr;    // No Snoop, Relaxed Ordering; IDO must not be checked (§2.3.2)
    logic [12:0] rem;     // bytes still to come, 1 .. 4096
    logic [6:0]  la;      // Lower Address of the next one
  } req_t;

  // the timer: one array for each kind of access
  req_t [NT-1:0] tab_q;
  logic [NT-1:0] busy_q, sent_q;
  logic [NT-1:0][5:0] stamp_q;

  // =================================================================== time
  logic [3:0]  pre_q;
  logic [15:0] ms_cnt_q;
  logic [5:0]  now_q;
  logic        tick16;
  always_comb begin
    case (rate_i)
      4'd0:    tick16 = 1'b1;
      4'd4:    tick16 = pre_q[2:0] == 3'd7;
      default: tick16 = pre_q == 4'd15;
    endcase
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pre_q    <= '0;
      ms_cnt_q <= '0;
      now_q    <= '0;
    end else begin
      pre_q <= pre_q + 4'd1;
      if (tick16) begin
        ms_cnt_q <= (ms_cnt_q == MS - 16'd1) ? '0 : ms_cnt_q + 16'd1;
        if (ms_cnt_q == MS - 16'd1) now_q <= now_q + 6'd1;
      end
    end
  end

  // =================================================================== what a read expects
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic req_t expect_of(input tl_hdr_t h);
    expect_of.tag = h.tag;
    expect_of.tc = h.tc;
    expect_of.attr = h.attr[1:0];
    expect_of.la = {h.addr[6:2], low_be(h.first_be)};
    expect_of.rem = rd_bytes(h.len, h.first_be, h.last_be);
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  assign req_free_o = !busy_q[req_i.tag[7:0]];

  // =================================================================== completion check
  logic [7:0]  ci;
  req_t        ce, ce_next;
  logic        same, sc_ok, done;
  logic [12:0] got, room;
  always_comb begin
    ci = cpl_i.tag[7:0];
    ce = tab_q[ci];
    same = busy_q[ci] && sent_q[ci] && ce.tag == cpl_i.tag && cpl_i.req_id == own_id_i && ce.tc == cpl_i.tc &&
           ce.attr == cpl_i.attr[1:0];
    // bytes of this request in the completion, and the most it may bring (whole DW)
    got = ((cpl_i.len == 10'd0) ? 13'd4096 : {1'b0, cpl_i.len, 2'b00}) - 13'(ce.la[1:0]);
    room = (13'(ce.la[1:0]) + ce.rem + 13'd3) & ~13'd3;
    sc_ok = cpl_i.kind == K_CPLD && cpl_i.byte_count == ce.rem && cpl_i.lower_addr == ce.la &&
            got + 13'(ce.la[1:0]) <= room;
    // any other status ends the request; such a completion has no data (§2.3.2)
    cpl_ok_o = same && ((cpl_i.cpl_status == CPL_SC) ? sc_ok : cpl_i.kind == K_CPL);
    done = cpl_i.cpl_status != CPL_SC || got >= ce.rem;
    ce_next = ce;
    ce_next.rem = ce.rem - got;
    ce_next.la = ce.la + got[6:0];
  end

  // =================================================================== table
  logic [7:0] scan_q;
  logic       hit, expire;
  assign hit = cpl_valid_i && cpl_ok_o;
  // a completion that arrives in the same clock wins
  assign expire = busy_q[scan_q] && sent_q[scan_q] && !disable_i && 6'(now_q - stamp_q[scan_q]) >= LIMIT &&
                  !(hit && ci == scan_q);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy_q    <= '0;
      sent_q    <= '0;
      scan_q    <= '0;
      tmo_o     <= 1'b0;
      tmo_tag_o <= '0;
    end else begin
      scan_q <= scan_q + 8'd1;
      tmo_o  <= expire;
      if (expire) begin
        busy_q[scan_q] <= 1'b0;
        tmo_tag_o      <= tab_q[scan_q].tag;
      end
      if (hit && done) busy_q[ci] <= 1'b0;
      if (sent_i) sent_q[sent_tag_i[7:0]] <= 1'b1;
      if (req_take_i) begin
        busy_q[req_i.tag[7:0]] <= 1'b1;
        sent_q[req_i.tag[7:0]] <= 1'b0;
      end
    end
  end
  always_ff @(posedge clk) begin
    if (hit) tab_q[ci] <= ce_next;
    if (req_take_i) tab_q[req_i.tag[7:0]] <= expect_of(req_i);
    if (disable_i) stamp_q[scan_q] <= now_q;
    if (sent_i) stamp_q[sent_tag_i[7:0]] <= now_q;
  end
  assign pending_o = |busy_q;

  // only some fields of the decoded header are compared
  logic unused;
  assign unused = ^{cpl_i, sent_tag_i[13:8]};

`ifdef P6_CHECKS
  // events at the clock edge
  always_ff @(posedge clk) begin
    if (rst_n) begin
      if (req_take_i) assert (req_free_o);
      if (sent_i) begin
        assert (busy_q[sent_tag_i[7:0]] && !sent_q[sent_tag_i[7:0]]);
        assert (tab_q[sent_tag_i[7:0]].tag == sent_tag_i);
      end
      if (hit) assert (busy_q[ci] && !(expire && scan_q == ci));
      if (hit && !done) assert (ce_next.rem != 0 && ce_next.rem < ce.rem);
    end
  end
`endif

endmodule
