// PIPE message bus, MAC end, one Lane (PIPE 7.1 §6.1.4, §8.29.1; phy_arch.md §6).
//   Transmit (M2P): register writes from the client (wr_*), write_ack and read completion for the PHY's
//          requests. A transaction is sent in consecutive cycles; the bus is 0 when idle. After a
//          write_committed no write starts until write_ack comes back.
//   Receive (P2M): write_uncommitted goes to a buffer; write_committed gives the buffered writes and its own
//          on upd_* in the same cycle, and is acknowledged. A read is answered with rd_data_i.
// The client sends at most 4 uncommitted writes before a committed one (minimum write buffer: 5 entries).
// This end never sends a read: v1 needs no PHY register value (phy_arch.md §6.1).
module p6_msgbus #(
    parameter int unsigned DEPTH = 5  // uncommitted writes the PHY may send
) (
    input  logic                   clk,
    input  logic                   rst_n,
    input  logic                   hold_i,       // start no new group of writes (rate change)
    output logic                   busy_o,       // a transaction or a group of writes is open
    output logic [7:0]             m2p_o,
    input  logic [7:0]             p2m_i,
    // register writes to the PHY
    input  logic                   wr_valid_i,
    output logic                   wr_ready_o,
    input  logic                   wr_commit_i,  // last write of a group: all take effect together
    input  logic [11:0]            wr_addr_i,
    input  logic [7:0]             wr_data_i,
    // register writes from the PHY: entries 0.. in the order received
    output logic [DEPTH:0]         upd_valid_o,
    output logic [DEPTH:0][11:0]   upd_addr_o,
    output logic [DEPTH:0][7:0]    upd_data_o,
    // register read by the PHY
    output logic [11:0]            rd_addr_o,
    input  logic [7:0]             rd_data_i,
    output logic                   err_o         // pulse: the PHY broke a bus rule
);

  // PIPE Table 6-10
  localparam logic [3:0] C_NOP = 4'h0;
  localparam logic [3:0] C_WR_UNC = 4'h1;
  localparam logic [3:0] C_WR_COM = 4'h2;
  localparam logic [3:0] C_READ = 4'h3;
  localparam logic [3:0] C_RD_CPL = 4'h4;
  localparam logic [3:0] C_WR_ACK = 4'h5;

  // ---- transmit
  logic [1:0] left_q;       // bytes of the open transaction still to send
  logic [15:0] sh_q;        // these bytes, next one in the high half
  logic wait_ack_q;         // write_committed sent, no write_ack yet
  logic group_q;            // an uncommitted write was sent, its commit was not
  logic ack_pend_q, cpl_pend_q;
  logic free, take_ack, take_cpl, take_wr;
  logic rx_ack, rx_commit, rx_read;

  assign free = left_q == '0;
  assign take_ack = free && ack_pend_q;
  assign take_cpl = free && !ack_pend_q && cpl_pend_q;
  assign wr_ready_o = free && !ack_pend_q && !cpl_pend_q && !wait_ack_q && (!hold_i || group_q);
  assign take_wr = wr_valid_i && wr_ready_o;
  assign busy_o = !free || wait_ack_q || group_q || ack_pend_q || cpl_pend_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m2p_o      <= '0;
      left_q     <= '0;
      sh_q       <= '0;
      wait_ack_q <= 1'b0;
      group_q    <= 1'b0;
      ack_pend_q <= 1'b0;
      cpl_pend_q <= 1'b0;
    end else begin
      if (rx_ack) wait_ack_q <= 1'b0;
      if (!free) begin
        m2p_o  <= sh_q[15:8];
        sh_q   <= {sh_q[7:0], 8'h00};
        left_q <= left_q - 2'd1;
      end else if (take_ack) begin
        m2p_o <= {C_WR_ACK, 4'h0};
      end else if (take_cpl) begin
        m2p_o  <= {C_RD_CPL, 4'h0};
        sh_q   <= {rd_data_i, 8'h00};
        left_q <= 2'd1;
      end else if (take_wr) begin
        m2p_o      <= {wr_commit_i ? C_WR_COM : C_WR_UNC, wr_addr_i[11:8]};
        sh_q       <= {wr_addr_i[7:0], wr_data_i};
        left_q     <= 2'd2;
        wait_ack_q <= wr_commit_i;
        group_q    <= !wr_commit_i;
      end else begin
        m2p_o <= {C_NOP, 4'h0};
      end
      ack_pend_q <= rx_commit || (ack_pend_q && !take_ack);
      cpl_pend_q <= rx_read || (cpl_pend_q && !take_cpl);
    end
  end

  // ---- receive
  localparam int unsigned CW = $clog2(DEPTH + 1);
  logic [1:0] rx_left_q;
  logic [3:0] rx_cmd_q;
  logic [11:0] rx_addr_q;
  logic [DEPTH-1:0][11:0] buf_addr_q;
  logic [DEPTH-1:0][7:0] buf_data_q;
  logic [CW-1:0] cnt_q;
  logic start, last;

  assign start = rx_left_q == '0 && p2m_i != '0;
  assign last = rx_left_q == 2'd1;
  assign rx_ack = start && p2m_i[7:4] == C_WR_ACK;
  assign rx_commit = last && rx_cmd_q == C_WR_COM;
  assign rx_read = last && rx_cmd_q == C_READ;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_left_q   <= '0;
      rx_cmd_q    <= '0;
      rx_addr_q   <= '0;
      buf_addr_q  <= '0;
      buf_data_q  <= '0;
      cnt_q       <= '0;
      upd_valid_o <= '0;
      upd_addr_o  <= '0;
      upd_data_o  <= '0;
      rd_addr_o   <= '0;
      err_o       <= 1'b0;
    end else begin
      upd_valid_o <= '0;
      err_o       <= 1'b0;
      if (start) begin
        rx_cmd_q        <= p2m_i[7:4];
        rx_addr_q[11:8] <= p2m_i[3:0];
        case (p2m_i[7:4])
          C_WR_UNC, C_WR_COM: rx_left_q <= 2'd2;
          C_READ: rx_left_q <= 2'd1;
          C_WR_ACK: err_o <= !wait_ack_q;     // nothing to acknowledge
          default: err_o <= 1'b1;                   // Reserved, or a read completion (no read was sent)
        endcase
      end else if (rx_left_q != '0) begin
        rx_left_q <= rx_left_q - 2'd1;
        if (rx_left_q == 2'd2) rx_addr_q[7:0] <= p2m_i;
        if (rx_read) rd_addr_o <= {rx_addr_q[11:8], p2m_i};
        if (last && rx_cmd_q == C_WR_UNC) begin
          if (32'(cnt_q) < DEPTH) begin
            for (int i = 0; i < int'(DEPTH); i++) begin
              if (32'(cnt_q) == i) begin
                buf_addr_q[i] <= rx_addr_q;
                buf_data_q[i] <= p2m_i;
              end
            end
            cnt_q <= cnt_q + 1'b1;
          end else begin
            err_o <= 1'b1;  // more than the buffer holds
          end
        end
        if (rx_commit) begin
          cnt_q <= '0;
          for (int i = 0; i <= int'(DEPTH); i++) begin
            upd_valid_o[i] <= i <= 32'(cnt_q);
            if (i < 32'(cnt_q)) begin
              upd_addr_o[i] <= buf_addr_q[i%DEPTH];
              upd_data_o[i] <= buf_data_q[i%DEPTH];
            end else begin
              upd_addr_o[i] <= rx_addr_q;
              upd_data_o[i] <= p2m_i;
            end
          end
        end
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_msgbus.sby): the PHY side is unconstrained ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);

  // a decoder of M2P by the framing rules alone (§6.1.4.2)
  logic [1:0] f_left_q, f_left_d;
  logic f_start;
  logic f_open_q;  // write_committed seen, no write_ack yet
  assign f_start = f_left_q == '0 && m2p_o != '0;
  always_comb begin
    f_left_d = f_left_q == '0 ? 2'd0 : f_left_q - 2'd1;
    if (f_start) begin
      case (m2p_o[7:4])
        C_WR_UNC, C_WR_COM: f_left_d = 2'd2;
        C_RD_CPL: f_left_d = 2'd1;
        default: f_left_d = 2'd0;
      endcase
    end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_left_q <= '0;
      f_open_q <= 1'b0;
    end else begin
      f_left_q <= f_left_d;
      if (rx_ack) f_open_q <= 1'b0;
      else if (f_start && m2p_o[7:4] == C_WR_COM) f_open_q <= 1'b1;
    end
  end
  always_comb begin
    if (rst_n) begin
      assert (f_left_d == left_q);  // every transaction has its length, in consecutive cycles
      if (f_start) assert (m2p_o[7:4] inside {C_WR_UNC, C_WR_COM, C_RD_CPL, C_WR_ACK});
      if (f_start && m2p_o[7:4] inside {C_RD_CPL, C_WR_ACK}) assert (m2p_o[3:0] == '0);
      if (f_open_q) assert (wait_ack_q);
      // no write between write_committed and write_ack
      if (f_start && m2p_o[7:4] inside {C_WR_UNC, C_WR_COM}) assert (!f_open_q);
      assert (!(wait_ack_q && group_q));
      assert (32'(cnt_q) <= DEPTH);
    end
  end

  // ---- our writes: address and data in the two bytes after the command; one write_ack for each committed write
  // received
  logic [1:0] f_txn;
  logic [19:0] f_tw;
  logic f_tc, f_owe, f_ack_out;
  logic [2:0] f_age;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_txn <= '0;
      f_owe <= 1'b0;
      f_ack_out <= 1'b0;
      f_age <= '0;
    end else begin
      f_txn <= take_wr ? 2'd3 : f_txn == '0 ? 2'd0 : f_txn - 2'd1;
      f_owe <= rx_commit || (f_owe && !take_ack);
      f_ack_out <= take_ack;
      f_age <= f_owe && !take_ack && !rx_commit ? f_age + 3'd1 : '0;
    end
  end
  always_ff @(posedge clk) if (take_wr) {f_tc, f_tw} <= {wr_commit_i, wr_addr_i, wr_data_i};
  always_comb begin
    if (rst_n && f_past) begin
      if (f_txn == 2'd3) assert (m2p_o == {f_tc ? 4'h2 : 4'h1, f_tw[19:16]} && left_q == 2'd2 && sh_q == f_tw[15:0]);
      if (f_txn == 2'd2) assert (m2p_o == f_tw[15:8] && left_q == 2'd1 && sh_q[15:8] == f_tw[7:0]);
      if (f_txn == 2'd1) assert (m2p_o == f_tw[7:0] && left_q == '0);
      assert (ack_pend_q == f_owe && (m2p_o == 8'h50 || !f_ack_out));
      if (f_owe) assert (4'(f_age) + 4'(left_q) <= 4'd3);
      if (f_txn == '0 && wr_valid_i && !wr_ready_o) assert (hold_i || left_q != '0 || f_owe || cpl_pend_q
          || f_open_q || wait_ack_q);
    end
  end

  // ---- received writes: entry f_e of a group, chosen freely, is given with its address and data when the group is
  // committed
  logic [CW-1:0] f_e;
  logic [19:0] f_ew;
  logic [2:0] f_num;                             // writes of the group that is open, up to DEPTH
  logic f_cq;
  logic [2:0] f_nq;
  always_ff @(posedge clk) f_e <= f_e;
  always_comb assume (32'(f_e) <= DEPTH);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_num <= '0;
      f_cq  <= 1'b0;
      f_nq  <= '0;
    end else begin
      f_cq <= rx_commit;
      f_nq <= f_num;
      if (rx_commit) f_num <= '0;
      else if (last && rx_cmd_q == C_WR_UNC && 32'(f_num) < DEPTH) f_num <= f_num + 3'd1;
    end
  end
  always_ff @(posedge clk)
    if (last && ((rx_cmd_q == C_WR_UNC && 32'(f_num) < DEPTH) || rx_cmd_q == C_WR_COM) && 3'(f_e) == f_num)
      f_ew <= {rx_addr_q, p2m_i};
  always_comb begin
    if (rst_n && f_past) begin
      assert (f_num == 3'(cnt_q));
      if (3'(f_e) < f_num) assert ({buf_addr_q[f_e%DEPTH], buf_data_q[f_e%DEPTH]} == f_ew);
      assert (upd_valid_o[f_e] == (f_cq && 3'(f_e) <= f_nq));
      if (upd_valid_o[f_e]) assert ({upd_addr_o[f_e], upd_data_o[f_e]} == f_ew);
    end
  end
`endif

endmodule
