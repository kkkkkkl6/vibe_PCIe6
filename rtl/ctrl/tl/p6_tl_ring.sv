// DW ring buffer for one receive class: up to NB = 32 DW written per clock at consecutive addresses, a
// 16-DW (NR) window read at any offset from the head, and the head moved by any amount.
// Stored as NB banks (bank = address mod NB), so every bank sees at most one write and one read
// per clock; each DW carries SB sideband bits.
module p6_tl_ring #(
    parameter int unsigned DEPTH = 256,  // DW, power of two, >= 2 * NB
    parameter int unsigned SB    = 9,
    parameter int unsigned W     = 32,  // data bits per entry  (W, NB and NR are smaller only in the
    parameter int unsigned NB    = 32,  // banks = DW written per clock             formal proof)
    parameter int unsigned NR    = 16   // DW in the read window (<= NB)
) (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic [$clog2(NB):0]          wr_n_i,      // DW written this clock (0..NB)
    input  logic [NB-1:0][W-1:0]         wr_dw_i,     // slot s is written at wr_ptr + s
    input  logic [NB-1:0][SB-1:0]        wr_sb_i,
    input  logic [$clog2(DEPTH)-1:0]     rd_off_i,    // window starts at head + rd_off_i
    output logic [NR-1:0][W-1:0]         rd_dw_o,     // window: DW k = head + rd_off_i + k
    output logic [NR-1:0][SB-1:0]        rd_sb_o,
    input  logic                         pop_i,
    input  logic [$clog2(DEPTH):0]       pop_n_i,     // DW removed from the head
    output logic [$clog2(DEPTH):0]       level_o      // DW stored
);

  localparam int unsigned AW = $clog2(DEPTH);
  localparam int unsigned BW = $clog2(NB);

  if (DEPTH < 2 * NB || NR > NB || (DEPTH & (DEPTH - 1)) != 0) begin : g_bad_depth
    $error("p6_tl_ring: DEPTH must be a power of two >= 2 * NB, and NR <= NB");
  end

  logic [W-1:0]  mem_q[NB][DEPTH/NB];
  logic [SB-1:0] sb_q [NB][DEPTH/NB];
  logic [AW:0] wr_q, hd_q;

  // writes: bank b gets slot (b - wr_q) mod NB when that slot is used
  /* verilator lint_off UNUSEDSIGNAL */
  always_ff @(posedge clk) begin
    for (int b = 0; b < NB; b++) begin
      automatic logic [BW-1:0] s = BW'(b) - wr_q[BW-1:0];
      automatic logic [AW-1:0] a = wr_q[AW-1:0] + AW'(s);
      if ((BW + 1)'(s) < wr_n_i) begin
        mem_q[b][a[AW-1:BW]] <= wr_dw_i[s];
        sb_q[b][a[AW-1:BW]]  <= wr_sb_i[s];
      end
    end
  end
  /* verilator lint_on UNUSEDSIGNAL */

  // window read: DW k of the window is at head + off + k, in bank (head + off + k) mod NB
  // (the bank index is the low address bits, the row the rest)
  logic [AW-1:0] base;
  assign base = hd_q[AW-1:0] + rd_off_i;
  always_comb begin
    for (int k = 0; k < NR; k++) begin
      automatic logic [AW-1:0] a = base + AW'(k);
      rd_dw_o[k] = mem_q[a[BW-1:0]][a[AW-1:BW]];
      rd_sb_o[k] = sb_q[a[BW-1:0]][a[AW-1:BW]];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_q <= '0;
      hd_q <= '0;
    end else begin
      wr_q <= wr_q + (AW + 1)'(wr_n_i);
      if (pop_i) hd_q <= hd_q + pop_n_i;
    end
  end

  assign level_o = wr_q - hd_q;

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Formal properties (dv/formal/p6_tl_ring.sby): no overflow, no lost or changed data ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the user writes only into free space and pops only what is stored (p6_tl_rx sizes the rings
  // from the advertised credits; its own assertions check this side)
  always_comb begin
    assume (wr_n_i <= (BW + 1)'(NB));
    assume ((AW + 1)'(wr_n_i) <= (AW + 1)'(DEPTH) - level_o);
    if (pop_i) assume (pop_n_i <= level_o);
  end

  // one DW, at an arbitrary position of the write stream, is followed from write to pop.
  // f_idx: a register with no initial value that never changes = a free constant (read_slang
  // does not keep the anyconst attribute)
  logic [AW:0] f_idx;
  always_ff @(posedge clk) f_idx <= f_idx;
  logic          f_in;           // f_idx is stored
  logic [W-1:0]  f_dw;
  logic [SB-1:0] f_sb;
  logic [AW:0]   f_woff;
  assign f_woff = f_idx - wr_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_in <= 1'b0;
    else begin
      if (f_woff < (AW + 1)'(wr_n_i)) begin
        f_in <= 1'b1;
        f_dw <= wr_dw_i[f_woff[BW-1:0]];
        f_sb <= wr_sb_i[f_woff[BW-1:0]];
      end
      if (pop_i && (AW + 1)'(f_idx - hd_q) < pop_n_i) f_in <= 1'b0;
    end
  end

  always_comb begin
    if (rst_n) begin
      assert (level_o <= (AW + 1)'(DEPTH));
      // tracked DW stored <=> it lies between head and write pointer
      assert (f_in == ((AW + 1)'(f_idx - hd_q) < level_o));
      if (f_in) begin
        assert (mem_q[f_idx[BW-1:0]][f_idx[AW-1:BW]] == f_dw);
        assert (sb_q[f_idx[BW-1:0]][f_idx[AW-1:BW]] == f_sb);
        // the window shows it at its place
        for (int k = 0; k < NR; k++)
          if (AW'(hd_q[AW-1:0] + rd_off_i + AW'(k)) == f_idx[AW-1:0]) assert (rd_dw_o[k] == f_dw && rd_sb_o[k] == f_sb);
      end
    end
  end
`endif

endmodule
