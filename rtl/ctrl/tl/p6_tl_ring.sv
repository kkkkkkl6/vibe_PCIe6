// DW ring buffer for one receive class: up to 16 DW written per clock at consecutive addresses, a
// 16-DW window read at any offset from the head, and the head moved by any amount.
// Stored as 16 banks (bank = address mod 16), so every bank sees at most one write and one read
// per clock; each DW carries SB sideband bits.
module p6_tl_ring #(
    parameter int unsigned DEPTH = 256,  // DW, power of two, >= 32
    parameter int unsigned SB    = 9,
    parameter int unsigned W     = 32   // data bits per entry (smaller only for the formal proof)
) (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic [4:0]                   wr_n_i,      // DW written this clock (0..16)
    input  logic [15:0][W-1:0]           wr_dw_i,     // slot s is written at wr_ptr + s
    input  logic [15:0][SB-1:0]          wr_sb_i,
    input  logic [$clog2(DEPTH)-1:0]     rd_off_i,    // window starts at head + rd_off_i
    output logic [15:0][W-1:0]           rd_dw_o,     // window: DW k = head + rd_off_i + k
    output logic [15:0][SB-1:0]          rd_sb_o,
    input  logic                         pop_i,
    input  logic [$clog2(DEPTH):0]       pop_n_i,     // DW removed from the head
    output logic [$clog2(DEPTH):0]       level_o      // DW stored
);

  localparam int unsigned AW = $clog2(DEPTH);
  localparam int unsigned RW = AW - 4;  // row address bits

  if (DEPTH < 32 || (DEPTH & (DEPTH - 1)) != 0) begin : g_bad_depth
    $error("p6_tl_ring: DEPTH must be a power of two >= 32");
  end

  logic [W-1:0]  mem_q[16][DEPTH/16];
  logic [SB-1:0] sb_q [16][DEPTH/16];
  logic [AW:0] wr_q, hd_q;

  // writes: bank b gets slot (b - wr_q) mod 16 when that slot is used
  /* verilator lint_off UNUSEDSIGNAL */
  always_ff @(posedge clk) begin
    for (int b = 0; b < 16; b++) begin
      automatic logic [3:0] s = 4'(b) - wr_q[3:0];
      automatic logic [AW-1:0] a = wr_q[AW-1:0] + AW'(s);
      if (5'(s) < wr_n_i) begin
        mem_q[b][a[AW-1:4]] <= wr_dw_i[s];
        sb_q[b][a[AW-1:4]]  <= wr_sb_i[s];
      end
    end
  end
  /* verilator lint_on UNUSEDSIGNAL */

  // window read: DW k of the window is at head + off + k, in bank (head + off + k) mod 16
  // (the bank index is the low 4 address bits, the row the rest)
  logic [AW-1:0] base;
  assign base = hd_q[AW-1:0] + rd_off_i;
  always_comb begin
    for (int k = 0; k < 16; k++) begin
      automatic logic [AW-1:0] a = base + AW'(k);
      rd_dw_o[k] = mem_q[a[3:0]][a[AW-1:4]];
      rd_sb_o[k] = sb_q[a[3:0]][a[AW-1:4]];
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

  logic unused;
  assign unused = ^RW;

`ifdef P6_CHECKS  // defined by the formal jobs and by the TL / core simulations
  // --- Formal properties (dv/formal/p6_tl_ring.sby): no overflow, no lost or changed data ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  // the user writes only into free space and pops only what is stored (p6_tl_rx sizes the rings
  // from the advertised credits; its own assertions check this side)
  always_comb begin
    assume (wr_n_i <= 5'd16);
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
        f_dw <= wr_dw_i[f_woff[3:0]];
        f_sb <= wr_sb_i[f_woff[3:0]];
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
        assert (mem_q[f_idx[3:0]][f_idx[AW-1:4]] == f_dw);
        assert (sb_q[f_idx[3:0]][f_idx[AW-1:4]] == f_sb);
        // the window shows it at its place
        for (int k = 0; k < 16; k++)
          if (base + AW'(k) == f_idx[AW-1:0]) assert (rd_dw_o[k] == f_dw && rd_sb_o[k] == f_sb);
      end
    end
  end
`endif

endmodule
