// DW ring buffer for one receive class: up to 16 DW written per clock at consecutive addresses, a
// 16-DW window read at any offset from the head, and the head moved by any amount.
// Stored as 16 banks (bank = address mod 16), so every bank sees at most one write and one read
// per clock; each DW carries SB sideband bits.
module p6_tl_ring #(
    parameter int unsigned DEPTH = 256,  // DW, power of two, >= 32
    parameter int unsigned SB    = 9
) (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic [4:0]                   wr_n_i,      // DW written this clock (0..16)
    input  logic [15:0][31:0]            wr_dw_i,     // slot s is written at wr_ptr + s
    input  logic [15:0][SB-1:0]          wr_sb_i,
    input  logic [$clog2(DEPTH)-1:0]     rd_off_i,    // window starts at head + rd_off_i
    output logic [15:0][31:0]            rd_dw_o,     // window: DW k = head + rd_off_i + k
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

  logic [31:0]   mem_q[16][DEPTH/16];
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

endmodule
