// Asynchronous (dual-clock) FIFO with Gray-coded pointers.
//   Write side in wr_clk, read side in rd_clk, valid/ready on both sides, first-word fall-through.
//   Each pointer crosses to the other clock as Gray code through a 2-flop synchronizer, so only one
//   bit changes per step. Full and empty are therefore conservative (late) but never wrong.
// DEPTH must be a power of two. Each side has its own reset, synchronized to its own clock.
module p6_fifo_async #(
    parameter int unsigned WIDTH = 8,
    parameter int unsigned DEPTH = 8
) (
    input  logic             wr_clk,
    input  logic             wr_rst_n,
    input  logic             wr_valid_i,
    output logic             wr_ready_o,
    input  logic [WIDTH-1:0] wr_data_i,

    input  logic             rd_clk,
    input  logic             rd_rst_n,
    output logic             rd_valid_o,
    input  logic             rd_ready_i,
    output logic [WIDTH-1:0] rd_data_o
);

  localparam int unsigned AW = $clog2(DEPTH);

  if (DEPTH < 2 || (DEPTH & (DEPTH - 1)) != 0) begin : g_bad_depth
    $error("p6_fifo_async: DEPTH must be a power of two >= 2");
  end

  function automatic logic [AW:0] bin2gray(input logic [AW:0] b);
    bin2gray = b ^ (b >> 1);
  endfunction

  function automatic logic [AW:0] gray2bin(input logic [AW:0] g);
    integer i;
    gray2bin[AW] = g[AW];
    for (i = AW - 1; i >= 0; i = i - 1) gray2bin[i] = gray2bin[i+1] ^ g[i];
  endfunction

  logic [WIDTH-1:0] mem[DEPTH];
  logic [AW:0] wr_bin_q, wr_gray_q, rd_gray_wsync, rd_bin_w;  // write clock domain
  logic [AW:0] rd_bin_q, rd_gray_q, wr_gray_rsync, wr_bin_r;  // read clock domain
  logic push, pop;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [AW:0] rd_gray_wmeta, wr_gray_rmeta;  // first synchronizer stages (formal only)
  /* verilator lint_on UNUSEDSIGNAL */

  // ---------------- write side ----------------

  p6_sync_2ff #(.WIDTH(AW + 1)) u_rd2wr (
      .clk  (wr_clk),
      .rst_n(wr_rst_n),
      .d_i  (rd_gray_q),
      .q_o  (rd_gray_wsync),
      .meta_o(rd_gray_wmeta)
  );

  assign rd_bin_w = gray2bin(rd_gray_wsync);
  assign wr_ready_o = (wr_bin_q - rd_bin_w) != (AW + 1)'(DEPTH);
  assign push = wr_valid_i && wr_ready_o;

  always_ff @(posedge wr_clk) begin
    if (push) mem[wr_bin_q[AW-1:0]] <= wr_data_i;
  end

  always_ff @(posedge wr_clk or negedge wr_rst_n) begin
    if (!wr_rst_n) begin
      wr_bin_q  <= '0;
      wr_gray_q <= '0;
    end else if (push) begin
      wr_bin_q  <= wr_bin_q + 1'b1;
      wr_gray_q <= bin2gray(wr_bin_q + 1'b1);
    end
  end

  // ---------------- read side ----------------

  p6_sync_2ff #(.WIDTH(AW + 1)) u_wr2rd (
      .clk  (rd_clk),
      .rst_n(rd_rst_n),
      .d_i  (wr_gray_q),
      .q_o  (wr_gray_rsync),
      .meta_o(wr_gray_rmeta)
  );

  assign wr_bin_r = gray2bin(wr_gray_rsync);
  assign rd_valid_o = wr_bin_r != rd_bin_q;
  assign pop = rd_valid_o && rd_ready_i;
  assign rd_data_o = mem[rd_bin_q[AW-1:0]];

  always_ff @(posedge rd_clk or negedge rd_rst_n) begin
    if (!rd_rst_n) begin
      rd_bin_q  <= '0;
      rd_gray_q <= '0;
    end else if (pop) begin
      rd_bin_q  <= rd_bin_q + 1'b1;
      rd_gray_q <= bin2gray(rd_bin_q + 1'b1);
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_fifo_async.sby, multiclock) ---
  // Both resets are applied together (every user makes them from one reset with p6_rst_sync), and each one ends with
  // its own clock, in any order.
  initial assume (!wr_rst_n && !rd_rst_n);
  (* gclk *) logic f_clk;
  logic f_wr_rst, f_rd_rst;
  initial {f_wr_rst, f_rd_rst} = 2'b00;
  always_ff @(posedge f_clk) begin
    f_wr_rst <= wr_rst_n;
    f_rd_rst <= rd_rst_n;
  end
  always_comb if ((f_wr_rst && !wr_rst_n) || (f_rd_rst && !rd_rst_n)) assume (!wr_rst_n && !rd_rst_n);

  // The real pointers never drift apart by more than DEPTH, and the read pointer never passes the
  // write pointer: the FIFO never overflows or underflows, whatever the clock ratio.
  always_comb begin
    if (wr_rst_n || rd_rst_n) begin
      assert ((wr_bin_q - rd_bin_q) <= (AW + 1)'(DEPTH));
      assert (wr_gray_q == bin2gray(wr_bin_q));
      assert (rd_gray_q == bin2gray(rd_bin_q));
      // Each side's view of the other pointer is old but safe:
      //   write side: rd_bin_w <= rd_bin_q <= wr_bin_q, and wr_bin_q - rd_bin_w <= DEPTH (no overflow)
      //   read side:  rd_bin_q <= wr_bin_r <= wr_bin_q (no underflow)
      assert ((wr_bin_q - rd_bin_w) <= (AW + 1)'(DEPTH));
      assert ((rd_bin_q - rd_bin_w) <= (wr_bin_q - rd_bin_w));
      assert ((wr_bin_r - rd_bin_q) <= (wr_bin_q - rd_bin_q));
      // Inside the synchronizers the first stage is newer than the second, older than the source:
      //   rd_bin_w <= gray2bin(rd_gray_wmeta) <= rd_bin_q
      //   wr_bin_r <= gray2bin(wr_gray_rmeta) <= wr_bin_q
      assert ((gray2bin(rd_gray_wmeta) - rd_bin_w) <= (rd_bin_q - rd_bin_w));
      assert ((gray2bin(wr_gray_rmeta) - wr_bin_r) <= (wr_bin_q - wr_bin_r));
    end
  end

  // Data: the word written at place f_n (chosen freely, modulo 2 * DEPTH) stays unchanged until it is read, and the read
  // side gets it at place f_n. The places are read one by one, so no word is lost, doubled or reordered.
  (* anyconst *) logic [AW:0] f_n;
  logic [WIDTH-1:0] f_word;
  always_ff @(posedge wr_clk) if (push && wr_bin_q == f_n) f_word <= wr_data_i;
  always_comb begin
    if (wr_rst_n || rd_rst_n) begin
      if ((AW + 1)'(f_n - rd_bin_q) < (AW + 1)'(wr_bin_q - rd_bin_q)) assert (mem[f_n[AW-1:0]] == f_word);
      if (rd_valid_o && rd_bin_q == f_n) assert (rd_data_o == f_word);
    end
  end

  // Not stuck: once a side has seen the other pointer, it says exactly what the FIFO holds.
  always_comb begin
    if (wr_rst_n && rd_bin_w == rd_bin_q) assert (wr_ready_o == ((AW + 1)'(wr_bin_q - rd_bin_q) != (AW + 1)'(DEPTH)));
    if (rd_rst_n && wr_bin_r == wr_bin_q) assert (rd_valid_o == (wr_bin_q != rd_bin_q));
  end

`ifdef P6_COVER
  // Full, empty, wrap-around, and a reset in the middle of traffic are possible.
  logic f_was_full;
  initial f_was_full = 1'b0;
  always_ff @(posedge wr_clk) if (wr_rst_n && wr_valid_i && !wr_ready_o) f_was_full <= 1'b1;
  always_comb begin
    cover (f_was_full && rd_rst_n && !rd_valid_o && rd_bin_q == (AW + 1)'(DEPTH));
    cover (f_was_full && !wr_rst_n);
    cover (wr_rst_n && !rd_rst_n);
  end
`endif
`endif

endmodule
