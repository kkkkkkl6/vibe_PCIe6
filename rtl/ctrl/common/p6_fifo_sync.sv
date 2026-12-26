// Synchronous FIFO, first-word fall-through, valid/ready on both sides.
//   Write side: data is taken when wr_valid_i && wr_ready_o (wr_ready_o = not full).
//   Read side:  rd_data_o is valid when rd_valid_o (not empty); it is removed when rd_ready_i.
// DEPTH must be a power of two.
module p6_fifo_sync #(
    parameter int unsigned WIDTH = 8,
    parameter int unsigned DEPTH = 4
) (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     wr_valid_i,
    output logic                     wr_ready_o,
    input  logic [        WIDTH-1:0] wr_data_i,
    output logic                     rd_valid_o,
    input  logic                     rd_ready_i,
    output logic [        WIDTH-1:0] rd_data_o,
    output logic [$clog2(DEPTH+1)-1:0] count_o
);

  localparam int unsigned AW = (DEPTH > 1) ? $clog2(DEPTH) : 1;

  if (DEPTH < 2 || (DEPTH & (DEPTH - 1)) != 0) begin : g_bad_depth
    $error("p6_fifo_sync: DEPTH must be a power of two >= 2");
  end

  logic [WIDTH-1:0] mem[DEPTH];
  logic [AW:0] wr_ptr_q, rd_ptr_q;  // one extra bit tells full from empty
  logic push, pop;

  assign wr_ready_o = (wr_ptr_q - rd_ptr_q) != (AW + 1)'(DEPTH);
  assign rd_valid_o = wr_ptr_q != rd_ptr_q;
  assign push = wr_valid_i && wr_ready_o;
  assign pop = rd_valid_o && rd_ready_i;
  assign rd_data_o = mem[rd_ptr_q[AW-1:0]];
  assign count_o = $bits(count_o)'(wr_ptr_q - rd_ptr_q);

  always_ff @(posedge clk) begin
    if (push) mem[wr_ptr_q[AW-1:0]] <= wr_data_i;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr_q <= '0;
      rd_ptr_q <= '0;
    end else begin
      if (push) wr_ptr_q <= wr_ptr_q + 1'b1;
      if (pop) rd_ptr_q <= rd_ptr_q + 1'b1;
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_fifo_sync.sby) ---
  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;
  initial assume (!rst_n);

  // Occupancy stays in range.
  always_comb if (rst_n) assert ((wr_ptr_q - rd_ptr_q) <= (AW + 1)'(DEPTH));

  // Data integrity: an arbitrary item, the f_n-th one written, comes out as the f_n-th one read,
  // unchanged. f_n and its data are free values chosen by the solver.
  (* anyconst *) logic [31:0] f_n;
  logic [31:0] f_wr_count, f_rd_count;
  logic [WIDTH-1:0] f_data;
  logic [AW:0] f_ptr;
  logic f_written;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_wr_count <= '0;
      f_rd_count <= '0;
      f_written  <= 1'b0;
    end else begin
      if (push) f_wr_count <= f_wr_count + 1;
      if (pop) f_rd_count <= f_rd_count + 1;
      if (push && f_wr_count == f_n) begin
        f_written <= 1'b1;
        f_data    <= wr_data_i;
        f_ptr     <= wr_ptr_q;
      end
    end
  end

  always_comb begin
    if (rst_n) begin
      // Counters and pointers agree.
      assert (wr_ptr_q == f_wr_count[AW:0]);
      assert (rd_ptr_q == f_rd_count[AW:0]);
      assert (f_rd_count <= f_wr_count);
      assert (f_wr_count - f_rd_count <= DEPTH);
      assert (f_written == (f_wr_count > f_n));
      // While the tracked item is inside the FIFO, its memory slot still holds it.
      if (f_written && f_rd_count <= f_n) begin
        assert (f_ptr == f_n[AW:0]);
        assert (mem[f_ptr[AW-1:0]] == f_data);
      end
      // When it is at the head, the output shows it.
      if (f_written && f_rd_count == f_n) assert (rd_valid_o && rd_data_o == f_data);
    end
  end

  // Keep the counters from wrapping during the proof.
  always_comb if (rst_n) assume (f_wr_count < 32'hFFFF_FF00);

  // Not stuck, and the count is right: ready unless DEPTH items are stored, valid unless none is.
  always_comb begin
    if (rst_n) begin
      assert (wr_ready_o == (f_wr_count - f_rd_count != DEPTH));
      assert (rd_valid_o == (f_wr_count != f_rd_count));
      assert (32'(count_o) == f_wr_count - f_rd_count);
    end
  end
`endif

endmodule
