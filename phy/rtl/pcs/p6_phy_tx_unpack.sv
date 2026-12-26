// Second half of the TX gearbox: words from PIPE (64 or 80 bits) to blocks of 32 symbols, one clock domain.
//   A word is 4 or 5 units of 16 bits (five_i), a block is 2 units in NRZ (1 bit per symbol) or 4 units in PAM4
//   (2 bits per symbol, pam4_i). Bit 0 is first in time on both sides (PIPE Table 6-1).
//   Each 4 bits carry one Electrical Idle flag.
// The two sides run at the same average rate, from one PLL. Blocks start START_WAIT clocks after the first word, so
// that a late word (synchronizer in the FIFO before this block) never leaves a hole. If words stop, underflow_o
// pulses, valid_o goes low, and the block starts again with the next word.
// pam4_i and five_i may change only in reset.
module p6_phy_tx_unpack #(
    parameter int unsigned START_WAIT = 3
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pam4_i,
    input  logic        five_i,

    input  logic        word_valid_i,
    output logic        word_ready_o,
    input  logic [79:0] word_i,
    input  logic [19:0] word_idle_i,

    output logic        valid_o,
    output logic [63:0] bits_o,        // NRZ: [31:0]
    output logic [31:0] idle_o,        // per symbol
    output logic        underflow_o
);

  localparam int unsigned UNITS = 9;  // up to 4 units left over, plus a word of 5
  localparam int unsigned UW = 20;    // {idle[3:0], bits[15:0]}

  logic [UNITS*UW-1:0] buf_q, buf_shift, buf_d, word_units;
  logic [3:0] cnt_q, cnt_left, cnt_d, n_out, n_in;
  logic [1:0] wait_q;
  logic run_q, take, push;

  assign n_out = pam4_i ? 4'd4 : 4'd2;
  assign n_in  = five_i ? 4'd5 : 4'd4;
  assign take  = run_q && cnt_q >= n_out;
  assign cnt_left = take ? cnt_q - n_out : cnt_q;
  assign word_ready_o = cnt_left + n_in <= 4'(UNITS);
  assign push  = word_valid_i && word_ready_o;
  assign cnt_d = push ? cnt_left + n_in : cnt_left;

  always_comb begin
    word_units = '0;
    for (int u = 0; u < 5; u++) begin
      if (u < 4 || five_i) word_units[u*UW+:UW] = {word_idle_i[4*u+:4], word_i[16*u+:16]};
    end
    buf_shift = !take ? buf_q : pam4_i ? buf_q >> (4 * UW) : buf_q >> (2 * UW);
    buf_d = push ? buf_shift | (word_units << (UW * cnt_left)) : buf_shift;   // free units are 0
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      buf_q       <= '0;
      cnt_q       <= '0;
      wait_q      <= '0;
      run_q       <= 1'b0;
      valid_o     <= 1'b0;
      underflow_o <= 1'b0;
      bits_o      <= '0;
      idle_o      <= '1;
    end else begin
      buf_q       <= buf_d;
      cnt_q       <= cnt_d;
      valid_o     <= take;
      underflow_o <= run_q && !take;
      if (run_q) begin
        run_q  <= take;
        wait_q <= '0;
      end else if (cnt_q >= n_out) begin
        wait_q <= wait_q + 1'b1;
        run_q  <= 32'(wait_q) + 1 == START_WAIT;
      end
      for (int u = 0; u < 4; u++) bits_o[16*u+:16] <= buf_q[u*UW+:16];
      for (int s = 0; s < 32; s++) begin
        idle_o[s] <= !take || (pam4_i ? buf_q[(s/8)*UW+16+(s%8)/2] : buf_q[(s/16)*UW+16+(s%16)/4]);
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_tx_unpack.sby) ---
  // The mode is stable outside reset; PAM4 words are 64 bits (Table in phy_arch.md §4).
  logic f_past, f_pam4, f_five;
  initial f_past = 1'b0;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_pam4 <= pam4_i;
    f_five <= five_i;
    if (f_past) assume (!rst_n || (pam4_i == f_pam4 && five_i == f_five));
  end
  always_comb if (!f_past) assume (!rst_n);          // starts in reset
  always_comb assume (!(pam4_i && five_i));

  // Follow one unit, chosen freely: number f_n of all units written. It must come out as number f_n.
  // (Registers that hold a free start value: read_slang does not keep the anyconst attribute.)
  logic [7:0] f_n;
  logic [UW-1:0] f_unit;
  always_ff @(posedge clk) begin
    f_n    <= f_n;
    f_unit <= f_unit;
  end
  logic [7:0] f_wr, f_rd;             // units written and read, modulo 256
  logic [7:0] f_pos, f_in;
  assign f_pos = f_n - f_rd;          // place of the unit in the buffer
  assign f_in  = f_n - f_wr;          // place of the unit in the word being written
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_wr <= '0;
      f_rd <= '0;
    end else begin
      if (push) f_wr <= f_wr + 8'(n_in);
      if (take) f_rd <= f_rd + 8'(n_out);
    end
  end
  always_comb if (push && f_in < 8'(n_in)) assume (word_units[f_in[2:0]*UW+:UW] == f_unit);

  always_comb begin
    if (rst_n) begin
      assert (cnt_q <= 4'(UNITS));
      assert (8'(f_wr - f_rd) == 8'(cnt_q));
      if (f_pos < 8'(cnt_q)) assert (buf_q[f_pos[3:0]*UW+:UW] == f_unit);
      assert ((buf_q >> (UW * cnt_q)) == '0);
      if (run_q) assert (wait_q == '0 || 32'(wait_q) == START_WAIT);
      if (!run_q) assert (32'(wait_q) < START_WAIT);
    end
  end
  // What leaves is the front of the buffer.
  logic f_out;
  logic [1:0] f_slot;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_out <= 1'b0;
    else f_out <= take && f_pos < 8'(n_out);
  end
  always_ff @(posedge clk) f_slot <= f_pos[1:0];
  always_comb begin
    if (rst_n && f_out) begin
      assert (valid_o && bits_o[f_slot*16+:16] == f_unit[15:0]);
      if (pam4_i) assert (idle_o[f_slot*8+:8] == {{2{f_unit[19]}}, {2{f_unit[18]}}, {2{f_unit[17]}}, {2{f_unit[16]}}});
      else assert (idle_o[f_slot[0]*16+:16] == {{4{f_unit[19]}}, {4{f_unit[18]}}, {4{f_unit[17]}}, {4{f_unit[16]}}});
    end
    if (rst_n && !valid_o) assert (idle_o == '1);
  end

  // Not stuck: once started a block goes out in every clock in which enough units are stored, and only a missing one
  // is an
  // underflow; the start comes START_WAIT clocks after enough units are there; a word is taken whenever it fits.
  logic f_run, f_en;
  logic [1:0] f_w;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_run <= 1'b0;
      f_en  <= 1'b0;
      f_w   <= '0;
    end else begin
      f_run <= run_q;
      f_en  <= 8'(f_wr - f_rd) >= 8'(n_out);
      f_w   <= wait_q;
    end
  end
  always_comb begin
    if (rst_n) begin
      assert (valid_o == (f_run && f_en) && underflow_o == (f_run && !f_en));
      assert (run_q == (f_run ? f_en : f_en && 32'(f_w) + 1 == START_WAIT));
      if (!f_run && f_en && !run_q) assert (wait_q == f_w + 2'd1);
      if (8'(f_wr - f_rd) + 8'(n_in) <= 8'(UNITS)) assert (word_ready_o);
    end
  end
`endif

endmodule
