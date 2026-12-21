// Bit-level symbol lock for one lane (§4.2.1.1, PIPE SerDes architecture: the PHY delivers raw,
// unaligned bits). Takes 80-bit words (bit 0 first on the wire), finds a comma (first 7 bits of
// K28.5: 0011111 or 1100000) and from then on cuts the stream into 10-bit symbols at that offset.
// The comma ends up in symbol 0 of the first word after lock. One word of latency.
//   invert_i:  lane polarity inversion (§4.2.5.5), applied before the search
//   unlock_i:  drop lock (too many 8b/10b errors, polarity change)
//   idle_i:    this word is Electrical Idle: drop lock
//   off_o:     bit offset of code_o in {current word, previous word} (code_o starts at bit off_o
//              of the previous word); used to time-stamp symbols for lane deskew
module p6_rx_align (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic        idle_i,
    input  logic [79:0] bits_i,
    input  logic        invert_i,
    input  logic        unlock_i,
    output logic        valid_o,
    output logic [79:0] code_o,     // 8 symbols, symbol j = code_o[10*j +: 10]
    output logic [ 6:0] off_o,
    output logic        locked_o
);

  localparam logic [6:0] COMMA_N = 7'b1111100;  // bits a..g = 0011111 (bit 0 = a)
  localparam logic [6:0] COMMA_P = 7'b0000011;  // bits a..g = 1100000

  logic [79:0] prev_q, cur;
  logic [159:0] cat;
  logic locked_q;
  logic [6:0] off_q, found_off;
  logic found;

  assign cur = invert_i ? ~bits_i : bits_i;
  assign cat = {cur, prev_q};  // earlier bits in the low half

  always_comb begin
    found = 1'b0;
    found_off = '0;
    for (int k = 79; k >= 0; k--) begin  // lowest offset wins
      if (cat[k+:7] == COMMA_N || cat[k+:7] == COMMA_P) begin
        found = 1'b1;
        found_off = 7'(k);
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_q   <= '0;
      locked_q <= 1'b0;
      off_q    <= '0;
      valid_o  <= 1'b0;
      code_o   <= '0;
      off_o    <= '0;
    end else begin
      valid_o <= 1'b0;
      if (unlock_i) locked_q <= 1'b0;
      if (valid_i) begin
        prev_q <= cur;
        if (idle_i) begin
          locked_q <= 1'b0;
        end else if (locked_q && !unlock_i) begin
          valid_o <= 1'b1;
          code_o  <= cat[8'(off_q)+:80];
          off_o   <= off_q;
        end else if (found) begin
          locked_q <= 1'b1;
          off_q    <= found_off;
          valid_o  <= 1'b1;
          code_o   <= cat[8'(found_off)+:80];
          off_o    <= found_off;
        end
      end
    end
  end

  assign locked_o = locked_q;

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_mac_ctrl.sby) ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  always_comb begin
    if (rst_n) begin
      if (locked_q) assert (off_q <= 7'd79);  // the 80-bit window stays inside {current, previous}
      if (found) assert (found_off <= 7'd79 && cat[found_off+:7] inside {COMMA_N, COMMA_P});
    end
  end
`endif

endmodule
