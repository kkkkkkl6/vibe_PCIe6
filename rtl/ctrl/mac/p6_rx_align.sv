// Bit-level symbol lock for one lane (§4.2.1.1, PIPE SerDes architecture: the PHY delivers raw,
// unaligned bits). Takes 80-bit words (bit 0 first on the wire), finds a comma (first 7 bits of
// K28.5: 0011111 or 1100000) and from then on cuts the stream into 10-bit symbols at that offset.
// The comma ends up in symbol 0 of the first word after lock. One word of latency.
// A lock taken on a false comma (noise before the signal is good) can last forever: a TS1 read at a wrong
// bit position may give valid codes only. In a good stream a comma is always at a symbol boundary, so two
// commas in a row at the same wrong position, with none at a boundary between them, drop the lock. One
// alone does not: a bit error can make it.
//   invert_i:  lane polarity inversion (§4.2.5.5), applied before the search
//   unlock_i:  drop lock (too many 8b/10b errors, polarity change)
//   idle_i:    this word is Electrical Idle: drop lock
//   eios_o:    found here, before the 8b/10b decoder: Electrical Idle follows it and empties the pipeline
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
    output logic        eios_o,     // pulse: an EIOS (COM and at least two of its three IDL, §4.2.5.3)
    output logic        locked_o
);

  localparam logic [6:0] COMMA_N = 7'b1111100;  // bits a..g = 0011111 (bit 0 = a)
  localparam logic [6:0] COMMA_P = 7'b0000011;  // bits a..g = 1100000

  logic [79:0] prev_q, cur;
  logic [159:0] cat;
  logic locked_q;
  logic [6:0] off_q, found_off;
  logic found;
  logic [3:0] phase_q, found_ph;  // offset mod 10
  logic at_sym, off_sym;          // commas in this word: at a symbol boundary / elsewhere
  logic [3:0] off_ph;             // position of the first one elsewhere
  logic mis_q;                    // one was seen since the last good comma
  logic [3:0] mis_ph_q;
  logic wrong;

  assign cur = invert_i ? ~bits_i : bits_i;
  assign cat = {cur, prev_q};  // earlier bits in the low half

  always_comb begin
    found = 1'b0;
    found_off = '0;
    found_ph = '0;
    at_sym = 1'b0;
    off_sym = 1'b0;
    off_ph = '0;
    for (int k = 79; k >= 0; k--) begin  // lowest offset wins
      if (cat[k+:7] == COMMA_N || cat[k+:7] == COMMA_P) begin
        found = 1'b1;
        found_off = 7'(k);
        found_ph = 4'(k % 10);
        if (phase_q == 4'(k % 10)) at_sym = 1'b1;
        else begin
          off_sym = 1'b1;
          off_ph = 4'(k % 10);
        end
      end
    end
  end
  // EIOS (Table 4-31): K28.5 K28.3 K28.3 K28.3. Each of these codes turns the running disparity round
  localparam logic [9:0] COM_N = 10'h17C, IDL_N = 10'h33C;  // RD-, bit 0 = a
  logic eios;
  always_comb begin
    eios = 1'b0;
    for (int k = 0; k < 80; k++) begin
      logic c, inv;
      logic [2:0] idl;
      inv = cat[k+:10] == ~COM_N;
      c = inv || cat[k+:10] == COM_N;
      for (int i = 0; i < 3; i++) idl[i] = cat[k+10*(i+1)+:10] == ((inv ^ (i != 1)) ? ~IDL_N : IDL_N);
      if (c && phase_q == 4'(k % 10) && (&idl[1:0] || &idl[2:1] || (idl[0] && idl[2]))) eios = 1'b1;
    end
  end

  assign wrong = off_sym && !at_sym && mis_q && mis_ph_q == off_ph;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_q   <= '0;
      locked_q <= 1'b0;
      off_q    <= '0;
      phase_q  <= '0;
      mis_q    <= 1'b0;
      mis_ph_q <= '0;
      valid_o  <= 1'b0;
      eios_o   <= 1'b0;
      code_o   <= '0;
      off_o    <= '0;
    end else begin
      valid_o <= 1'b0;
      eios_o  <= valid_i && locked_q && eios;
      if (unlock_i) locked_q <= 1'b0;
      if (!locked_q || unlock_i) mis_q <= 1'b0;
      if (valid_i) begin
        prev_q <= cur;
        if (idle_i) begin
          locked_q <= 1'b0;
        end else if (locked_q && !unlock_i && wrong) begin
          locked_q <= 1'b0;
        end else if (locked_q && !unlock_i) begin
          if (at_sym) mis_q <= 1'b0;
          else if (off_sym) begin
            mis_q    <= 1'b1;
            mis_ph_q <= off_ph;
          end
          valid_o <= 1'b1;
          code_o  <= cat[8'(off_q)+:80];
          off_o   <= off_q;
        end else if (found) begin
          locked_q <= 1'b1;
          off_q    <= found_off;
          phase_q  <= found_ph;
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
      if (locked_q) assert (phase_q == 4'(off_q % 7'd10));
      if (locked_q) assert (off_q <= 7'd79);  // the 80-bit window stays inside {current, previous}
      if (found) assert (found_off <= 7'd79 && cat[found_off+:7] inside {COMMA_N, COMMA_P});
    end
  end
`endif

endmodule
