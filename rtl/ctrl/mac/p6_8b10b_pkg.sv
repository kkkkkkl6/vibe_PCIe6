// 8b/10b code (PCIe 6.0 §4.2.1.1, Appendix B). Shared by p6_enc_8b10b and p6_dec_8b10b.
//
// Symbol bit order: code[0] = 'a' (sent first) ... code[9] = 'j', as on a PIPE 10-bit slice.
// Inside this package sub-blocks are written in the spec's column order (abcdei, fghj) with 'a'
// as the MSB of the literal, then reversed when the 10-bit symbol is assembled.
// Running disparity: rd = 0 means RD-, rd = 1 means RD+.
package p6_8b10b_pkg;
  // A package exports parameters that not every user needs.
  // verilator lint_off UNUSEDPARAM

  // 5b/6b code for RD- (abcdei, 'a' = MSB).
  function automatic logic [5:0] six_neg(input logic [4:0] x);
    case (x)
      5'd0: six_neg = 6'b100111;   5'd1: six_neg = 6'b011101;   5'd2: six_neg = 6'b101101;
      5'd3: six_neg = 6'b110001;   5'd4: six_neg = 6'b110101;   5'd5: six_neg = 6'b101001;
      5'd6: six_neg = 6'b011001;   5'd7: six_neg = 6'b111000;   5'd8: six_neg = 6'b111001;
      5'd9: six_neg = 6'b100101;   5'd10: six_neg = 6'b010101;  5'd11: six_neg = 6'b110100;
      5'd12: six_neg = 6'b001101;  5'd13: six_neg = 6'b101100;  5'd14: six_neg = 6'b011100;
      5'd15: six_neg = 6'b010111;  5'd16: six_neg = 6'b011011;  5'd17: six_neg = 6'b100011;
      5'd18: six_neg = 6'b010011;  5'd19: six_neg = 6'b110010;  5'd20: six_neg = 6'b001011;
      5'd21: six_neg = 6'b101010;  5'd22: six_neg = 6'b011010;  5'd23: six_neg = 6'b111010;
      5'd24: six_neg = 6'b110011;  5'd25: six_neg = 6'b100110;  5'd26: six_neg = 6'b010110;
      5'd27: six_neg = 6'b110110;  5'd28: six_neg = 6'b001110;  5'd29: six_neg = 6'b101110;
      5'd30: six_neg = 6'b011110;  default: six_neg = 6'b101011;  // 31
    endcase
  endfunction

  // 3b/4b code for RD- (fghj, 'f' = MSB): data D.x.y (primary P7 for y = 7).
  function automatic logic [3:0] four_d_neg(input logic [2:0] y);
    case (y)
      3'd0: four_d_neg = 4'b1011;  3'd1: four_d_neg = 4'b1001;  3'd2: four_d_neg = 4'b0101;
      3'd3: four_d_neg = 4'b1100;  3'd4: four_d_neg = 4'b1101;  3'd5: four_d_neg = 4'b1010;
      3'd6: four_d_neg = 4'b0110;  default: four_d_neg = 4'b1110;
    endcase
  endfunction

  // 3b/4b code for RD- for K28.y.
  function automatic logic [3:0] four_k28_neg(input logic [2:0] y);
    case (y)
      3'd0: four_k28_neg = 4'b1011;  3'd1: four_k28_neg = 4'b0110;  3'd2: four_k28_neg = 4'b1010;
      3'd3: four_k28_neg = 4'b1100;  3'd4: four_k28_neg = 4'b1101;  3'd5: four_k28_neg = 4'b0101;
      3'd6: four_k28_neg = 4'b1001;  default: four_k28_neg = 4'b0111;
    endcase
  endfunction

  localparam logic [5:0] SIX_K28_NEG = 6'b001111;
  localparam logic [3:0] FOUR_A7_NEG = 4'b0111;

  function automatic logic unbalanced6(input logic [5:0] c);
    unbalanced6 = ($countones(c) != 3);
  endfunction

  function automatic logic unbalanced4(input logic [3:0] c);
    unbalanced4 = ($countones(c) != 2);
  endfunction

  // Running disparity after a sub-block: unchanged if balanced, else set by the sub-block.
  function automatic logic rd_after6(input logic [5:0] c, input logic rd);
    rd_after6 = unbalanced6(c) ? ($countones(c) > 3) : rd;
  endfunction

  function automatic logic rd_after4(input logic [3:0] c, input logic rd);
    rd_after4 = unbalanced4(c) ? ($countones(c) > 2) : rd;
  endfunction

  // 6b sub-block for data byte x (or K28 when k28) at disparity rd.
  // The RD+ code is the complement of the RD- code when that one is unbalanced, and for D.7.
  function automatic logic [5:0] six_code(input logic [4:0] x, input logic k28, input logic rd);
    logic [5:0] n;
    n = k28 ? SIX_K28_NEG : six_neg(x);
    six_code = (rd && (unbalanced6(n) || (!k28 && x == 5'd7))) ? ~n : n;
  endfunction

  // Is the alternate D.x.A7 used instead of D.x.P7 (to avoid five equal bits in a row)?
  function automatic logic use_a7(input logic [4:0] x, input logic rd);
    use_a7 = rd ? (x == 5'd11 || x == 5'd13 || x == 5'd14) : (x == 5'd17 || x == 5'd18 || x == 5'd20);
  endfunction

  // 4b sub-block. kind: 0 = data, 1 = K28.y, 2 = K.x.7 (K23/27/29/30.7).
  function automatic logic [3:0] four_code(input logic [4:0] x, input logic [2:0] y, input logic [1:0] kind,
                                           input logic rd);
    logic [3:0] n;
    logic cmp;
    if (kind == 2'd1) begin
      n = four_k28_neg(y);
      cmp = 1'b1;  // K28 4b codes are always complemented for RD+
    end else if (kind == 2'd2 || (y == 3'd7 && use_a7(x, rd))) begin
      n = FOUR_A7_NEG;
      cmp = 1'b1;
    end else begin
      n = four_d_neg(y);
      cmp = unbalanced4(n) || y == 3'd3;
    end
    four_code = (rd && cmp) ? ~n : n;
  endfunction

  function automatic logic [9:0] rev10(input logic [9:0] v);
    for (int i = 0; i < 10; i++) rev10[i] = v[9-i];
  endfunction

  function automatic logic is_k_code(input logic [7:0] b);
    is_k_code = (b[4:0] == 5'd28) ||
                (b[7:5] == 3'd7 && (b[4:0] == 5'd23 || b[4:0] == 5'd27 || b[4:0] == 5'd29 || b[4:0] == 5'd30));
  endfunction

  typedef struct packed {
    logic [9:0] code;  // code[0] = 'a'
    logic       rd;    // running disparity after this symbol
  } enc_t;

  // Encode one byte. An invalid K byte is encoded as data (the caller must not send it).
  function automatic enc_t encode(input logic [7:0] b, input logic k, input logic rd);
    logic [4:0] x;
    logic [2:0] y;
    logic k28, kx7;
    logic [5:0] s6;
    logic [3:0] s4;
    logic rd1;
    x = b[4:0];
    y = b[7:5];
    k28 = k && x == 5'd28;
    kx7 = k && !k28 && is_k_code(b);
    s6 = six_code(x, k28, rd);
    rd1 = rd_after6(s6, rd);
    s4 = four_code(x, y, k28 ? 2'd1 : (kx7 ? 2'd2 : 2'd0), rd1);
    encode.code = rev10({s6, s4});
    encode.rd = rd_after4(s4, rd1);
  endfunction

  typedef struct packed {
    logic [7:0] data;
    logic       k;
    logic       valid;  // the code is a legal symbol for this running disparity
    logic       rd;     // running disparity after this symbol
  } dec_t;

  // Decode one symbol at disparity rd, sub-block by sub-block, against the encoder's own tables.
  function automatic dec_t decode(input logic [9:0] code, input logic rd);
    logic [9:0] c;
    logic [5:0] s6;
    logic [3:0] s4;
    logic rd1, x_ok, k28, y_ok, ky_ok, kx7;
    logic [4:0] x;
    logic [2:0] y, ky;
    c = rev10(code);
    s6 = c[9:4];
    s4 = c[3:0];
    rd1 = rd_after6(s6, rd);
    x = '0;
    x_ok = 1'b0;
    for (int i = 0; i < 32; i++) begin
      if (six_code(5'(i), 1'b0, rd) == s6) begin
        x = 5'(i);
        x_ok = 1'b1;
      end
    end
    k28 = (six_code(5'd0, 1'b1, rd) == s6);
    y = '0;
    y_ok = 1'b0;
    ky = '0;
    ky_ok = 1'b0;
    for (int j = 0; j < 8; j++) begin
      if (x_ok && four_code(x, 3'(j), 2'd0, rd1) == s4) begin
        y = 3'(j);
        y_ok = 1'b1;
      end
      if (k28 && four_code(5'd28, 3'(j), 2'd1, rd1) == s4) begin
        ky = 3'(j);
        ky_ok = 1'b1;
      end
    end
    kx7 = x_ok && (x == 5'd23 || x == 5'd27 || x == 5'd29 || x == 5'd30) &&
          four_code(x, 3'd7, 2'd2, rd1) == s4;
    decode.rd = rd_after4(s4, rd1);
    if (k28 && ky_ok) begin
      decode.data = {ky, 5'd28};
      decode.k = 1'b1;
      decode.valid = 1'b1;
    end else if (kx7) begin
      decode.data = {3'd7, x};
      decode.k = 1'b1;
      decode.valid = 1'b1;
    end else begin
      decode.data = {y, x};
      decode.k = 1'b0;
      decode.valid = x_ok && y_ok;
    end
  endfunction

  // verilator lint_on UNUSEDPARAM
endpackage : p6_8b10b_pkg
