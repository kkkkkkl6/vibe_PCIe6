// Scrambler / descrambler for one Lane, NBYTES bytes per clock (they are the same operation).
//   GEN3 = 0: 2.5/5 GT/s, G(X) = X^16+X^5+X^4+X^3+1, seed FFFFh          (PCIe 6.0 §4.2.1.3)
//   GEN3 = 1: 8 GT/s and above incl. 1b/1b, G(X) = X^23+X^21+X^16+X^8+X^5+X^2+1,
//             seed per Lane number (seed_i)                              (§4.2.2.4)
// Byte 0 is first in time (low bits). Bits are scrambled LSB first. The LFSR is the serial Galois
// form from the polynomial, unrolled 8 steps per byte (same as refmodel/scrambler.py).
// Per byte the caller says what the protocol rules require:
//   scramble_i: XOR the byte with the LFSR output (0 for K symbols and unscrambled OS symbols)
//   advance_i:  advance the LFSR 8 steps (0 for SKP)
//   init_i:     reload the seed after this byte (after COM at 2.5/5 GT/s, after EIEOS at 8 GT/s+)
// load_i reloads the seed before this clock's bytes. data_o is combinational.
module p6_scrambler #(
    parameter int unsigned NBYTES = 4,
    parameter bit          GEN3   = 1'b1
) (
    input  logic                clk,
    input  logic                rst_n,
    /* verilator lint_off UNUSEDSIGNAL */  // not used when GEN3 = 0 (fixed seed FFFFh)
    input  logic [        22:0] seed_i,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic                load_i,
    input  logic                valid_i,
    input  logic [8*NBYTES-1:0] data_i,
    input  logic [  NBYTES-1:0] scramble_i,
    input  logic [  NBYTES-1:0] advance_i,
    input  logic [  NBYTES-1:0] init_i,
    output logic [8*NBYTES-1:0] data_o,
    output logic [         22:0] lfsr_o   // LFSR value before this clock's bytes (SKP PHY payload)
);

  localparam int unsigned W = GEN3 ? 23 : 16;
  localparam logic [W-1:0] TAPS = GEN3 ? W'((1 << 21) | (1 << 16) | (1 << 8) | (1 << 5) | (1 << 2) | 1)
                                       : W'((1 << 5) | (1 << 4) | (1 << 3) | 1);

  logic [W-1:0] lfsr_q, lfsr_d, seed;

  assign seed = GEN3 ? seed_i[W-1:0] : W'(16'hFFFF);

  // One serial step: output the top stage, shift up, feed it back into the tap stages and D0.
  function automatic logic [W-1:0] step(input logic [W-1:0] s);
    step = (s << 1) ^ (s[W-1] ? TAPS : '0);
  endfunction

  always_comb begin
    logic [W-1:0] s;
    logic [7:0] ks;
    s = load_i ? seed : lfsr_q;
    for (int b = 0; b < int'(NBYTES); b++) begin
      logic [W-1:0] t;
      t = s;
      for (int k = 0; k < 8; k++) begin
        ks[k] = t[W-1];
        t = step(t);
      end
      data_o[8*b+:8] = scramble_i[b] ? (data_i[8*b+:8] ^ ks) : data_i[8*b+:8];
      if (advance_i[b]) s = t;
      if (init_i[b]) s = seed;
    end
    lfsr_d = s;
  end

  assign lfsr_o = 23'(load_i ? seed : lfsr_q);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lfsr_q <= GEN3 ? '0 : W'(16'hFFFF);
    else if (valid_i) lfsr_q <= lfsr_d;
    else if (load_i) lfsr_q <= seed;
  end

endmodule
