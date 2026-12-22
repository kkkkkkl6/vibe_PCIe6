// Receive data after deskew (§4.2.1.3 scrambling, §4.2.3 flit byte order, §4.2.7.3.6 IDLE Flits):
//   * descrambles data words (one LFSR for the Link: all lanes are in step after deskew);
//   * Flit Mode: puts the bytes of each word back in flit order (flit byte k comes from logical
//     lane k mod width), collects 256 bytes and hands the flit up (flit_o, flit_valid_o). A flit
//     starts after an Ordered Set; an Ordered Set in the middle of a flit is reported (cut_o).
//     Flits are also classified as IDLE or not for the LTSSM (Configuration.Idle -> L0).
//   * plain_i = 1 (32 and 64 GT/s): the words are descrambled already, Ordered Sets have the K flag
//     and SKP Ordered Sets are not in the stream.
//   * Non-Flit Mode: reports words of Idle data (00h on all lanes).
module p6_rx_data
  import p6_mac_pkg::*;
#(
    parameter int unsigned NL = 4
) (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     valid_i,
    input  sym_t       [NL-1:0][7:0] word_i,
    input  logic                     skp_i,
    input  logic                     plain_i,
    input  logic       [NL-1:0]      mask_i,
    input  logic       [NL-1:0][3:0] logical_i,   // logical lane of each physical lane
    input  logic       [     2:0]    wlog2_i,     // Link width = 1 << wlog2_i
    input  logic                     flit_mode_i,
    input  logic       [8*14-1:0]    idle_tail_i,
    output logic       [8*256-1:0]   flit_o,      // received flit (descrambled), byte k = bits [8k+7:8k]
    output logic                     flit_valid_o,
    output logic                     idle_flit_o, // pulse: the flit was an IDLE Flit
    output logic                     bad_flit_o,  // pulse: a flit that is not an IDLE Flit
    output logic                     cut_o,       // pulse: an Ordered Set cut a flit short
    output logic                     idle_word_o, // pulse: a word of Idle data (Non-Flit Mode)
    output logic                     data_err_o   // pulse: non-idle data in Non-Flit Mode
);

  // ---- word type, from the first configured lane
  sym_t [7:0] w0;
  always_comb begin
    w0 = '0;
    for (int l = NL - 1; l >= 0; l--) if (mask_i[l]) w0 = word_i[l];
  end

  logic prev_marker_q;  // the previous word was the first word of a TS
  logic in_os, data_word;
  logic [7:0] init, adv;

  always_comb begin
    in_os = prev_marker_q && !plain_i;
    for (int b = 0; b < 8; b++) if (w0[b].k) in_os = 1'b1;
    for (int b = 0; b < 8; b++) begin
      init[b] = is_k(w0[b], K_COM);       // COM: the LFSR is initialized after it
      adv[b]  = !is_k(w0[b], K_SKP);      // every symbol but SKP advances it
    end
    data_word = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      for (int b = 0; b < 8; b++) if (mask_i[l] && !is_d(word_i[l][b])) data_word = 1'b0;
    end
    data_word = data_word && !in_os;
  end

  logic [63:0] ks;
  /* verilator lint_off PINCONNECTEMPTY */  // the LFSR value is only used at 64 GT/s
  p6_scrambler #(
      .NBYTES(8),
      .GEN3  (1'b0)
  ) u_lfsr (
      .clk       (clk),
      .rst_n     (rst_n),
      .seed_i    ('0),
      .load_i    (valid_i && skp_i),  // a removed SKP Ordered Set: COM reset the LFSR, SKPs did not move it
      .valid_i   (valid_i),
      .data_i    ('0),
      .scramble_i('1),
      .advance_i (adv),
      .init_i    (init),
      .data_o    (ks),
      .lfsr_o    ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- this word's bytes in flit order: byte b * width + l comes from logical lane l, symbol b
  localparam int unsigned IW = 3 + $clog2(NL);
  logic [64*NL-1:0] chunk;
  logic all_zero;
  always_comb begin
    chunk = '0;
    all_zero = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      for (int b = 0; b < 8; b++) begin
        logic [7:0] got;
        got = word_i[l][b].d ^ (plain_i ? 8'h00 : ks[8*b+:8]);
        if (mask_i[l]) chunk[8*IW'((b<<wlog2_i)+32'(logical_i[l]))+:8] = got;
        if (mask_i[l] && got != 8'h00) all_zero = 1'b0;
      end
    end
  end

  // ---- flit assembly: shift down by one word, new bytes at the top
  logic [4:0] fw_q;  // word index inside the current flit
  logic [5:0] flit_words;
  logic [8*256-1:0] asm_d;
  logic [8*256-1:64] asm_q;  // the lowest word is complete only together with the last one
  logic last;
  assign flit_words = 6'd32 >> wlog2_i;
  assign last = 6'(fw_q) == flit_words - 6'd1;
  logic [$clog2(NL):0][8*256-1:0] asm_w;  // for each Link width
  for (genvar w = 0; w <= $clog2(NL); w++) begin : g_asm
    assign asm_w[w] = {chunk[(64<<w)-1:0], asm_q[8*256-1:64<<w]};
  end
  always_comb begin
    asm_d = asm_w[0];
    for (int w = 1; w <= $clog2(NL); w++) if (wlog2_i == 3'(w)) asm_d = asm_w[w];
  end

  logic is_idle;
  assign is_idle = asm_d[0+:8*242] == '0 && asm_d[8*242+:8*14] == idle_tail_i;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_marker_q <= 1'b0;
      fw_q          <= '0;
      asm_q         <= '0;
      flit_o        <= '0;
      flit_valid_o  <= 1'b0;
      idle_flit_o   <= 1'b0;
      bad_flit_o    <= 1'b0;
      cut_o         <= 1'b0;
      idle_word_o   <= 1'b0;
      data_err_o    <= 1'b0;
    end else begin
      flit_valid_o <= 1'b0;
      idle_flit_o  <= 1'b0;
      bad_flit_o   <= 1'b0;
      cut_o        <= 1'b0;
      idle_word_o  <= 1'b0;
      data_err_o   <= 1'b0;
      if (valid_i) begin
        // first word of a TS1/TS2: COM followed by a Link number, not by SKP or IDL
        prev_marker_q <= is_k(w0[0], K_COM) && !is_k(w0[1], K_SKP) && !is_k(w0[1], K_IDL);
        if ((!data_word || skp_i) && fw_q != 0) begin
          cut_o <= flit_mode_i;  // an Ordered Set in the middle of a flit
          fw_q  <= '0;
        end
        if (data_word) begin
          if (flit_mode_i) begin
            asm_q <= asm_d[8*256-1:64];
            if (!skp_i && last) begin
              fw_q         <= '0;
              flit_o       <= asm_d;
              flit_valid_o <= 1'b1;
              idle_flit_o  <= is_idle;
              bad_flit_o   <= !is_idle;
            end else begin
              fw_q <= (skp_i ? 5'd0 : fw_q) + 5'd1;
            end
          end else begin
            idle_word_o <= all_zero;
            data_err_o  <= !all_zero;
          end
        end
      end
    end
  end

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_mac_ctrl.sby): flit word counter ---
  logic f_past = 1'b0;
  always_ff @(posedge clk) f_past <= 1'b1;
  always_comb if (!f_past) assume (!rst_n);
  logic [2:0] f_w;
  always_ff @(posedge clk) f_w <= f_w;  // width: constant while a flit is being collected
  always_comb assume (wlog2_i == f_w && f_w <= 3'd4);
  always_comb begin
    if (rst_n) begin
      assert (6'(fw_q) < flit_words);
      if (flit_valid_o) assert (!cut_o);
    end
  end
`endif

endmodule
