// Receive data checks after deskew, enough for Configuration.Idle -> L0 (§4.2.7.3.6):
//   * descrambles data words (one LFSR for the Link: all lanes are in step after deskew);
//   * Flit Mode: tracks flit boundaries (a flit starts after an Ordered Set; 256/width symbols per
//     lane) and reports each flit as IDLE (all bytes as in an IDLE Flit) or not;
//   * Non-Flit Mode: reports words of Idle data (00h on all lanes).
// The full flit receiver (CRC/FEC, DLP, TLPs) replaces the IDLE check in M6.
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
    input  logic       [NL-1:0]      mask_i,
    input  logic       [NL-1:0][3:0] logical_i,   // logical lane of each physical lane
    input  logic       [     2:0]    wlog2_i,     // Link width = 1 << wlog2_i
    input  logic                     flit_mode_i,
    input  logic       [8*14-1:0]    idle_tail_i,
    output logic                     idle_flit_o, // pulse: an IDLE Flit was received
    output logic                     bad_flit_o,  // pulse: a flit that is not an IDLE Flit, or a cut flit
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
    in_os = prev_marker_q;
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
      .data_o    (ks)
  );

  // ---- expected IDLE Flit bytes: flit byte k goes to logical lane k mod w, symbol k div w
  function automatic logic [7:0] idle_byte(input logic [7:0] k, input logic [8*14-1:0] tail);
    idle_byte = (k >= 8'd242) ? tail[8*(k-8'd242)+:8] : 8'h00;
  endfunction

  logic [4:0] fw_q;  // word index inside the current flit
  logic flit_ok_q, idle_ok;
  logic [5:0] flit_words;
  logic all_zero;

  assign flit_words = 6'd32 >> wlog2_i;

  always_comb begin
    idle_ok  = 1'b1;
    all_zero = 1'b1;
    for (int l = 0; l < int'(NL); l++) begin
      for (int b = 0; b < 8; b++) begin
        logic [7:0] k, got;
        k   = 8'((((32'(fw_q) << 3) + b) << wlog2_i) + 32'(logical_i[l]));
        got = word_i[l][b].d ^ ks[8*b+:8];
        if (mask_i[l] && got != idle_byte(k, idle_tail_i)) idle_ok = 1'b0;
        if (mask_i[l] && got != 8'h00) all_zero = 1'b0;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_marker_q <= 1'b0;
      fw_q          <= '0;
      flit_ok_q     <= 1'b1;
      idle_flit_o   <= 1'b0;
      bad_flit_o    <= 1'b0;
      idle_word_o   <= 1'b0;
      data_err_o    <= 1'b0;
    end else begin
      idle_flit_o <= 1'b0;
      bad_flit_o  <= 1'b0;
      idle_word_o <= 1'b0;
      data_err_o  <= 1'b0;
      if (valid_i) begin
        // first word of a TS1/TS2: COM followed by a Link number, not by SKP or IDL
        prev_marker_q <= is_k(w0[0], K_COM) && !is_k(w0[1], K_SKP) && !is_k(w0[1], K_IDL);
        if (!data_word || skp_i) begin
          if (fw_q != 0) bad_flit_o <= flit_mode_i;  // an Ordered Set cut a flit
          fw_q      <= '0;
          flit_ok_q <= 1'b1;
        end
        if (data_word) begin
          if (flit_mode_i) begin
            if (6'(fw_q) == flit_words - 6'd1) begin
              idle_flit_o <= flit_ok_q && idle_ok;
              bad_flit_o  <= !(flit_ok_q && idle_ok);
              fw_q        <= '0;
              flit_ok_q   <= 1'b1;
            end else begin
              fw_q      <= (skp_i ? 5'd0 : fw_q) + 5'd1;
              flit_ok_q <= (skp_i ? 1'b1 : flit_ok_q) && idle_ok;
            end
          end else begin
            idle_word_o <= all_zero;
            data_err_o  <= !all_zero;
          end
        end
      end
    end
  end

endmodule
