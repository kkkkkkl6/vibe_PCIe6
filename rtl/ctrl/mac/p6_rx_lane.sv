// Receive path of one lane at 2.5 GT/s (PIPE SerDes architecture, phy_arch.md §2):
//   RxData (RxCLK) -> async FIFO (elastic buffer) -> PCLK
//   -> polarity + comma lock (p6_rx_align) -> 8b/10b decode (p6_dec_8b10b)
//   -> Ordered Set alignment + SKP removal (p6_rx_symalign) -> TS1/TS2 parse (p6_rx_ts_parse)
// At 32 and 64 GT/s (hs_i) the words go to p6_rx_hs as raw serial bits after the elastic buffer and the
// polarity found at 2.5 GT/s; the rest of this Lane then sees Electrical Idle. flush_i (rate change) empties
// the elastic buffer: RxCLK and PCLK change at different times.
// Clock tolerance: at 2.5 GT/s PCLK takes a word every other clock at most, so it is always fast enough, and the SKP
// Ordered Sets are removed in p6_rx_symalign. At 32 and 64 GT/s p6_rx_skp_drop shortens them before the buffer.
module p6_rx_lane
  import p6_mac_pkg::*;
(
    input  logic        clk,          // PCLK
    input  logic        rst_n,        // PCLK domain, synchronized
    input  logic        arst_n,       // raw asynchronous reset (synchronized here for RxCLK)
    // PIPE receive (RxCLK domain)
    input  logic        rx_clk,
    input  logic [79:0] rx_data,
    input  logic        rx_idle,      // RxElecIdle or !RxValid for this word
    // control from the LTSSM
    input  logic        pol_en_i,     // polarity may be changed (LinkUp = 0)
    input  logic        pol_clr_i,    // back to normal polarity (Detect)
    input  logic        hs_i,         // 32 or 64 GT/s
    input  logic        r64_i,        // 64 GT/s
    input  logic        flush_i,      // a rate change is in progress
    input  logic        stream_i,     // L0 in Flit Mode at 2.5 GT/s
    // status
    output logic        idle_o,       // the last word was Electrical Idle
    output logic        locked_o,
    output logic        inverted_o,
    output logic        eios_o,       // pulse: EIOS at 2.5 GT/s
    output logic        code_err_o,   // pulse: 8b/10b code error(s) in a word
    // 32 and 64 GT/s: 8 bits of each 10-bit slice (phy_arch.md §4)
    output logic        raw_valid_o,
    output logic [63:0] raw_word_o,
    output logic        raw_mark_o,   // 64 GT/s: a SKP Ordered Set was shortened here (p6_rx_skp_drop)
    // TS1 / TS2
    output logic        ts_valid_o,
    output ts_t         ts_o,
    // aligned words to the deskew logic
    output logic        word_valid_o,
    output sym_t  [7:0] word_o,
    output logic [ 6:0] stamp_o,      // symbol time of the word's last symbol (mod 128)
    output logic        skp_o,
    output logic        moved_o,      // pulse: symbols of the Data Stream were lost (p6_rx_symalign)
    output logic        marker_o      // first word of a TS
);

  // ---- elastic buffer (clock crossing)
  logic rx_rst_n;
  logic f_valid;
  logic [80:0] f_data;
  logic hs_rx, r64_rx, s_v, s_idle;
  logic [79:0] s_data;
  logic [3:0] stamp_q;
  logic idle_q;

  p6_rst_sync u_rx_rst (
      .clk    (rx_clk),
      .rst_n_i(arst_n),
      .rst_n_o(rx_rst_n)
  );

  // no writes during a rate change; the reader drains what is left
  logic wr_off;
  /* verilator lint_off PINCONNECTEMPTY */
  p6_sync_2ff u_flush (
      .clk   (rx_clk),
      .rst_n (rx_rst_n),
      .d_i   (flush_i),
      .q_o   (wr_off),
      .meta_o()
  );
  // these change only while flush_i is 1
  p6_sync_2ff u_hs (
      .clk   (rx_clk),
      .rst_n (rx_rst_n),
      .d_i   (hs_i),
      .q_o   (hs_rx),
      .meta_o()
  );
  p6_sync_2ff u_r64 (
      .clk   (rx_clk),
      .rst_n (rx_rst_n),
      .d_i   (r64_i),
      .q_o   (r64_rx),
      .meta_o()
  );

  p6_rx_skp_drop u_drop (
      .clk    (rx_clk),
      .rst_n  (rx_rst_n),
      .hs_i   (hs_rx),
      .r64_i  (r64_rx),
      .idle_i (rx_idle || wr_off),
      .data_i (rx_data),
      .valid_o(s_v),
      .idle_o (s_idle),
      .data_o (s_data)
  );

  p6_fifo_async #(
      .WIDTH(81),
      .DEPTH(8)
  ) u_ebuf (
      .wr_clk    (rx_clk),
      .wr_rst_n  (rx_rst_n),
      .wr_valid_i(s_v && !wr_off),
      .wr_ready_o(),
      .wr_data_i ({s_idle, s_data}),
      .rd_clk    (clk),
      .rd_rst_n  (rst_n),
      .rd_valid_o(f_valid),
      .rd_ready_i(1'b1),
      .rd_data_o (f_data)
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      stamp_q <= '0;
      idle_q  <= 1'b1;
    end else if (flush_i) begin
      stamp_q <= '0;  // all Lanes count again from the first word at the new rate
      idle_q  <= 1'b1;
    end else if (f_valid) begin
      stamp_q <= stamp_q + 4'd1;
      idle_q  <= f_data[80];
    end
  end
  assign idle_o = idle_q;

  logic pol_q;
  logic ln_idle;  // Electrical Idle for the 2.5 GT/s path
  assign ln_idle = f_data[80] || hs_i || flush_i;
  assign raw_valid_o = f_valid && hs_i && !flush_i;
  assign raw_mark_o = f_data[8];
  always_comb begin
    for (int k = 0; k < 8; k++) raw_word_o[8*k+:8] = f_data[10*k+:8] ^ {8{pol_q}};
  end

  // ---- polarity and symbol lock
  logic pol_flip, unlock;
  logic a_valid;
  logic [79:0] a_code;
  logic [3:0] a_stamp;
  logic [6:0] a_off, a_time, d_stamp;
  logic [2:0] a_sym;
  logic [1:0] bad_run_q;

  p6_rx_align u_align (
      .clk     (clk),
      .rst_n   (rst_n),
      .valid_i (f_valid),
      .idle_i  (ln_idle),
      .bits_i  (f_data[79:0]),
      .invert_i(pol_q),
      .unlock_i(unlock),
      .valid_o (a_valid),
      .code_o  (a_code),
      .off_o   (a_off),
      .eios_o  (eios_o),
      .locked_o(locked_o)
  );

  // ---- 8b/10b decode
  logic d_valid;
  logic [63:0] d_data;
  logic [7:0] d_k, d_cerr, d_derr;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_dec_8b10b #(
      .NSYM(8)
  ) u_dec (
      .clk       (clk),
      .rst_n     (rst_n),
      .valid_i   (a_valid),
      .code_i    (a_code),
      .rd_set_i  (1'b0),
      .rd_val_i  (1'b0),
      .valid_o   (d_valid),
      .data_o    (d_data),
      .k_o       (d_k),
      .code_err_o(d_cerr),
      .disp_err_o(d_derr),
      .rd_o      ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      a_stamp <= '0;
      d_stamp <= '0;
    end else begin
      if (f_valid) a_stamp <= stamp_q;
      if (a_valid) d_stamp <= a_time;
    end
  end

  // Symbol time of symbol 0 of the aligned word, in symbol times mod 128: the word starts at bit
  // a_off of the previous raw word (raw word count a_stamp - 1). Lane deskew compares these
  // times, so it sees lane-to-lane skew to one symbol, not to one word (see p6_rx_deskew).
  always_comb begin
    a_sym = '0;
    for (int i = 1; i < 8; i++) if (a_off >= 7'(10 * i)) a_sym = 3'(i);
    a_time = {a_stamp, 3'b000} - 7'd8 + {4'b0, a_sym};
  end

  sym_t [7:0] d_syms;
  always_comb begin
    for (int i = 0; i < 8; i++) d_syms[i] = '{err: d_cerr[i], k: d_k[i], d: d_data[8*i+:8]};
    // A data Symbol that one wrong bit turned into SKP always has the wrong disparity (Appendix B). Behind a SKP Ordered Set
    // it would be taken away with it. The SKPs of an Ordered Set follow a COM, which sets the disparity right.
    for (int i = 0; i < 8; i++) if (stream_i && d_derr[i] && is_k(d_syms[i], K_SKP)) d_syms[i].err = 1'b1;
  end

  // Two words in a row with code errors: lock is lost (realign)
  assign code_err_o = d_valid && |d_cerr;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) bad_run_q <= '0;
    else if (unlock) bad_run_q <= '0;
    else if (d_valid) bad_run_q <= |d_cerr ? (bad_run_q == 2'd3 ? bad_run_q : bad_run_q + 2'd1) : 2'd0;
  end
  assign unlock = pol_flip || (d_valid && |d_cerr && bad_run_q != 2'd0);

  // ---- Ordered Set alignment, SKP removal
  logic s_valid, s_skp;
  sym_t [7:0] s_syms;
  logic [6:0] s_stamp;

  /* verilator lint_off PINCONNECTEMPTY */
  p6_rx_symalign u_symalign (
      .clk       (clk),
      .rst_n     (rst_n),
      .flush_i   (unlock || f_valid && ln_idle),
      .stream_i  (stream_i),
      .valid_i   (d_valid),
      .syms_i    (d_syms),
      .stamp_i   (d_stamp),
      .valid_o   (s_valid),
      .syms_o    (s_syms),
      .stamp_o   (s_stamp),
      .skp_o     (s_skp),
      .moved_o   (moved_o),
      .overflow_o()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  // ---- TS1 / TS2
  logic pol_req;
  p6_rx_ts_parse u_ts (
      .clk       (clk),
      .rst_n     (rst_n),
      .valid_i   (s_valid),
      .syms_i    (s_syms),
      .ts0_o     (marker_o),
      .ts_valid_o(ts_valid_o),
      .ts_o      (ts_o),
      .pol_o     (pol_req)
  );

  assign pol_flip = pol_req && pol_en_i;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) pol_q <= 1'b0;
    else if (pol_clr_i) pol_q <= 1'b0;
    else if (pol_flip) pol_q <= !pol_q;
  end
  assign inverted_o = pol_q;

  assign word_valid_o = s_valid;
  assign word_o = s_syms;
  assign stamp_o = s_stamp;
  assign skp_o = s_skp;

endmodule
