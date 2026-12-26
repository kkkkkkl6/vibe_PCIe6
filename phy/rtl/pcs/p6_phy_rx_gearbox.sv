// RX gearbox of one Lane: blocks of 32 symbols (RX DSP clock) to 80-bit PIPE RxData words with their RxCLK.
//   Rate       DSP clock     block            word                      RxCLK (average)
//   2.5 GT/s   78.125 MHz    32 bits          80 bits                   31.25 MHz: 2 or 3 DSP clocks per period
//   32 GT/s    1000 MHz      32 bits          64 bits, 8 per slice      500 MHz
//   64 GT/s    1000 MHz      64 bits (PAM4)   64 bits, 8 per slice      1000 MHz: the DSP clock itself
// Level to bits: PAM4 pair = level number, NRZ bit = upper bit of the level (PCIe 6.0 Figure 4-24). Bit 0 is first
// in time. The place of symbol or block boundaries in the word is arbitrary: alignment is done in the MAC.
// RxCLK runs whenever the DSP clock runs, also while RxValid is 0 (PIPE 7.1 §6.2.1). RxValid means "RxCLK is stable".
// rate_i may change only in reset.
module p6_phy_rx_gearbox (
    input  logic            clk,
    input  logic            rst_n,
    input  logic [ 3:0]     rate_i,          // PIPE Rate: 0, 4 or 5
    input  logic [31:0][1:0] level_i,
    input  logic            stable_i,        // clock recovery has locked
    output logic            rx_clk_o,
    output logic [79:0]     rx_data_o,       // RxCLK
    output logic            rx_valid_o       // RxCLK
);

  localparam int unsigned UNITS = 8;         // of 16 bits: up to 4 left over, plus a block of 4

  logic pam4, five;
  logic [63:0] bits;
  logic [UNITS*16-1:0] buf_q, buf_d;
  logic [3:0] cnt_q, cnt_in, n_in, n_out;
  logic full, div_q;
  logic [79:0] word_q;
  logic stable_q;

  assign pam4  = rate_i == 4'd5;
  assign five  = rate_i == 4'd0;
  assign n_in  = pam4 ? 4'd4 : 4'd2;
  assign n_out = five ? 4'd5 : 4'd4;
  assign cnt_in = cnt_q + n_in;
  assign full  = cnt_in >= n_out;

  always_comb begin
    bits = '0;
    for (int s = 0; s < 32; s++) begin
      if (pam4) bits[2*s+:2] = level_i[s];
      else bits[s] = level_i[s][1];
    end
    buf_d = buf_q | ((UNITS * 16)'(bits) << (16 * cnt_q));      // free units are 0
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      buf_q    <= '0;
      cnt_q    <= '0;
      word_q   <= '0;
      div_q    <= 1'b0;
      stable_q <= 1'b0;
    end else begin
      div_q <= full;                         // RxCLK rises one DSP clock after the word is ready
      if (full) begin
        buf_q    <= buf_d >> (16 * n_out);
        cnt_q    <= cnt_in - n_out;
        stable_q <= stable_i;
        if (five) word_q <= buf_d[79:0];
        else for (int b = 0; b < 8; b++) word_q[10*b+:10] <= {2'b00, buf_d[8*b+:8]};
      end else begin
        buf_q <= buf_d;
        cnt_q <= cnt_in;
      end
    end
  end

  assign rx_clk_o = pam4 ? clk : div_q;

`ifdef FORMAL
  // The proof has one clock: it ends at the word. The flops on RxCLK are checked in simulation.
  assign rx_data_o  = word_q;
  assign rx_valid_o = stable_q;
`else
  always_ff @(posedge rx_clk_o or negedge rst_n) begin
    if (!rst_n) begin
      rx_data_o  <= '0;
      rx_valid_o <= 1'b0;
    end else begin
      rx_data_o  <= word_q;
      rx_valid_o <= stable_q;
    end
  end
`endif

`ifdef FORMAL
  // --- Formal properties (dv/formal/p6_phy_rx_gearbox.sby) ---
  logic f_past;
  logic [3:0] f_rate;
  initial f_past = 1'b0;
  always_ff @(posedge clk) begin
    f_past <= 1'b1;
    f_rate <= rate_i;
    if (f_past) assume (!rst_n || rate_i == f_rate);
  end
  always_comb if (!f_past) assume (!rst_n);
  always_comb assume (rate_i == 4'd0 || rate_i == 4'd4 || rate_i == 4'd5);

  // Follow one unit of 16 bits, chosen freely (registers that hold a free start value).
  logic [7:0] f_n, f_wr, f_rd, f_pos, f_in;
  logic [15:0] f_unit;
  always_ff @(posedge clk) begin
    f_n    <= f_n;
    f_unit <= f_unit;
  end
  assign f_pos = f_n - f_rd;
  assign f_in  = f_n - f_wr;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_wr <= '0;
      f_rd <= '0;
    end else begin
      f_wr <= f_wr + 8'(n_in);
      if (full) f_rd <= f_rd + 8'(n_out);
    end
  end
  always_comb if (f_in < 8'(n_in)) assume (bits[f_in[1:0]*16+:16] == f_unit);

  logic f_out;
  logic [2:0] f_slot;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_out <= 1'b0;
    else f_out <= full && f_pos < 8'(n_out);
  end
  always_ff @(posedge clk) f_slot <= f_pos[2:0];

  always_comb begin
    if (rst_n) begin
      assert (cnt_q < n_out);
      assert (8'(f_wr - f_rd) == 8'(cnt_q));
      assert ((buf_q >> (16 * cnt_q)) == '0);
      if (f_pos < 8'(cnt_q)) assert (buf_q[f_pos[2:0]*16+:16] == f_unit);
      if (f_out && five) assert (word_q[f_slot*16+:16] == f_unit);
      if (f_out && !five) assert ({word_q[f_slot[1:0]*20+10+:8], word_q[f_slot[1:0]*20+:8]} == f_unit);
      if (!five) assert (!(word_q[9] | word_q[8] | word_q[79] | word_q[78]));
      if (!pam4) assert (!(div_q && full));                  // the word is stable while RxCLK is high
    end
  end

  // The bits of a symbol: PAM4 both bits of the level, two levels: the upper half is 1. RxValid of a word: stable_i
  // in the
  // clock of its last block. RxCLK gets an edge for every word.
  logic f_full, f_stable, f_v, f_rst;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_full <= 1'b0;
      f_v    <= 1'b0;
    end else begin
      f_full <= full;
      if (full) f_v <= stable_i;
    end
  end
  always_comb begin
    for (int s = 0; s < 32; s++) begin
      if (rate_i == 4'd5) assert (bits[2*s] == (level_i[s] == 2'd1 || level_i[s] == 2'd3)
          && bits[2*s+1] == (level_i[s] >= 2'd2));
      else assert (bits[s] == (level_i[s] >= 2'd2));
    end
    if (rst_n) assert (rx_valid_o == f_v && rx_data_o == word_q);
    if (rst_n && !pam4) assert (rx_clk_o == f_full);
  end
`endif

endmodule
