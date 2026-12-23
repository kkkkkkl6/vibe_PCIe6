// Shared types and constants of the logical PHY (MAC) at 2.5 GT/s, 8b/10b.
package p6_mac_pkg;
  // Not every block uses every constant (e.g. p6_tx64 alone uses none of the 8b/10b ones).
  /* verilator lint_off UNUSEDPARAM */

  // Special symbols (§4.2.1.1.2) and TS identifiers (Tables 4-25, 4-26)
  localparam logic [7:0] K_COM = 8'hBC;  // K28.5
  localparam logic [7:0] K_SKP = 8'h1C;  // K28.0
  localparam logic [7:0] K_IDL = 8'h7C;  // K28.3 (EIOS)
  localparam logic [7:0] K_PAD = 8'hF7;  // K23.7
  localparam logic [7:0] TS1_ID = 8'h4A;  // D10.2
  localparam logic [7:0] TS2_ID = 8'h45;  // D5.2
  localparam logic [7:0] TS1_ID_INV = 8'hB5;  // D21.5: D10.2 seen through an inverted lane (§4.2.5.5)
  localparam logic [7:0] TS2_ID_INV = 8'hBA;  // D26.5: D5.2 seen through an inverted lane

  localparam int unsigned SKP_INTERVAL = 1180;  // Symbol times between SKP Ordered Sets (§4.2.8.4)

  // A received symbol: data byte, K flag, 8b/10b error
  typedef struct packed {
    logic       err;
    logic       k;
    logic [7:0] d;
  } sym_t;

  // Transmitter coefficients as magnitudes (|C-2|, |C-1|, C0, |C+1|; §4.2.4.1)
  typedef struct packed {
    logic [2:0] cm2;
    logic [5:0] cm1;
    logic [5:0] c0;
    logic [5:0] cp1;
  } coef_t;

  // Equalization fields of a TS0 / TS1, one layout for all rates (Tables 4-25, 4-28, 4-29). Where a TS carries
  // FS and LF (EC = 01b at 32 GT/s; TS0 in Phases 0 and 1), they are in cm1 and c0.
  // EQ TS1 / EQ TS2: only preset, and precode = Transmitter Precode Request.
  typedef struct packed {
    logic [1:0] ec;       // Equalization Control
    logic       rst_cnt;  // Reset EIEOS Interval Count
    logic       use_pre;  // Use Preset
    logic [3:0] preset;   // Transmitter Preset
    coef_t      c;
    logic       reject;   // Reject Coefficient Values
    logic       precode;  // Transmitter Precoding On
    logic       ext;      // Retimer Equalization Extend
  } eq_ts_t;

  // A received TS1/TS2 (2.5 GT/s layout), or a TS0. link/lane = PAD when *_pad is set.
  typedef struct packed {
    logic       ts0;      // TS0: only eq is valid
    logic       eq_ts;    // EQ TS1 / EQ TS2, or 128b/130b EQ TS2
    logic [3:0] req;      // TS2 at 32 and 64 GT/s: Request Equalization, Quiesce Guarantee, its data rate
    eq_ts_t     eq;
    logic       ts2;
    logic       link_pad;
    logic [7:0] link;
    logic       lane_pad;
    logic [7:0] lane;
    logic [7:0] rate_id;  // symbol 4
    logic [7:0] ctrl;     // symbol 5
  } ts_t;

  // LTSSM states (§4.2.6, §4.2.7). Not built: Polling.Compliance, L0s, Disabled, Loopback.
  typedef enum logic [4:0] {
    ST_DETECT_QUIET   = 5'd0,
    ST_DETECT_ACTIVE  = 5'd1,
    ST_POLLING_ACTIVE = 5'd2,
    ST_POLLING_CONFIG = 5'd3,
    ST_CFG_LW_START   = 5'd4,
    ST_CFG_LW_ACCEPT  = 5'd5,
    ST_CFG_LN_WAIT    = 5'd6,
    ST_CFG_LN_ACCEPT  = 5'd7,
    ST_CFG_COMPLETE   = 5'd8,
    ST_CFG_IDLE       = 5'd9,
    ST_L0             = 5'd10,
    ST_RCV_LOCK       = 5'd11,  // Recovery.RcvrLock (§4.2.7.4.1)
    ST_RCV_CFG        = 5'd12,  // Recovery.RcvrCfg (§4.2.7.4.4)
    ST_RCV_IDLE       = 5'd13,  // Recovery.Idle (§4.2.7.4.5)
    ST_HOT_RESET      = 5'd14,  // Hot Reset (§4.2.7.11)
    ST_RCV_SPEED      = 5'd15,  // Recovery.Speed (§4.2.7.4.3)
    ST_RCV_EQ         = 5'd16,  // Recovery.Equalization (§4.2.7.4.2)
    ST_L1             = 5'd17,  // L1 (§4.2.7.7)
    ST_L2             = 5'd18   // L2 (§4.2.7.8)
  } ltssm_t;

  // 64 GT/s: how a symbol is PAM4 coded (p6_pam4_enc, §4.2.3.1)
  typedef enum logic [1:0] {
    PK_RAW  = 2'd0,  // unscrambled: sent as it is
    PK_SCR  = 2'd1,  // scrambled: Gray coded, precoded if enabled
    PK_HALF = 2'd2   // TS0 half scrambled: levels 0 / 3 only
  } pam_kind_t;

  // What the transmitter sends (sampled at the start of each unit)
  typedef enum logic [2:0] {
    TX_EI   = 3'd0,  // Electrical Idle
    TX_TS1  = 3'd1,
    TX_TS2  = 3'd2,
    TX_FLIT = 3'd3,  // IDLE Flits (Flit Mode)
    TX_IDLE = 3'd4,  // Idle data 00h (Non-Flit Mode)
    TX_TS0  = 3'd5   // TS0 (64 GT/s, Recovery.Equalization)
  } tx_mode_t;

  // A received TS1 / TS2 / TS0 at 64 GT/s (1b/1b): the valid half (§4.2.5.1)
  typedef struct packed {
    logic [1:0]  kind;   // 1 TS1, 2 TS2, 3 TS0
    logic [47:0] sym;    // symbols 1-6 after descrambling (TS0: odd bits only)
  } ts64_t;

  // A received, valid TS1 / TS2 at 32 GT/s (128b/130b, Tables 4-25, 4-26)
  typedef struct packed {
    logic        ts2;
    logic [71:0] sym;    // symbols 1-9 after descrambling (byte 0 = symbol 1)
  } ts32_t;

  // Scrambler seeds of 8 GT/s and above, by Lane number mod 8 (§4.2.2.4)
  localparam logic [7:0][22:0] LANE_SEEDS = {23'h1BB807, 23'h0277CE, 23'h19CFC9, 23'h010F12,
                                             23'h18C0DB, 23'h1EC760, 23'h0607BB, 23'h1DBFBC};

  // Highest rate of a Supported Link Speeds field (Table 4-25 symbol 4 bits 5:1) that this controller can
  // run, as a PIPE Rate code (the codes rise with the rate). 5, 8 and 16 GT/s are not built: 2.5 GT/s.
  function automatic logic [3:0] top_rate(input logic [4:0] speeds, input logic flit_mode);
    case (speeds)
      5'h17:   top_rate = flit_mode ? 4'd5 : 4'd4;  // 64 GT/s needs Flit Mode
      5'h1F:   top_rate = 4'd4;
      default: top_rate = 4'd0;
    endcase
  endfunction

  // Table 4-21, common clock / SRNS, 128b/130b: flits between Ordered Sets in a Data Stream
  function automatic logic [8:0] os_flits32(input logic [2:0] wl);
    case (wl)
      3'd4: os_flits32 = 9'd374;
      3'd3: os_flits32 = 9'd187;
      3'd2: os_flits32 = 9'd93;
      3'd1: os_flits32 = 9'd46;
      default: os_flits32 = 9'd23;
    endcase
  endfunction

  // Table 4-21, common clock / SRNS, 1b/1b: flits between Ordered Sets in a Data Stream
  function automatic logic [9:0] os_flits64(input logic [2:0] wl);
    case (wl)
      3'd4: os_flits64 = 10'd748;
      3'd3: os_flits64 = 10'd374;
      3'd2: os_flits64 = 10'd187;
      3'd1: os_flits64 = 10'd93;
      default: os_flits64 = 10'd46;
    endcase
  endfunction

  // What one Lane carries between two Ordered Sets of a Data Stream: Data Blocks at 32 GT/s, words of 8 symbols at
  // 64 GT/s. L0p changes the width in L0, so the receive Lanes count this and not flits
  function automatic logic [8:0] slot_blks32(input logic [2:0] wl);
    slot_blks32 = 9'(14'(os_flits32(wl)) << (3'd4 - wl));
  endfunction
  function automatic logic [10:0] slot_words64(input logic [2:0] wl);
    slot_words64 = 11'(15'(os_flits64(wl)) << (3'd5 - wl));
  endfunction

  // Presets P0-P10 / Q0-Q10 (Table 4-23); 1011b and above are Reserved
  localparam int unsigned NPRE = 11;
  function automatic logic preset_ok(input logic [3:0] p);
    preset_ok = 32'(p) < NPRE;
  endfunction

  // Rules for a coefficient request (§4.2.4.1)
  function automatic logic coef_ok(input coef_t c, input logic [5:0] fs, input logic [5:0] lf);
    logic [7:0] sum, lo;
    sum = 8'(c.cm1) + 8'(c.cm2) + 8'(c.c0) + 8'(c.cp1);
    lo = 8'(c.cm1) + 8'(c.cp1) + 8'(lf);                      // C0 + |C-2| must be at least this
    coef_ok = c.cm1 <= (fs >> 2) && sum == 8'(fs) && 8'(c.c0) + 8'(c.cm2) >= lo && 6'(c.cm2) <= (fs >> 3);
  endfunction

  // PIPE PowerDown encodings (PIPE Table 6-5)
  localparam logic [3:0] PD_P0 = 4'd0;
  localparam logic [3:0] PD_P1 = 4'd2;

  // PIPE Rate encodings and the PCLK Rate used with each (PIPE Table 6-5; phy_arch.md §4)
  localparam logic [3:0] RATE_2G5 = 4'd0;
  localparam logic [3:0] RATE_32G = 4'd4;
  localparam logic [3:0] RATE_64G = 4'd5;
  function automatic logic [4:0] pclk_rate_of(input logic [3:0] r);
    case (r)
      RATE_32G: pclk_rate_of = 5'd3;  // 500 MHz
      RATE_64G: pclk_rate_of = 5'd4;  // 1 GHz
      default:  pclk_rate_of = 5'd0;  // 62.5 MHz
    endcase
  endfunction

  function automatic logic is_k(input sym_t s, input logic [7:0] v);
    is_k = s.k && !s.err && s.d == v;
  endfunction

  /* verilator lint_off UNUSEDSIGNAL */  // only the flags of the symbol matter here
  function automatic logic is_d(input sym_t s);
    is_d = !s.k && !s.err;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  /* verilator lint_on UNUSEDPARAM */

endpackage
