// Shared types and constants of the logical PHY (MAC) at 2.5 GT/s, 8b/10b.
package p6_mac_pkg;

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

  // A received TS1/TS2 (2.5 GT/s layout). link/lane = PAD when *_pad is set.
  typedef struct packed {
    logic       ts2;
    logic       link_pad;
    logic [7:0] link;
    logic       lane_pad;
    logic [7:0] lane;
    logic [7:0] rate_id;  // symbol 4
    logic [7:0] ctrl;     // symbol 5
  } ts_t;

  // LTSSM states (§4.2.6, §4.2.7). Not modeled yet: Polling.Compliance, L0s, L1, L2, Disabled,
  // Loopback (M10 and later). Recovery.Speed and Recovery.Equalization come with 64 GT/s (M8).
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
    ST_HOT_RESET      = 5'd14   // Hot Reset (§4.2.7.11)
  } ltssm_t;

  // What the transmitter sends (sampled at the start of each unit)
  typedef enum logic [2:0] {
    TX_EI   = 3'd0,  // Electrical Idle
    TX_TS1  = 3'd1,
    TX_TS2  = 3'd2,
    TX_FLIT = 3'd3,  // IDLE Flits (Flit Mode)
    TX_IDLE = 3'd4   // Idle data 00h (Non-Flit Mode)
  } tx_mode_t;

  // PIPE PowerDown encodings (PIPE Table 6-5)
  localparam logic [3:0] PD_P0 = 4'd0;
  localparam logic [3:0] PD_P1 = 4'd2;

  function automatic logic is_k(input sym_t s, input logic [7:0] v);
    is_k = s.k && !s.err && s.d == v;
  endfunction

  /* verilator lint_off UNUSEDSIGNAL */  // only the flags of the symbol matter here
  function automatic logic is_d(input sym_t s);
    is_d = !s.k && !s.err;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

endpackage
