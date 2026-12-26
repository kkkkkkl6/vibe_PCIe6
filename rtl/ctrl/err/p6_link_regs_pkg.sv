// Link status and error measurement: signals between the link layers and the configuration space (§7.7.3 to §7.7.8).
package p6_link_regs_pkg;

  localparam int unsigned MAX_NL = 16;

  // equalization of one data rate (32.0 / 64.0 GT/s Status Register, Figures 7-91 and 7-101)
  typedef struct packed {
    logic [MAX_NL-1:0][3:0] preset;   // Upstream Port Transmitter Preset of each Lane, as received
    logic                   precode_req;
    logic                   precode_on;
    logic                   ph3;
    logic                   ph2;
    logic                   ph1;
    logic                   complete;
  } eq_sts_t;

  typedef struct packed {
    logic [1:0]    retimer;           // {Two Retimers, Retimer} Presence Detected (§4.2.7.3.5)
    eq_sts_t [1:0] eq;                // [0] 32 GT/s, [1] 64 GT/s
    logic [1:0]    enh_ctrl;          // Received Enhanced Link Behavior Control (Table 4-25)
  } link_sts_t;

  // result of the FEC and CRC of a received flit
  typedef struct packed {
    logic            valid;           // pulse
    logic            good;            // CRC right and no uncorrectable FEC group
    logic            reserved;        // good, but a Reserved Flit Usage
    logic [2:0]      single;          // FEC group g corrected one byte ...
    logic [2:0][6:0] idx;             // ... at this index: 0-83 data, 84 check, 85 parity
    logic [2:0][7:0] synd_c;
    logic [2:0][7:0] synd_p;
  } flit_chk_t;

  // Flit Logging Extended Capability: what software sets, and what it reads
  typedef struct packed {
    logic       cnt_en;
    logic [1:0] cnt_events;
    logic [7:0] cnt_trigger;
    logic       fber_en;
    logic       fber_clr;             // pulse
    logic [1:0] fber_gran;
    logic       log_pop;              // pulse: software cleared Flit Error Log Valid
    logic       int_clr;              // pulse: software cleared Interrupt Generated based on Trigger Event Count
  } flitlog_ctl_t;

  typedef struct packed {
    logic [31:0]             log1;
    logic [31:0]             log2;
    logic [2:0]              cnt_width;
    logic                    cnt_int;
    logic [7:0]              cnt;
    logic [31:0]             flits;
    logic [15:0]             invalid;
    logic [MAX_NL-1:0][15:0] lane;    // corrected bits per physical Lane
  } flitlog_sts_t;

endpackage
