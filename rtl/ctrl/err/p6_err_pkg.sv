// Error positions in the AER registers (§7.8.4, Tables 7-135 and 7-138), error message codes (Table 2-24), and the
// error record a received TLP gives to p6_err.
package p6_err_pkg;

  // not every constant is used by every block
  /* verilator lint_off UNUSEDPARAM */
  localparam int unsigned LOG_DW = 14;  // Header Log: largest Header Base (7 DW) + largest OHC (7 DW)

  localparam logic [4:0] UNC_DL_PROTO = 5'd4, UNC_POISONED = 5'd12, UNC_FC_PROTO = 5'd13, UNC_CPL_TMO = 5'd14,
                         UNC_UNEXP_CPL = 5'd16, UNC_OVERFLOW = 5'd17, UNC_MALFORMED = 5'd18, UNC_UR = 5'd20;
  localparam logic [4:0] COR_RX_ERR = 5'd0, COR_ROLLOVER = 5'd8, COR_REPLAY_TMO = 5'd12, COR_ADVISORY = 5'd13;
  localparam logic [4:0] FEP_NONE = 5'd1;  // First Error Pointer when no error is recorded: a reserved bit

  localparam logic [7:0] MSG_ERR_COR = 8'h30, MSG_ERR_NONFATAL = 8'h31, MSG_ERR_FATAL = 8'h33;
  /* verilator lint_on UNUSEDPARAM */

  typedef struct packed {
    logic [4:0]              err_bit;   // position in the Uncorrectable Error Status register
    logic                    advisory;  // an Advisory Non-Fatal Error case if its severity is Non-Fatal (§6.2.3.2.4)
    logic [3:0]              hdr_dw;    // Header Base + OHC
    logic [LOG_DW-1:0][31:0] hdr;       // header byte 0 in [31:24] of entry 0, as the Header Log reads (§7.8.4.8)
  } tlp_err_t;

  // registers p6_err reads
  typedef struct packed {
    logic [31:0] unc_status;
    logic [31:0] unc_mask;
    logic [31:0] unc_sever;
    logic [31:0] cor_mask;
    logic [4:0]  fep;        // First Error Pointer
    logic        cere;       // Correctable / Non-Fatal / Fatal Error Reporting Enable
    logic        nere;
    logic        fere;
    logic        urre;       // Unsupported Request Reporting Enable
    logic        serr;       // SERR# Enable
  } err_regs_t;

  // what p6_err changes in them (one clock)
  typedef struct packed {
    logic [31:0] unc_set;
    logic [31:0] cor_set;
    logic        det_cor;      // Device Status: Correctable / Non-Fatal / Fatal Error Detected, UR Detected
    logic        det_nonfatal;
    logic        det_fatal;
    logic        det_ur;
    logic        sig_serr;     // Status: Signaled System Error
    logic        fep_we;
    logic [4:0]  fep;
    logic        log_we;       // Header Log, Logged TLP Size, Logged TLP was Flit Mode
    logic [4:0]  log_dw;
    logic [LOG_DW-1:0][31:0] log;
  } err_set_t;

endpackage
