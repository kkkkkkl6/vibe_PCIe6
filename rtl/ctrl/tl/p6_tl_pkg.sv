// Transaction Layer types and helpers (Flit Mode, VC0).
//   tl_hdr_t     decoded TLP header used on the application interface (both directions)
//   tlp_size_dw  size of a TLP from its first DW (§2.2.1.2), as a receiver finds TLP boundaries
//   Data buses carry byte 0 in bits [7:0]; header DWs are byte-swapped into the field structs of
//   p6_fields_pkg, which read like the spec figures (byte 0 most significant).
package p6_tl_pkg;
  import p6_fields_pkg::*;

  // The helpers below read only some fields of the structs they get, and not every constant is
  // used by every block: unused bits and parameters are expected here.
  /* verilator lint_off UNUSEDSIGNAL */
  /* verilator lint_off UNUSEDPARAM */

  localparam int unsigned BEAT_DW = 16;  // datapath width in DW (64 bytes)
  localparam int unsigned FLIT_DW = 59;  // TLP DW per flit

  typedef enum logic [2:0] {
    K_MRD   = 3'd0,
    K_MWR   = 3'd1,
    K_CPL   = 3'd2,
    K_CPLD  = 3'd3,
    K_CFGRD = 3'd4,
    K_CFGWR = 3'd5,
    K_MSG   = 3'd6,
    K_OTHER = 3'd7
  } tl_kind_e;

  // credit / ordering class
  typedef enum logic [1:0] {
    C_P   = 2'd0,
    C_NP  = 2'd1,
    C_CPL = 2'd2,
    C_NONE = 2'd3
  } tl_class_e;

  typedef struct packed {
    tl_kind_e    kind;
    logic [7:0]  tlp_type;    // RX: raw Type field
    logic [2:0]  tc;
    logic [2:0]  attr;
    logic [9:0]  len;         // DW, 0 = 1024
    logic [63:0] addr;        // memory requests
    logic [3:0]  first_be;
    logic [3:0]  last_be;
    logic [13:0] tag;
    logic        ep;          // poisoned
    logic [15:0] req_id;      // RX request: Requester ID. TX / RX completion: the request's Requester ID
    logic [15:0] cpl_id;      // RX completion: Completer ID
    logic [2:0]  cpl_status;
    logic [12:0] byte_count;  // 1..4096
    logic [6:0]  lower_addr;
    logic [2:0]  bar;         // RX memory request: BAR hit (0, 2)
    logic        seg_v;       // RX read: the request has a Requester Segment (OHC-C). TX completion: copied from it
    logic [7:0]  seg;         // ... its value
  } tl_hdr_t;

  localparam logic [2:0] CPL_SC = 3'd0, CPL_UR = 3'd1, CPL_CA = 3'd4;

  // byte order: data-bus DW (byte 0 in [7:0]) <-> field-struct DW (byte 0 in [31:24])
  function automatic logic [31:0] bswap(input logic [31:0] d);
    bswap = {d[7:0], d[15:8], d[23:16], d[31:24]};
  endfunction

  function automatic logic [2:0] ohc_dw(input logic [4:0] ohc);
    logic [2:0] e;
    case (ohc[4:3])
      2'd0: e = 3'd0;
      2'd1: e = 3'd1;
      2'd2: e = 3'd2;
      default: e = 3'd4;
    endcase
    ohc_dw = 3'(ohc[0]) + 3'(ohc[1]) + 3'(ohc[2]) + e;
  endfunction

  function automatic logic [2:0] trailer_dw(input logic [2:0] ts);
    case (ts)
      3'd0: trailer_dw = 3'd0;
      3'd1, 3'd2: trailer_dw = 3'd1;
      3'd3, 3'd4: trailer_dw = 3'd2;
      3'd5: trailer_dw = 3'd3;
      3'd6: trailer_dw = 3'd4;
      default: trailer_dw = 3'd5;
    endcase
  endfunction

  function automatic logic is_prefix(input logic [7:0] t);
    is_prefix = t[7:4] == 4'h8;
  endfunction

  // payload DW of a TLP (0 when the type has no data)
  function automatic logic [10:0] payload_dw(input logic [7:0] t, input logic [9:0] len);
    tlp_type_info_t i;
    i = tlp_type_info(t);
    payload_dw = !i.has_data ? 11'd0 : (len == 10'd0) ? 11'd1024 : 11'(len);
  endfunction

  // DW before the payload: Header Base + OHC
  function automatic logic [3:0] pre_dw(input tlp_dw0_t d);
    tlp_type_info_t i;
    i = tlp_type_info(d.tlp_type);
    pre_dw = 4'(i.hdr_dw) + 4'(ohc_dw(d.ohc));
  endfunction

  // whole TLP in DW from its first DW (a NOP or a local prefix counts as 1)
  function automatic logic [10:0] tlp_size_dw(input tlp_dw0_t d);
    if (d.tlp_type == 8'h00 || is_prefix(d.tlp_type)) tlp_size_dw = 11'd1;
    else tlp_size_dw = 11'(pre_dw(d)) + payload_dw(d.tlp_type, d.length) + 11'(trailer_dw(d.ts));
  endfunction

  function automatic tl_class_e tlp_class(input logic [7:0] t);
    tlp_type_info_t i;
    i = tlp_type_info(t);
    case (i.fc)
      FC_PR:   tlp_class = C_P;
      FC_NPR:  tlp_class = C_NP;
      FC_CPL:  tlp_class = C_CPL;
      default: tlp_class = C_NONE;
    endcase
  endfunction

  // data credits (16 bytes each) of a payload
  function automatic logic [8:0] data_credits(input logic [10:0] pdw);
    data_credits = 9'((pdw + 11'd3) >> 2);
  endfunction

  // first and last enabled byte of a DW (a zero-length read: byte 0)
  function automatic logic [1:0] low_be(input logic [3:0] be);
    low_be = be[0] ? 2'd0 : be[1] ? 2'd1 : be[2] ? 2'd2 : be[3] ? 2'd3 : 2'd0;
  endfunction
  function automatic logic [1:0] high_be(input logic [3:0] be);
    high_be = be[3] ? 2'd3 : be[2] ? 2'd2 : be[1] ? 2'd1 : 2'd0;
  endfunction

  // Byte Count of a memory read (Table 2-40): from the first to the last enabled byte; a zero-length read counts as 1
  function automatic logic [12:0] rd_bytes(input logic [9:0] len, input logic [3:0] fbe, input logic [3:0] lbe);
    rd_bytes = (len == 10'd1) ? 13'(high_be(fbe)) - 13'(low_be(fbe)) + 13'd1 :
               ((len == 10'd0) ? 13'd4096 : {1'b0, len, 2'b00}) - 13'(low_be(fbe)) - (13'd3 - 13'(high_be(lbe)));
  endfunction

  /* verilator lint_on UNUSEDPARAM */
  /* verilator lint_on UNUSEDSIGNAL */

endpackage
