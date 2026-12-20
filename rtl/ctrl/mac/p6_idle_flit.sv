// Last 14 bytes of an IDLE Flit (Table 4-16: TLP bytes = NOP TLPs = 00h, DLP bytes = 00h), i.e. its
// CRC (flit bytes 242..249) and ECC (250..255). Bytes 0..241 are all 00h. Worked out by the flit
// CRC and FEC encoder from constant inputs, so synthesis reduces this to constants.
module p6_idle_flit (
    output logic [8*14-1:0] tail_o  // byte k = flit byte 242 + k
);

  logic [63:0] crc;
  logic [47:0] ecc;

  p6_flit_crc u_crc (
      .data_i('0),
      .crc_o (crc)
  );

  p6_fec_enc u_ecc (
      .data_i({crc, 1936'b0}),
      .ecc_o (ecc)
  );

  assign tail_o = {ecc, crc};

endmodule
