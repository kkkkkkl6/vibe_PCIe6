#!/usr/bin/env bash
# Gate-level equivalence of our flit CRC / FEC RTL against the PCI-SIG reference RTL attached to the
# PCIe 6.0 spec (Appendix J, K). Local only: the reference files are not in git.
#   Both sides are synthesized with Yosys; scripts/linear_equiv.py then computes, for every output
#   bit, the exact XOR of inputs it equals, and compares the two designs (valid for all inputs).
# Usage: scripts/formal_ref.sh   (called by "make formal-ref")
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ATT="$ROOT/pcie6_base_spec/attachments"
OUT="$ROOT/build/formal_ref"
if [[ ! -d "$ATT" ]]; then
  echo "formal_ref: $ATT not found (spec attachments are kept locally); skipping"
  exit 0
fi
mkdir -p "$OUT"
OURS="$ROOT/rtl/ctrl/flit/p6_gf256_pkg.sv $ROOT/rtl/ctrl/flit/p6_fec_pkg.sv $ROOT/rtl/ctrl/flit/p6_flit_crc.sv \
      $ROOT/rtl/ctrl/flit/p6_fec_enc.sv $ROOT/rtl/ctrl/flit/p6_fec_dec.sv"
REF="$ATT/pci_sig_8B_crc.sv $ATT/ecc_84to86_encoder.sv $ATT/ecc_86to84_decoder.sv \
     $ATT/ecc_250to256_encoder.sv $ATT/ecc_256to250_decoder.sv"
WRAP="$ROOT/dv/formal/ref/ref_wraps.sv"

to_json() {  # top
  yosys -q -l "$OUT/$1.log" -p "plugin -i slang; read_slang --max-constexpr-steps 200000000 -I $ATT $OURS $REF $WRAP --top $1; \
    hierarchy -top $1; synth -flatten -top $1; opt -full; write_json $OUT/$1.json"
}

check() {  # name, gold top, gate top, [output ports]
  echo "[formal-ref] $1: synthesizing $2 and $3"
  to_json "$2"
  to_json "$3"
  local outs=()
  [[ $# -gt 3 ]] && outs=(--outputs "${@:4}")
  "$PY" "$ROOT/scripts/linear_equiv.py" "$OUT/$2.json" "$2" "$OUT/$3.json" "$3" "${outs[@]}" \
    | sed "s/^/[formal-ref] $1: /"
}

PY="${PY:-python3}"
check "flit CRC"              ref_crc     p6_flit_crc
check "FEC encoder"           ref_fec_enc p6_fec_enc
# The decoder is not linear as a whole (log tables, index math). Its syndromes are linear and are
# proven here; the rest is a function of the syndromes alone and is checked exhaustively over all
# 65536 syndrome pairs against the reference RTL (dv/unit/refmodel/test_fec_vs_ref_rtl.py).
check "FEC decoder syndromes" ref_fec_dec our_fec_dec synd_check_o synd_parity_o
