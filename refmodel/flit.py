"""Flit build / check and TLP packing (PCIe 6.0 §4.2.3.4).

256-byte flit:  TLP bytes 0..235 | DLP 236..241 | CRC 242..249 | ECC 250..255

Packing rules modeled here (§4.2.3.4.1):
  * TLPs fill the TLP bytes back to back and may continue into the next flit.
  * With nothing to send, the transmitter sends 1-DW NOP TLPs; once a NOP is sent, NOPs continue
    up to the next 4-DW boundary in the flit (or the end of the TLP bytes, whichever comes first).
  * At most 8 non-NOP TLPs (counting partial ones) may start or continue in each flit half:
    DW 0..31 (bytes 0..127) and DW 32..58 (bytes 128..235). When a half is full, the packer fills
    the rest of that half with NOPs.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from refmodel import fields, flit_crc, flit_fec
from refmodel.tlp import NOP_DW, is_prefix_type, size_dw

FLIT_BYTES = 256
TLP_BYTES = 236
TLP_DW = TLP_BYTES // 4          # 59
DLP_OFFSET, CRC_OFFSET, ECC_OFFSET = 236, 242, 250
HALF_DW = 32                     # first half = DW 0..31
MAX_TLPS_PER_HALF = 8


# ----------------------------------------------------------------------------- whole flit


def build(tlp_bytes: bytes, dlp: dict | bytes) -> bytes:
    """Make a full 256-byte flit from 236 TLP bytes and the DLP (fields dict or 6 bytes)."""
    if len(tlp_bytes) != TLP_BYTES:
        raise ValueError(f"expected {TLP_BYTES} TLP bytes")
    dlp_b = dlp if isinstance(dlp, (bytes, bytearray)) else fields.to_bytes("dlp", fields.pack("dlp", dlp))
    body = bytes(tlp_bytes) + bytes(dlp_b)
    return flit_fec.encode(body + flit_crc.crc8b(body))


@dataclass
class FlitCheck:
    tlp_bytes: bytes
    dlp: dict
    crc_ok: bool
    fec: list  # per-group flit_fec.GroupResult

    @property
    def valid(self) -> bool:
        """Valid = CRC good after FEC correction and no group uncorrectable (§4.2.3.4.2)."""
        return self.crc_ok and not any(g.unc_error for g in self.fec)


def check(flit: bytes) -> FlitCheck:
    corrected, groups = flit_fec.decode(flit)
    crc_ok = flit_crc.crc8b(corrected[:CRC_OFFSET]) == corrected[CRC_OFFSET:ECC_OFFSET]
    dlp = fields.unpack("dlp", corrected[DLP_OFFSET:CRC_OFFSET])
    return FlitCheck(corrected[:TLP_BYTES], dlp, crc_ok, groups)


# ----------------------------------------------------------------------------- TX packing


@dataclass
class _Slot:
    kind: str   # "tlp" or "nop"
    ref: int    # TLP id (index of the TLP in push order), -1 for NOP
    dw: int     # DW index inside that TLP


@dataclass
class FlitPacker:
    """Packs TLPs into the TLP bytes of consecutive flits.

    push(tlp_bytes) queues a TLP; idle() tells the packer that nothing is ready now (it sends
    NOPs to the next 4-DW boundary). Finished flits are returned by flits_ready()."""
    _cur: list[bytes] = field(default_factory=list)       # DWs of the flit being filled
    _cur_slots: list[_Slot] = field(default_factory=list)
    _half_tlps: set = field(default_factory=set)          # TLP ids touching the current half
    _done: list[tuple[bytes, list[_Slot]]] = field(default_factory=list)
    _next_id: int = 0

    def _emit(self, dw: bytes, slot: _Slot) -> None:
        pos = len(self._cur)
        if pos == HALF_DW:
            self._half_tlps = set()
        if slot.kind == "tlp":
            self._half_tlps.add(slot.ref)
        self._cur.append(dw)
        self._cur_slots.append(slot)
        if len(self._cur) == TLP_DW:
            self._done.append((b"".join(self._cur), self._cur_slots))
            self._cur, self._cur_slots, self._half_tlps = [], [], set()

    def _half_end(self) -> int:
        return HALF_DW if len(self._cur) < HALF_DW else TLP_DW

    def _pad_nops_to(self, end: int) -> None:
        while len(self._cur) and len(self._cur) < end:
            self._emit(NOP_DW, _Slot("nop", -1, 0))

    def idle(self) -> None:
        """Nothing to send: one NOP, then NOPs up to the next 4-DW boundary (or end of TLP bytes)."""
        self._emit(NOP_DW, _Slot("nop", -1, 0))
        while len(self._cur) % 4 and len(self._cur) != 0:
            self._emit(NOP_DW, _Slot("nop", -1, 0))

    def push(self, tlp: bytes) -> int:
        """Queue one TLP (including any local prefixes). Returns its id."""
        if len(tlp) % 4:
            raise ValueError("TLP must be whole DW")
        tid = self._next_id
        self._next_id += 1
        # A new TLP may not be the 9th TLP in this flit half: fill the half with NOPs first.
        if len(self._half_tlps) >= MAX_TLPS_PER_HALF:
            end = self._half_end()
            while len(self._cur) < end and len(self._cur) != 0:
                self._emit(NOP_DW, _Slot("nop", -1, 0))
        for i in range(len(tlp) // 4):
            # A TLP that runs on into the next half or flit also counts as one TLP there (_emit).
            self._emit(tlp[4 * i:4 * i + 4], _Slot("tlp", tid, i))
        return tid

    def flits_ready(self) -> list[tuple[bytes, list[_Slot]]]:
        """Return finished flits as (236 TLP bytes, per-DW slot info) and forget them."""
        out, self._done = self._done, []
        return out

    def flush(self) -> None:
        """Fill the current flit with NOPs (if it has started)."""
        self._pad_nops_to(TLP_DW)


# ----------------------------------------------------------------------------- RX unpacking


@dataclass
class TlpExtractor:
    """Rebuilds TLPs from the TLP bytes of consecutive valid flits, using the size in each header.
    Local prefixes (1 DW each) are kept and returned in front of the TLP that follows them, even
    when that TLP starts in the next flit."""
    _partial: bytearray = field(default_factory=bytearray)
    _prefixes: bytearray = field(default_factory=bytearray)
    _need: int = 0  # bytes still needed for the TLP in _partial

    def feed(self, tlp_bytes: bytes) -> list[bytes]:
        out = []
        pos = 0
        while pos < len(tlp_bytes):
            if self._need == 0:
                first = tlp_bytes[pos:pos + 4]
                if first == NOP_DW:
                    pos += 4
                    continue
                if is_prefix_type(first[0]):
                    self._prefixes += first
                    pos += 4
                    continue
                self._partial = bytearray(self._prefixes)
                self._prefixes = bytearray()
                self._need = 4 * size_dw(first)
            take = min(self._need, len(tlp_bytes) - pos)
            self._partial += tlp_bytes[pos:pos + take]
            self._need -= take
            pos += take
            if self._need == 0:
                out.append(bytes(self._partial))
        return out
