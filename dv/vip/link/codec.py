"""Symbol-level codec for the VIP link partner at 2.5 / 5 GT/s (8b/10b).

Symbols are ints: bits [7:0] = byte, bit 8 (K) = special (K) symbol. ERR (-1) marks a received
10-bit code that is invalid in both disparity columns.

Uses the reference model (refmodel/) only to build lookup tables once at import, so the per-symbol
work in the VIP is a dict lookup.
"""

from __future__ import annotations

from dataclasses import dataclass

from refmodel import enc8b10b as ref8b10b
from refmodel import fields
from refmodel.scrambler import Lfsr8b10b

K = 0x100
ERR = -1

COM = K | 0xBC  # K28.5  starts every Ordered Set; resets the scrambler
SKP = K | 0x1C  # K28.0  SKP Ordered Set filler; does not advance the scrambler
IDL = K | 0x7C  # K28.3  EIOS filler
PAD = K | 0xF7  # K23.7  Link / Lane number "not assigned"

TS1_ID = 0x4A   # D10.2  (§4.2.5.1, Table 4-25 symbols 6-15 at 2.5 / 5 GT/s)
TS2_ID = 0x45   # D5.2   (Table 4-26)

SKP_OS = (COM, SKP, SKP, SKP)   # transmitted SKP Ordered Set (§4.2.8.1)
EIOS = (COM, IDL, IDL, IDL)     # Electrical Idle Ordered Set (§4.2.5.3)
TS_LEN = 16

# ------------------------------------------------------------------ 8b/10b lookup tables

def _wire_order(code: int) -> int:
    """The reference model keeps bit 'a' as the MSB (spec column order); on the wire and on
    PIPE bit 0 = 'a' is sent first (PIPE Table 6-1). Reverse the 10 bits."""
    return int(f"{code:010b}"[::-1], 2)


ENC: dict[tuple[int, int], tuple[int, int]] = {}  # (symbol, rd) -> (10-bit code with bit 0 = a, new rd)
for _rd in (-1, 1):
    for _b in range(256):
        _c, _r = ref8b10b.encode(_b, False, _rd)
        ENC[(_b, _rd)] = (_wire_order(_c), _r)
    for _b in ref8b10b.K_CODES:
        _c, _r = ref8b10b.encode(_b, True, _rd)
        ENC[(K | _b, _rd)] = (_wire_order(_c), _r)

DEC: dict[tuple[int, int], tuple[int, int]] = {(c, rd): (s, rd2) for (s, rd), (c, rd2) in ENC.items()}

# Comma = first 7 bits (a..g) of K28.5 (bit 0 = a = first on the wire). 0011111 starts K28.5 with
# rd = -1 before it, 1100000 with rd = +1.
COMMA_RDN, COMMA_RDP = 0b1111100, 0b0000011


def _inverted_ids(byte: int) -> frozenset[int]:
    """What a receiver decodes for `byte` when the lane polarity is inverted."""
    out = set()
    for rd in (-1, 1):
        code = ENC[(byte, rd)][0] ^ 0x3FF
        for rd2 in (-1, 1):
            hit = DEC.get((code, rd2))
            if hit and not hit[0] & K:
                out.add(hit[0])
    return frozenset(out)


INV_TS1_IDS = _inverted_ids(TS1_ID)  # D21.5 (§4.2.5.5: polarity is detected from the TS identifiers)
INV_TS2_IDS = _inverted_ids(TS2_ID)

# ------------------------------------------------------------------ scrambler (§4.2.1.3)
# One table step = one symbol: (keystream byte, next LFSR state). Same polynomial and bit order
# as the reference model, precomputed for speed.

LFSR_SEED = 0xFFFF
_STEP8: list[tuple[int, int]] | None = None


def lfsr_table() -> list[tuple[int, int]]:
    global _STEP8
    if _STEP8 is None:
        lf = Lfsr8b10b()
        tab = []
        for s in range(1 << 16):
            lf.state = s
            ks = lf.scramble_byte(0)
            tab.append((ks, lf.state))
        _STEP8 = tab
    return _STEP8


# ------------------------------------------------------------------ training sets


def rate_id(flit_mode: bool, link_speeds: int, autonomous: int = 0, speed_change: int = 0) -> int:
    """TS symbol 4 (Data Rate Identifier), packed with the generated field definitions."""
    raw = fields.to_bytes("ts_common", fields.pack(
        "ts_common", flit_mode_supported=int(flit_mode), link_speeds=link_speeds,
        autonomous_change=autonomous, speed_change=speed_change))
    return raw[4]


@dataclass(frozen=True)
class TrainingSet:
    """A TS1 or TS2 Ordered Set at 2.5 / 5 GT/s. link / lane = None means PAD."""
    kind: int                 # 1 or 2
    link: int | None
    lane: int | None
    rate_id: int = 0          # symbol 4
    ctrl: int = 0             # symbol 5 (Training Control)
    n_fts: int = 0            # symbol 3

    @property
    def flit_mode_supported(self) -> bool:
        return bool(self.rate_id & 1)

    @property
    def compliance_receive(self) -> bool:
        return bool(self.ctrl >> 4 & 1)

    @property
    def loopback(self) -> bool:
        return bool(self.ctrl >> 2 & 1)

    @property
    def disable_link(self) -> bool:
        return bool(self.ctrl >> 1 & 1)

    @property
    def hot_reset(self) -> bool:
        return bool(self.ctrl & 1)

    def symbols(self) -> tuple[int, ...]:
        ident = TS1_ID if self.kind == 1 else TS2_ID
        return (COM,
                PAD if self.link is None else self.link,
                PAD if self.lane is None else self.lane,
                self.n_fts, self.rate_id, self.ctrl) + (ident,) * 10


def parse_ts(syms: list[int]) -> TrainingSet | None:
    """Decode 16 received symbols. None if it is not a well-formed TS1/TS2.
    Symbol 6 is not checked against the identifier (it carries EQ information in EQ TS)."""
    if len(syms) != TS_LEN or syms[0] != COM:
        return None
    ident = syms[7]
    if ident not in (TS1_ID, TS2_ID) or any(s != ident for s in syms[7:]) or syms[6] & K or syms[6] < 0:
        return None

    def num(s: int) -> int | None | bool:
        if s == PAD:
            return None
        return s if 0 <= s < 256 else False

    link, lane = num(syms[1]), num(syms[2])
    if link is False or lane is False or any(s & K or s < 0 for s in syms[3:6]):
        return None
    return TrainingSet(1 if ident == TS1_ID else 2, link, lane, syms[4], syms[5], syms[3])
