"""64 GT/s lane coding reference model (1b/1b encoding, PAM4), written from PCIe 6.0 §4.2.3.1.

Transmit path per Lane, per 2-bit "UI pair" (Figure 4-25):
    byte --scramble (LSB first, §4.2.2.4)--> G --Gray code--> P --precode (optional)--> T = PAM4 level
A UI carries bits [2j+1:2j] of a symbol, j = 0..3 in order (bit 0 first, little-endian); in a pair
the odd bit is G1 (MSB) and the even bit G0.

  * Gray coding only for scrambled pairs: P1 = G1, P0 = G1 ^ G0 (§4.2.3.1.3). Unscrambled pairs: P = G.
  * Precoding only for scrambled pairs, never for TS0: T = (P - T_prev) mod 4, with T_prev = 0 when the
    prior UI was not precoded (§4.2.3.1.4, Table 4-7). Receive: P' = (R + R_prev) mod 4 (Table 4-8).
  * TS0 symbols 1-7 are "half scrambled": all 8 bits scrambled, then each UI is forced to level 0 or 3
    by copying the odd bit into the even bit (§4.2.3.1.2); no Gray coding beyond that, no precoding.
  * The LFSR advances for every Ordered Set symbol except SKP; it is re-seeded after an EIEOS
    (§4.2.2.4). Data Stream symbols are all scrambled.
  * TS0/TS1/TS2: 8 symbols sent twice; Symbol 7/15 is the XOR of symbols 0-6 (scrambled; half
    scrambled for TS0), or a DC Balance symbol 00h / FFh sent unscrambled when the running DC
    Balance at the start of the TS is > +47 / < -47 (§4.2.5.1). The running DC Balance is the sum of
    -3/-1/+1/+3 for levels 0..3 over TS0/TS1/TS2 symbols, reset on exit from Electrical Idle and on an
    EIEOS after a Data Block.

Ordered Sets: EIEOS (Table 4-38), EIOS (Table 4-33), SDS (Table 4-43, sent twice), Control SKP (Table
4-54, 40 bytes with an 8-byte PHY payload). Without Lane Margining or Polling.Compliance the PHY Payload
Type is 1b, the LFSR payload (§4.2.8.4, Figure 4-58, Table 4-55); the Margin payload (Figure 4-57) is
kept for later use.
"""

from __future__ import annotations

from enum import Enum
from types import SimpleNamespace

from refmodel import fields
from refmodel.fields_gen import CONSTANTS
from refmodel.scrambler import Lfsr128b

C = SimpleNamespace(**CONSTANTS)
DC_VALUE = (-3, -1, 1, 3)          # Figure 4-24: DC balance value of levels 0..3
DC_LIMIT = 511                     # counters saturate at +/-511 (§4.2.5.1)


def gray(g: int) -> int:
    """§4.2.3.1.3: 00->00, 01->01, 10->11, 11->10. The receive side is the same function."""
    return (g & 2) | ((g >> 1) ^ g) & 1


def precode_tx(p: int, t_prev: int) -> int:
    """Table 4-7: T = (P - T_prev) mod 4."""
    return (p - t_prev) % 4


def precode_rx(r: int, r_prev: int) -> int:
    """Table 4-8: P' = (R + R_prev) mod 4."""
    return (r + r_prev) % 4


class Kind(Enum):
    RAW = 0       # unscrambled, LFSR advances (Ordered Set symbols)
    RAW_HOLD = 1  # unscrambled, LFSR does not advance (SKP Ordered Set, EIEOS)
    SCR = 2       # scrambled, Gray coded, precoded if enabled
    HALF = 3      # TS0: half scrambled


# ---------------------------------------------------------------------------- Ordered Sets
def eieos() -> bytes:
    return bytes([C.EIEOS_1B_LO] * 8 + [C.EIEOS_1B_HI] * 8)


def eios() -> bytes:
    return bytes([C.EIOS_1B_EVEN, C.EIOS_1B_ODD] * 8)


def sds() -> bytes:
    return bytes(([C.SDS_1B_ID] + [C.SDS_1B_BODY] * 3) * 4)


def margin_crc(d: int) -> int:
    """§4.2.8.2 equations over d[14:0] = {Margin Payload, Usage Model, Margin Type, Receiver Number}."""
    b = [(d >> i) & 1 for i in range(15)]
    eqs = ((0, 3, 5, 6, 9, 10, 11, 12, 13), (1, 4, 6, 7, 10, 11, 12, 13, 14), (0, 2, 3, 6, 7, 8, 9, 10, 14),
           (1, 3, 4, 7, 8, 9, 10, 11), (2, 4, 5, 8, 9, 10, 11, 12))
    crc = 0
    for k, idx in enumerate(eqs):
        v = 0
        for i in idx:
            v ^= b[i]
        crc |= v << k
    return crc


NO_COMMAND = dict(receiver=0b000, margin_type=0b111, usage=0, payload=0x9C)  # §4.2.18.1 "No Command"


def phy_payload(parity: int, receiver=0, margin_type=0b111, usage=0, payload=0x9C) -> int:
    """Figure 4-57, Margin PHY Payload (type 0): 64 bits, bit k = Phy Payload[k]. The Port, First and
    Second Retimer Data Parity bits all carry this Port's parity (§4.2.8.3)."""
    v = 0
    d = payload << 7 | usage << 6 | margin_type << 3 | receiver
    crc = margin_crc(d)
    for base in (0, 20, 40, 60):                  # Payload Type 0 + three parity bits, 4 copies
        v |= (parity * 0b1110) << base
    v |= crc << 8 | receiver << 13 | margin_type << 16 | usage << 19 | payload << 24
    v |= (crc & 0xF) << 36 | (crc >> 4) << 44 | receiver << 45 | margin_type << 48 | usage << 51 | payload << 52
    return v


def lfsr_payload(parity: int, lfsr: int) -> int:
    """Figure 4-58, LFSR PHY Payload (type 1): Phy Payload Type 1b and the three parity bits at bits
    0-3 (20-23, 40-43, 60-63); LFSR[15:0] at 4-19, LFSR[22:16] at 24-30, even parity of LFSR[22:0] at
    31; second copy LFSR[7:0] at 32-39, LFSR[22:8] at 44-58, parity at 59."""
    par_l = bin(lfsr).count("1") & 1
    v = 0
    for base in (0, 20, 40, 60):
        v |= (1 | parity * 0b1110) << base
    v |= (lfsr & 0xFFFF) << 4 | (lfsr >> 16) << 24 | par_l << 31
    v |= (lfsr & 0xFF) << 32 | (lfsr >> 8) << 44 | par_l << 59
    return v


def skp(parity: int, lfsr: int = 0, ts0: bool = False) -> bytes:
    """Control SKP Ordered Set, 40 bytes (Table 4-54): LFSR payload with this Lane's scrambler LFSR.
    While TS0 is sent the payload is F0h bytes."""
    body = C.SKP_1B.to_bytes(4, "big") * 6 + C.SKP_END_1B.to_bytes(4, "big") * 2
    pl = bytes([0xF0] * 8) if ts0 else lfsr_payload(parity, lfsr).to_bytes(8, "little")
    return body + pl


def ts_half(struct: str, **f) -> bytes:
    """Symbols 0-6 of a TS1/TS2 ("ts_1b1b") or TS0 ("ts0"); symbol 7 is added by the transmitter."""
    return fields.to_bytes(struct, fields.pack(struct, **f))[:7]


# ---------------------------------------------------------------------------- transmitter
class LaneTx:
    """One Lane's 1b/1b transmitter: symbols in, PAM4 levels (0..3) out, 4 per symbol."""

    def __init__(self, lane: int, precode: bool = False) -> None:
        self.lfsr = Lfsr128b(lane)
        self.precode = precode
        self.t_prev = 0
        self.prev_pre = False      # the prior UI was precoded
        self.dc = 0                # running DC Balance (TS0/TS1/TS2 only)
        self.parity = 0            # Data Parity since the last SDS / SKP (§4.2.8.3)
        self.levels: list[int] = []

    def exit_idle(self) -> None:
        self.dc = 0
        self.prev_pre = False

    def _sym(self, byte: int, kind: Kind, ts: bool = False) -> int:
        """Send one symbol; returns the byte after scrambling (for the Data Parity)."""
        if kind in (Kind.SCR, Kind.HALF):
            b = self.lfsr.scramble_byte(byte)
        else:
            b = byte
            if kind == Kind.RAW:
                self.lfsr.advance(8)
        for j in range(4):
            g = (b >> (2 * j)) & 3
            pre = False
            if kind == Kind.HALF:
                t = 3 if g & 2 else 0
            elif kind == Kind.SCR:
                p = gray(g)
                if self.precode:
                    t = precode_tx(p, self.t_prev if self.prev_pre else 0)
                    pre = True
                else:
                    t = p
            else:
                t = g
            self.t_prev, self.prev_pre = t, pre
            if ts:
                self.dc = max(-DC_LIMIT, min(DC_LIMIT, self.dc + DC_VALUE[t]))
            self.levels.append(t)
        return b

    # --- Ordered Sets
    def send_ts(self, half: bytes, ts0: bool = False) -> None:
        """A TS1/TS2 (half = symbols 0-6 from ts_half("ts_1b1b")) or TS0 (ts0=True)."""
        if self.dc > 47:
            last, lk = 0x00, Kind.RAW
        elif self.dc < -47:
            last, lk = 0xFF, Kind.RAW
        else:
            last = 0
            for x in half:
                last ^= x
            lk = Kind.HALF if ts0 else Kind.SCR
        body = Kind.HALF if ts0 else Kind.SCR
        for _ in range(2):
            self._sym(half[0], Kind.RAW, ts=True)
            for x in half[1:]:
                self._sym(x, body, ts=True)
            self._sym(last, lk, ts=True)

    def send_eieos(self, after_data: bool = False) -> None:
        for x in eieos():
            self._sym(x, Kind.RAW_HOLD)
        self.lfsr.reset()          # initialized after the last EIEOS symbol (§4.2.2.4)
        if after_data:
            self.dc = 0

    def send_eios(self) -> None:
        for x in eios():
            self._sym(x, Kind.RAW)

    def send_sds(self) -> None:
        for x in sds() * 2:        # two back to back in 1b/1b (§4.2.5.7)
            self._sym(x, Kind.RAW)
        self.parity = 0

    def send_skp(self, ts0: bool = False) -> None:
        for x in skp(self.parity, self.lfsr.state, ts0):
            self._sym(x, Kind.RAW_HOLD)
        self.parity = 0

    def send_data(self, data: bytes) -> None:
        """Data Stream bytes of this Lane (flit bytes after striping)."""
        for x in data:
            b = self._sym(x, Kind.SCR)
            self.parity ^= bin(b).count("1") & 1     # even parity after scrambling (§4.2.8.3)


def levels_to_bytes(levels: list[int]) -> bytes:
    """PIPE TxData at 64 GT/s: byte bits [2j+1:2j] = level of UI j (phy_arch.md §4)."""
    assert len(levels) % 4 == 0
    return bytes(sum(levels[4 * k + j] << (2 * j) for j in range(4)) for k in range(len(levels) // 4))


def bytes_to_levels(b: bytes) -> list[int]:
    return [(x >> (2 * j)) & 3 for x in b for j in range(4)]


# ---------------------------------------------------------------------------- receiver
class LaneRx:
    """One Lane's 1b/1b receiver after Block alignment: the caller says what each 16-byte block (or
    data byte) is, as a Receiver knows from symbol 0 of a block and from the Data Stream schedule.
    raw(levels) gives the unscrambled bytes; ts()/data() undo precoding, Gray coding and scrambling."""

    def __init__(self, lane: int, precode: bool = False) -> None:
        self.lfsr = Lfsr128b(lane)
        self.precode = precode
        self.r_prev = 0
        self.prev_pre = False

    def _sym(self, lv: list[int], kind: Kind) -> int:
        b = 0
        for j, r in enumerate(lv):
            pre = False
            if kind == Kind.SCR:
                p = precode_rx(r, self.r_prev if self.prev_pre else 0) if self.precode else r
                pre = self.precode
                g = gray(p)
            elif kind == Kind.HALF:
                g = 2 if r == 3 else 0           # only the odd bit carries information
            else:
                g = r
            self.r_prev, self.prev_pre = r, pre
            b |= g << (2 * j)
        if kind in (Kind.SCR, Kind.HALF):
            b = self.lfsr.descramble_byte(b)
            if kind == Kind.HALF:
                b &= 0xAA                         # even bits are ignored (§4.2.5.1)
        elif kind == Kind.RAW:
            self.lfsr.advance(8)
        return b

    def raw_bytes(self, lv: list[int]) -> bytes:
        return levels_to_bytes(lv)

    def ts(self, lv: list[int]) -> tuple[bytes, bool, tuple[bool, bool]]:
        """64 levels of a TS0/TS1/TS2 -> (16 decoded symbols with even bits of TS0 symbols 1-7
        cleared, True if it is a TS0, per half: symbol 7/15 was a DC Balance symbol). DC Balance
        symbols are recognized before decoding."""
        raw = levels_to_bytes(lv)
        ts0 = raw[0] == C.TS0_ID or raw[8] == C.TS0_ID
        body = Kind.HALF if ts0 else Kind.SCR
        out = []
        for k in range(16):
            sl = lv[4 * k:4 * k + 4]
            if k in (0, 8):
                kind = Kind.RAW
            elif k in (7, 15) and raw[k] in (0x00, 0xFF):
                kind = Kind.RAW                   # DC Balance symbol, not scrambled
            else:
                kind = body
            out.append(self._sym(sl, kind))
        return bytes(out), ts0, (raw[7] in (0x00, 0xFF), raw[15] in (0x00, 0xFF))

    def hold(self, lv: list[int]) -> bytes:
        """EIEOS / SKP: no descrambling, LFSR not advanced (an EIEOS re-seeds it: call reseed())."""
        self.prev_pre = False          # the next precoded UI follows an unscrambled one (§4.2.3.1.4)
        return levels_to_bytes(lv)

    def os_raw(self, lv: list[int]) -> bytes:
        """EIOS / SDS: unscrambled, LFSR advances."""
        out = levels_to_bytes(lv)
        self.lfsr.advance(8 * len(out))
        self.prev_pre = False
        return out

    def reseed(self) -> None:
        self.lfsr.reset()
        self.prev_pre = False

    def data(self, lv: list[int]) -> bytes:
        """Data Stream bytes. self.scrambled holds the same bytes before descrambling (they carry the
        Data Parity, §4.2.8.3)."""
        self.scrambled = []
        out = []
        for k in range(len(lv) // 4):
            before = self.lfsr.state
            b = self._sym(lv[4 * k:4 * k + 4], Kind.SCR)
            probe = Lfsr128b(0)
            probe.state = before
            self.scrambled.append(probe.scramble_byte(b))   # re-scramble = the byte on the wire
            out.append(b)
        return bytes(out)


def ts_half_valid(sym: bytes, h: int, dc: bool) -> bool:
    """§4.2.5.1: half h (0 or 1) of a decoded TS is valid when its symbol 0 is a TS0/TS1/TS2 identifier,
    symbols 0-7 pass the parity check, and symbol 7 was not a DC Balance pattern (dc, from ts())."""
    if dc:
        return False
    s = sym[8 * h:8 * h + 8]
    if s[0] not in (C.TS0_ID, C.TS1_ID_1B, C.TS2_ID_1B):
        return False
    x = 0
    for v in s[:7]:
        x ^= v
    mask = 0xAA if s[0] == C.TS0_ID else 0xFF
    return (x & mask) == (s[7] & mask)
