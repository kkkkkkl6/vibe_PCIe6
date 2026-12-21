"""32 GT/s Lane coding reference model (128b/130b encoding, NRZ), written from PCIe 6.0 §4.2.2.

A Block is a 2-bit Sync Header {H1,H0} (H0 sent first; 01b = Ordered Set, 10b = Data, §4.2.2.1) and
16 symbols, each sent bit 0 first. Only a received SKP Ordered Set has another length.

  * Scrambling (§4.2.2.4): the per-Lane LFSR of refmodel/scrambler.py. The Sync Header is not
    scrambled and does not advance it. Data Blocks and TS symbols 1-13 are scrambled; TS symbols 14 and
    15 are scrambled unless they are DC Balance symbols. TS symbol 0, EIEOS, EIOS, SDS and SKP are not
    scrambled. The LFSR advances for every symbol of every Block except a SKP Ordered Set, and is
    re-seeded after an EIEOS.
  * Precoding (§4.2.2.5.1, Figure 4-20): only scrambled bits. TX: out = in ^ previous out; RX: out =
    in ^ previous in. The previous bit is 1b at each Block boundary.
  * DC Balance (§4.2.5.1): (number of 1s) - (number of 0s) on the wire over TS1 / TS2, saturating at
    +/-511. Checked after symbol 11: beyond 31 both symbols 14 and 15 are DC Balance symbols, beyond
    15 only symbol 15. Reset on exit from Electrical Idle and by an EIEOS after a Data Block.
  * Data Parity (§4.2.8.2): even parity of the Data Block payload after scrambling and before
    precoding; reset by an SDS and a Control SKP, not by a Standard SKP.

Ordered Sets: EIEOS (Table 4-37), EIOS (Table 4-32), SDS (Table 4-42), Standard and Control SKP (Tables
4-52, 4-53). The Control SKP carries the "No Command" margin fields (§4.2.18.1).
"""

from __future__ import annotations

from types import SimpleNamespace

from refmodel.fields_gen import CONSTANTS
from refmodel.pam4 import NO_COMMAND, margin_crc
from refmodel.scrambler import Lfsr128b

C = SimpleNamespace(**CONSTANTS)
DC_LIMIT = 511

# Table 4-21, common clock / SRNS, 128b/130b: flits between Ordered Sets in a Data Stream
OS_FLITS = {16: 374, 8: 187, 4: 93, 2: 46, 1: 23}


def _parity(x: int) -> int:
    return bin(x).count("1") & 1


# ---------------------------------------------------------------------------- Ordered Sets
def eieos() -> bytes:
    return (bytes(4) + bytes([0xFF] * 4)) * 2


def eios() -> bytes:
    return bytes([C.EIOS_128B] * 16)


def sds() -> bytes:
    return bytes([C.SDS_32G_ID] + [C.SDS_32G_BODY] * 15)


def skp_standard(lfsr: int, after_data: bool, parity: int, n: int = 3) -> bytes:
    """Standard SKP Ordered Set with 4*n SKP symbols (Table 4-52; a transmitter sends n = 3)."""
    top = parity if after_data else 1 - ((lfsr >> 22) & 1)
    return bytes([C.SKP_32G] * (4 * n) + [C.SKP_END, top << 7 | (lfsr >> 16) & 0x7F, (lfsr >> 8) & 0xFF, lfsr & 0xFF])


def skp_control(parity: int, n: int = 3, receiver=NO_COMMAND["receiver"], margin_type=NO_COMMAND["margin_type"],
                usage=NO_COMMAND["usage"], payload=NO_COMMAND["payload"]) -> bytes:
    """Control SKP Ordered Set with 4*n SKP symbols (Table 4-53). The Data Parity and both Retimer
    Data Parity bits carry this Port's parity."""
    lo = usage << 6 | margin_type << 3 | receiver         # symbol 4N+2 bits 6:0
    crc = margin_crc(payload << 7 | lo)
    mp = _parity(crc) ^ _parity(lo) ^ _parity(payload)    # Margin Parity
    return bytes([C.SKP_32G] * (4 * n) + [C.SKP_END_CTL, parity * 0xE0 | crc, mp << 7 | lo, payload])


def ts1_parity(sym6_9: bytes) -> int:
    """Symbol 9 bit 7 of a TS1: even parity over symbols 6-8 and symbol 9 bits 6:0 (Table 4-25)."""
    return _parity(int.from_bytes(sym6_9[:3], "big")) ^ _parity(sym6_9[3] & 0x7F)


def ts(ts2: bool, sym1_9: bytes) -> bytes:
    """Symbols 0-13 of a TS1 / TS2. For a TS1 the parity bit (symbol 9 bit 7) is computed here."""
    s = bytearray(sym1_9)
    assert len(s) == 9
    if not ts2:
        s[8] = (s[8] & 0x7F) | ts1_parity(bytes(s[5:9])) << 7
    return bytes([C.TS2_ID_128B if ts2 else C.TS1_ID_128B]) + bytes(s) + bytes([C.TS2_ID_SYM if ts2 else C.TS1_ID_SYM] * 4)


# ---------------------------------------------------------------------------- transmitter
class LaneTx:
    """One Lane's transmitter: Blocks in, serial bits out (self.bits, first bit first)."""

    def __init__(self, lane: int, precode: bool = False) -> None:
        self.lfsr = Lfsr128b(lane)
        self.precode = precode
        self.prev = 1
        self.dc = 0
        self.parity = 0
        self.last_data = False        # the prior Block was a Data Block
        self.bits: list[int] = []

    def exit_idle(self) -> None:
        self.dc = 0

    def _sync(self, h: int) -> None:
        self.bits += [h & 1, h >> 1]
        self.prev = 1

    def _sym(self, byte: int, scr: bool, adv: bool = True, ts: bool = False) -> int:
        """Send one symbol; returns it after scrambling, before precoding."""
        if scr:
            b = self.lfsr.scramble_byte(byte)
        else:
            b = byte
            if adv:
                self.lfsr.advance(8)
        for k in range(8):
            x = (b >> k) & 1
            if scr and self.precode:
                x ^= self.prev
                self.prev = x
            self.bits.append(x)
            if ts:
                self.dc = max(-DC_LIMIT, min(DC_LIMIT, self.dc + (1 if x else -1)))
        return b

    def _raw(self, os: bytes, adv: bool = True) -> None:
        self._sync(C.SYNC_OS)
        for x in os:
            self._sym(x, scr=False, adv=adv)
        self.last_data = False

    def send_ts(self, sym0_13: bytes) -> None:
        self._sync(C.SYNC_OS)
        ident = sym0_13[13]
        for k in range(12):
            self._sym(sym0_13[k], scr=k != 0, ts=True)
        dc = self.dc                                   # at the end of symbol 11
        for k in (12, 13):
            self._sym(sym0_13[k], scr=True, ts=True)
        if abs(dc) > 31:
            self._sym(C.DCB14_LESS1 if dc > 0 else C.DCB14_LESS0, scr=False, ts=True)
        else:
            self._sym(ident, scr=True, ts=True)
        if abs(dc) > 15:
            self._sym(C.DCB15_LESS1 if dc > 0 else C.DCB15_LESS0, scr=False, ts=True)
        else:
            self._sym(ident, scr=True, ts=True)
        self.last_data = False

    def send_eieos(self) -> None:
        after_data = self.last_data
        self._raw(eieos())
        self.lfsr.reset()
        if after_data:
            self.dc = 0

    def send_eios(self) -> None:
        self._raw(eios())

    def send_sds(self) -> None:
        self._raw(sds())
        self.parity = 0

    def send_skp(self, control: bool, n: int = 3) -> None:
        if control:
            self._raw(skp_control(self.parity, n), adv=False)
            self.parity = 0
        else:
            self._raw(skp_standard(self.lfsr.state, self.last_data, self.parity, n), adv=False)

    def send_data(self, data: bytes) -> None:
        """Data Stream bytes of this Lane, whole Blocks."""
        assert len(data) % 16 == 0
        for i in range(0, len(data), 16):
            self._sync(C.SYNC_DATA)
            for x in data[i:i + 16]:
                self.parity ^= _parity(self._sym(x, scr=True))
            self.last_data = True


# ---------------------------------------------------------------------------- receiver
def bits_to_bytes(bits: list[int]) -> bytes:
    assert len(bits) % 8 == 0
    return bytes(sum(b << k for k, b in enumerate(bits[i:i + 8])) for i in range(0, len(bits), 8))


class LaneRx:
    """One Lane's receiver after Block alignment. block(bits) takes a Sync Header and at least 24
    symbols of look-ahead (fewer at the end of the stream) and returns (kind, symbols, bits used):
    kind is "data", "ts1", "ts2", "eieos", "eios", "sds", "skp", "skpc", "bad_sync" or "unknown"."""

    def __init__(self, lane: int, precode: bool = False) -> None:
        self.lfsr = Lfsr128b(lane)
        self.precode = precode
        self.parity = 0

    def _descramble(self, bits: list[int], first: int) -> bytes:
        """Symbols of a Block; those from index `first` on are precoded and scrambled."""
        raw = bits_to_bytes(bits)
        out, prev = [], 1
        for k, b in enumerate(raw):
            if k < first:
                self.lfsr.advance(8)
                out.append(b)
                continue
            if self.precode:
                d = 0
                for j in range(8):
                    x = (b >> j) & 1
                    d |= (x ^ prev) << j
                    prev = x
                b = d
            self.wire.append(b)
            out.append(self.lfsr.descramble_byte(b))
        return bytes(out)

    def block(self, bits: list[int]) -> tuple[str, bytes, int]:
        h = bits[0] | bits[1] << 1
        pl = bits[2:130]
        raw = bits_to_bytes(pl)
        self.wire: list[int] = []        # scrambled symbols after undoing the precoding
        if h == C.SYNC_DATA:
            d = self._descramble(pl, 0)
            for b in self.wire:
                self.parity ^= _parity(b)
            return "data", d, 130
        if h != C.SYNC_OS:
            return "bad_sync", raw, 130
        if raw[0] == C.SKP_32G:
            long = bits_to_bytes(bits[2:2 + 8 * min(24, (len(bits) - 2) // 8)])
            for n in range(1, 6):
                if len(long) >= 4 * n + 4 and long[4 * n] in (C.SKP_END, C.SKP_END_CTL):
                    ctl = long[4 * n] == C.SKP_END_CTL
                    if ctl:
                        self.parity_seen, self.parity = self.parity, 0
                    return "skpc" if ctl else "skp", long[:4 * n + 4], 2 + 8 * (4 * n + 4)
            return "unknown", raw, 130
        if raw[0] in (C.TS1_ID_128B, C.TS2_ID_128B):
            return "ts1" if raw[0] == C.TS1_ID_128B else "ts2", self._descramble(pl, 1), 130
        if raw == eieos():
            self.lfsr.reset()
            return "eieos", raw, 130
        self.lfsr.advance(128)
        if raw[:4] == eios()[:4]:        # Symbols 0-3 decide (§4.2.5.3)
            return "eios", raw, 130
        if raw == sds():
            self.parity = 0
            return "sds", raw, 130
        return "unknown", raw, 130


def ts_valid(sym: bytes) -> bool:
    """A decoded TS1 needs the right parity (Table 4-25). Symbols 10-13 must be TS identifiers."""
    ts1 = sym[0] == C.TS1_ID_128B
    if ts1 and ts1_parity(sym[6:10]) != sym[9] >> 7:
        return False
    return all(x == (C.TS1_ID_SYM if ts1 else C.TS2_ID_SYM) for x in sym[10:14])
