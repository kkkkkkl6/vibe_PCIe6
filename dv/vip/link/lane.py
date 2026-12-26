"""Per-lane transmit and receive logic of the VIP link partner (8b/10b).

Bit streams are passed as (bits, valid, n): `n` bits, bit 0 first on the wire; a 0 in `valid`
means the line is in Electrical Idle for that bit (no signal).

LaneRx   bits -> symbol lock (comma alignment), polarity inversion, 8b/10b decode    §4.2.1.1, §4.2.5.5
LaneParser symbols -> Ordered Sets (TS1/TS2, SKP, EIOS) and descrambled data bytes      §4.2.1.3, §4.2.5, §4.2.8
"""

from __future__ import annotations

from .codec import (COM, COMMA_RDN, COMMA_RDP, DEC, ENC, ERR, IDL, INV_TS1_IDS, INV_TS2_IDS, K,
                    LFSR_SEED, SKP, TS_LEN, lfsr_table, parse_ts)

MAX_RX_SKP = 5  # a received SKP Ordered Set has 1 to 5 SKP symbols (§4.2.8.1)


DEC_TX = {(code, rd): (sym & 0xFF, bool(sym >> 8)) for (sym, rd), (code, _) in ENC.items()}   # (code as sent, disparity before)


class LaneTx:
    """8b/10b encoder with its running disparity."""
    __slots__ = ("rd",)

    def __init__(self) -> None:
        self.rd = -1

    def encode(self, sym: int) -> int:
        code, self.rd = ENC[(sym, self.rd)]
        return code


class LaneRx:
    """Symbol lock, polarity and 8b/10b decode for one lane."""

    LOSE_LOCK_ERRORS = 4  # consecutive bad codes that drop symbol lock

    def __init__(self) -> None:
        self.invert = False
        self.code_errors = 0
        self.disparity_errors = 0
        self.reset()

    def reset(self) -> None:
        """Back to unlocked (e.g. after Electrical Idle)."""
        self.buf = self.vbuf = self.nb = 0
        self.locked = False
        self.rd = -1
        self._bad_run = 0
        self._last = None        # the symbol before (10 bits), None after lock
        self._stray = None       # position of a comma seen off the symbol boundary

    def flip_polarity(self) -> None:
        self.invert = not self.invert
        self.buf ^= self.vbuf
        self.locked = False

    def push(self, bits: int, valid: int, n: int) -> list[int]:
        """Add n bits from the line. Returns the symbols completed (ERR for bad codes)."""
        if self.invert:
            bits ^= valid
        self.buf |= (bits & valid) << self.nb
        self.vbuf |= valid << self.nb
        self.nb += n
        out: list[int] = []
        while True:
            if not self.locked and not self._find_comma():
                return out
            while self.nb >= 10:
                code, v = self.buf & 0x3FF, self.vbuf & 0x3FF
                self.buf >>= 10
                self.vbuf >>= 10
                self.nb -= 10
                if v != 0x3FF:            # Electrical Idle inside the symbol: lock is lost
                    self.locked = False
                    break
                if self._stray_comma(code):
                    self.locked = False
                    break
                hit = DEC.get((code, self.rd))
                if hit is None:
                    hit = DEC.get((code, -self.rd))
                    if hit is None:
                        self.code_errors += 1
                        out.append(ERR)
                        self._bad_run += 1
                        if self._bad_run >= self.LOSE_LOCK_ERRORS:
                            self.locked = False
                            break
                        continue
                    self.disparity_errors += 1
                self._bad_run = 0
                sym, self.rd = hit
                out.append(sym)
            else:
                return out

    def _stray_comma(self, code: int) -> bool:
        """A comma is only valid at a symbol boundary (§4.2.1.1). True when two in a row are at the same other
        position: the lock was taken on a false comma. (Such a stream can decode without a code error.)"""
        last, self._last = self._last, code
        if code & 0x7F in (COMMA_RDN, COMMA_RDP):
            self._stray = None
        elif last is not None:
            two = last | code << 10
            for p in range(1, 10):
                if (two >> p) & 0x7F in (COMMA_RDN, COMMA_RDP):
                    if self._stray == p:
                        return True
                    self._stray = p
                    break
        return False

    def _find_comma(self) -> bool:
        for p in range(self.nb - 6):
            if (self.vbuf >> p) & 0x7F == 0x7F:
                w = (self.buf >> p) & 0x7F
                if w in (COMMA_RDN, COMMA_RDP):
                    self.buf >>= p
                    self.vbuf >>= p
                    self.nb -= p
                    self.locked = True
                    self.rd = -1 if w == COMMA_RDN else 1
                    self._bad_run = 0
                    self._last = self._stray = None
                    return True
        drop = max(self.nb - 6, 0)
        self.buf >>= drop
        self.vbuf >>= drop
        self.nb -= drop
        return False


class LaneParser:
    """Splits the (deskewed) symbol stream of one lane into Ordered Sets and data bytes.

    Events returned by feed():
      ("TS", TrainingSet, t_com)   t_com = arrival time of its COM (before the deskew FIFO)
      ("SKP",)  ("EIOS",)
      ("D", byte)                  descrambled data byte
      ("ERR", reason)
      ("POL",)                     inverted TS identifiers seen: the lane polarity must be flipped
    """

    def __init__(self) -> None:
        self._lfsr_tab = lfsr_table()
        self.scramble = True
        self.reset()

    def reset(self) -> None:
        self.os: list[int] = []
        self.mode = ""
        self.t_com = 0
        self.lfsr = LFSR_SEED

    def _advance(self) -> int:
        ks, self.lfsr = self._lfsr_tab[self.lfsr]
        return ks

    def feed(self, sym: int, t_arr: int) -> list[tuple]:
        ev: list[tuple] = []
        if self.os:
            if self.mode == "SKP":
                if sym == SKP and len(self.os) <= MAX_RX_SKP:
                    self.os.append(sym)
                    return ev
                ev.append(("SKP",) if sym != SKP else ("ERR", "SKP too long"))
                self.os = []
                if sym == SKP:
                    return ev
            else:
                if len(self.os) == 1:
                    self.mode = "SKP" if sym == SKP else "EIOS" if sym == IDL else "TS"
                    if self.mode == "SKP":      # SKP symbols do not advance the LFSR
                        self.os.append(sym)
                        return ev
                if sym == COM:
                    ev.append(("ERR", f"{self.mode} cut short"))
                    self.os = []
                else:
                    self.os.append(sym)
                    self._advance()
                    if self.mode == "EIOS" and len(self.os) == 4:
                        ev.append(("EIOS",) if all(s == IDL for s in self.os[1:]) else ("ERR", "bad EIOS"))
                        self.os = []
                    elif self.mode == "TS" and len(self.os) == TS_LEN:
                        ev.append(self._end_ts())
                        self.os = []
                    return ev
        # not inside an Ordered Set
        if sym == COM:
            self.os = [sym]
            self.mode = ""
            self.t_com = t_arr
            self.lfsr = LFSR_SEED       # COM initializes the LFSR
        elif sym == ERR:
            self._advance()
            ev.append(("ERR", "code error"))
        elif sym & K:
            self._advance()
            ev.append(("ERR", f"unexpected K symbol {sym & 0xFF:02X}h"))
        else:
            ks = self._advance()
            ev.append(("D", sym ^ ks if self.scramble else sym))
        return ev

    def _end_ts(self) -> tuple:
        ts = parse_ts(self.os)
        if ts is not None:
            return ("TS", ts, self.t_com)
        ids = self.os[7:]
        if all(s in INV_TS1_IDS for s in ids) or all(s in INV_TS2_IDS for s in ids):
            return ("POL",)
        return ("ERR", "bad TS")
