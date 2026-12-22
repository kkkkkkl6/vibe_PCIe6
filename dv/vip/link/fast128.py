"""Faster versions of the reference lanes for long simulations at 32 and 64 GT/s.

Same classes as refmodel/nrz32.py and refmodel/pam4.py, but the scrambler steps a byte at a time with tables that
are built from the reference LFSR at import, and Data Stream bytes at 64 GT/s without precoding use byte tables.
dv/test/vip/test_fast128.py compares them with the reference lanes."""

from __future__ import annotations

from refmodel import nrz32, pam4
from refmodel.scrambler import LANE_SEEDS, Lfsr128b


def _tables() -> list[list[int]]:
    """The LFSR is linear: entry = keystream byte | next state << 8, XOR over the three state bytes."""
    lf = Lfsr128b(0)
    col = []
    for i in range(24):
        lf.state = 1 << i if i < 23 else 0
        ks = lf.scramble_byte(0)
        col.append(ks | lf.state << 8)
    out = []
    for part in range(3):
        t = [0] * 256
        for v in range(256):
            for k in range(8):
                if v >> k & 1:
                    t[v] ^= col[8 * part + k]
        out.append(t)
    return out


_T0, _T1, _T2 = _tables()
LEVELS = [bytes(v >> 2 * j & 3 for j in range(4)) for v in range(256)]       # byte -> 4 PAM4 levels / dibits
BITS = [bytes(v >> k & 1 for k in range(8)) for v in range(256)]             # byte -> 8 bits
_GRAY = [sum(pam4.gray(v >> 2 * j & 3) << 2 * j for j in range(4)) for v in range(256)]
_ODD = [bin(v).count("1") & 1 for v in range(256)]


class FastLfsr:
    __slots__ = ("seed", "state")

    def __init__(self, lane: int) -> None:
        self.seed = self.state = LANE_SEEDS[lane % 8]

    def reset(self) -> None:
        self.state = self.seed

    def scramble_byte(self, byte: int) -> int:
        s = self.state
        v = _T0[s & 255] ^ _T1[s >> 8 & 255] ^ _T2[s >> 16]
        self.state = v >> 8
        return byte ^ v & 255

    descramble_byte = scramble_byte

    def advance(self, nbits: int = 8) -> None:
        assert nbits % 8 == 0
        for _ in range(nbits // 8):
            self.scramble_byte(0)


class Tx32(nrz32.LaneTx):
    def __init__(self, lane: int, precode: bool = False) -> None:
        super().__init__(lane, precode)
        self.lfsr = FastLfsr(lane)


class Rx32(nrz32.LaneRx):
    def __init__(self, lane: int, precode: bool = False) -> None:
        super().__init__(lane, precode)
        self.lfsr = FastLfsr(lane)


class Tx64(pam4.LaneTx):
    def __init__(self, lane: int, precode: bool = False) -> None:
        super().__init__(lane, precode)
        self.lfsr = FastLfsr(lane)

    def send_data(self, data: bytes) -> None:
        if self.precode:
            super().send_data(data)
            return
        for x in data:
            b = self.lfsr.scramble_byte(x)
            self.parity ^= _ODD[b]
            self.levels += LEVELS[_GRAY[b]]
        self.t_prev, self.prev_pre = self.levels[-1], False


class Rx64(pam4.LaneRx):
    def __init__(self, lane: int, precode: bool = False) -> None:
        super().__init__(lane, precode)
        self.lfsr = FastLfsr(lane)

    def data(self, lv: list[int]) -> bytes:
        if self.precode:
            return super().data(lv)
        self.r_prev, self.prev_pre = lv[-1], False
        return bytes(self.lfsr.scramble_byte(_GRAY[lv[k] | lv[k + 1] << 2 | lv[k + 2] << 4 | lv[k + 3] << 6])
                     for k in range(0, len(lv), 4))


def unpack(bits: int, table: list[bytes], n: int) -> bytes:
    """`n` line bits -> one entry per bit (BITS) or per PAM4 level (LEVELS)."""
    raw = b"".join([table[x] for x in bits.to_bytes(8, "little")])
    return raw[:n] if table is BITS else raw[:n // 2]


def pack(chunk: list[int], width: int) -> int:
    """The reverse of unpack: entries of `width` bits, the first one in the lowest bits."""
    x = 0
    for v in reversed(chunk):
        x = x << width | v
    return x
