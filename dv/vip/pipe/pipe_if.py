"""PIPE 7.1 SerDes-architecture signal bundle used by the VIP (docs/design/phy_arch.md §4-5).

80-bit TxData/RxData per lane at every rate. 2.5 GT/s: 10 bits per symbol, TxDataValid every other PCLK, 4
TxElecIdle bits per lane (one per 2 symbols). 32 and 64 GT/s: 8 bits in the low part of each 10-bit slice,
TxDataValid always 1; TxElecIdle has 4 bits (2 symbols each) at 32 GT/s and 2 bits (4 symbols each) at 64 GT/s."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from ..link.rates import R2G5, R32G, R64G

# PowerDown[3:0] encodings (PIPE Table 6-5 / phy_arch.md §5.2)
PD_CODE = {"P0": 0, "P1": 2, "P2": 3}
PD_NAME = {v: k for k, v in PD_CODE.items()}
RXSTATUS_DETECTED = 3   # RxStatus = 011b: receiver detected (PIPE Table 6-8)
RATE_2G5, WIDTH_80, PCLK_RATE_62M5 = R2G5, 3, 0
PCLK_RATE = {R2G5: 0, R32G: 3, R64G: 4}     # PCLK Rate code of each Rate (phy_arch.md §4)

DATA_BITS = 80          # bits per lane per TxData / RxData word
SYMS_PER_WORD = 8       # 8b/10b symbols per word
EI_BITS = 4             # TxElecIdle bits per lane; each covers 20 bits (2 symbols)
M80 = (1 << DATA_BITS) - 1

# TxElecIdle nibble -> valid mask of the 80 data bits (a 1 in TxElecIdle = that pair is idle)
EI_TO_VALID = [sum(((1 << 20) - 1) << (20 * k) for k in range(EI_BITS) if not ei >> k & 1) for ei in range(16)]


def valid_to_ei(valid: int) -> int:
    """80-bit valid mask -> TxElecIdle nibble (a pair is idle if its first symbol is idle)."""
    return sum(1 << k for k in range(EI_BITS) if not valid >> (20 * k) & 1)


def _ei_table(bits: int, span: int) -> list[int]:
    return [sum(((1 << span) - 1) << (span * k) for k in range(bits) if not ei >> k & 1) for ei in range(1 << bits)]


# 32 / 64 GT/s: TxElecIdle bits of a lane -> valid mask of the 64 line bits of a word
_EI_VALID_HS = {R32G: _ei_table(4, 16), R64G: _ei_table(2, 32)}


def ei_to_valid(ei: int, rate: int) -> int:
    if rate == R2G5:
        return EI_TO_VALID[ei]
    t = _EI_VALID_HS[rate]
    return t[ei & len(t) - 1]


def all_idle(tx_elec_idle: int, lanes: int, rate: int) -> bool:
    """Every transmitter is in Electrical Idle."""
    m = sum((3 if rate == R64G else 15) << 4 * i for i in range(lanes))
    return tx_elec_idle & m == m


def _spread(mask: int, step: int, lanes: int) -> int:
    return sum(mask << step * k for k in range(80 * lanes // step))


class SliceMap:
    """All lanes at once: 8 bits of each 10-bit slice <-> 64 bits at the bottom of each 80-bit lane."""

    def __init__(self, lanes: int) -> None:
        self.m10 = _spread(0xFF, 10, lanes)
        self.lo20, self.hi20 = _spread(0xFF, 20, lanes), _spread(0xFF << 8, 20, lanes)
        self.m20 = _spread(0xFFFF, 20, lanes)
        self.lo40, self.hi40 = _spread(0xFFFF, 40, lanes), _spread(0xFFFF << 16, 40, lanes)
        self.m40 = _spread((1 << 32) - 1, 40, lanes)
        self.lo80, self.hi80 = _spread((1 << 32) - 1, 80, lanes), _spread(((1 << 32) - 1) << 32, 80, lanes)

    def pack(self, x: int) -> int:
        x &= self.m10
        x = x & self.lo20 | x >> 2 & self.hi20
        x = x & self.lo40 | x >> 4 & self.hi40
        return x & self.lo80 | x >> 8 & self.hi80

    def unpack(self, x: int) -> int:
        x = x & self.lo80 | (x & self.hi80) << 8
        x = x & self.lo40 & self.m40 | (x & self.hi40) << 4
        return x & self.lo20 & self.m20 | (x & self.hi20) << 2


@dataclass
class PipeIf:
    dut: Any
    num_lanes: int

    def __getattr__(self, name: str):
        return getattr(self.dut, name)

    @staticmethod
    def lane(value: int, lane: int, width: int) -> int:
        return (value >> (lane * width)) & ((1 << width) - 1)
