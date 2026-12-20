"""PIPE 7.1 SerDes-architecture signal bundle used by the VIP (docs/design/phy_arch.md §4-5).

Only the v1 signals at 2.5 GT/s: 80-bit TxData/RxData per lane, TxDataValid strobe every other
PCLK, 4 TxElecIdle bits per lane (one per 2 symbols)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

# PowerDown[3:0] encodings (PIPE Table 6-5 / phy_arch.md §5.2)
PD_CODE = {"P0": 0, "P1": 2, "P2": 3}
PD_NAME = {v: k for k, v in PD_CODE.items()}
RXSTATUS_DETECTED = 3   # RxStatus = 011b: receiver detected (PIPE Table 6-8)
RATE_2G5, WIDTH_80, PCLK_RATE_62M5 = 0, 3, 0

DATA_BITS = 80          # bits per lane per TxData / RxData word
SYMS_PER_WORD = 8       # 8b/10b symbols per word
EI_BITS = 4             # TxElecIdle bits per lane; each covers 20 bits (2 symbols)
M80 = (1 << DATA_BITS) - 1

# TxElecIdle nibble -> valid mask of the 80 data bits (a 1 in TxElecIdle = that pair is idle)
EI_TO_VALID = [sum(((1 << 20) - 1) << (20 * k) for k in range(EI_BITS) if not ei >> k & 1) for ei in range(16)]


def valid_to_ei(valid: int) -> int:
    """80-bit valid mask -> TxElecIdle nibble (a pair is idle if its first symbol is idle)."""
    return sum(1 << k for k in range(EI_BITS) if not valid >> (20 * k) & 1)


@dataclass
class PipeIf:
    dut: Any
    num_lanes: int

    def __getattr__(self, name: str):
        return getattr(self.dut, name)

    @staticmethod
    def lane(value: int, lane: int, width: int) -> int:
        return (value >> (lane * width)) & ((1 << width) - 1)
