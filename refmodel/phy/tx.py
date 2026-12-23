"""Transmitter: 4-tap FFE in integers, presets, driver levels.

FIR (Figures 8-4, 8-5): the new symbol enters at C-2 (C-1 at 32 GT/s) and moves one tap per UI towards
C+1, so C-2 and C-1 act on symbols that are still to come (pre-cursors) and C+1 on the previous one:
    code[n] = C-2 * s[n+2] + C-1 * s[n+1] + C0 * s[n] + C+1 * s[n-1]
Coefficients are in units of 1/FS with |C-2| + |C-1| + C0 + |C+1| = FS = 24 (§4.2.4.1, phy_arch.md §11),
s is -3, -1, +1, +3, so the DAC code is an exact integer in -72..+72 (8 bits signed).
"""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

FS = 24
LF = 8
CODE_MAX = 3 * FS
SWING_V = 0.4          # level 3 without equalization is +400 mV differential (Figure 4-24)


class Coeffs(NamedTuple):
    cm2: int
    cm1: int
    c0: int
    cp1: int


# 64 GT/s, Table 8-2 in units of 1/24. Q10 is set by LF (note 2).
Q = {0: Coeffs(0, 0, 24, 0), 1: Coeffs(0, -2, 22, 0), 2: Coeffs(0, -4, 20, 0), 3: Coeffs(0, 0, 22, -2),
     4: Coeffs(0, 0, 20, -4), 5: Coeffs(1, -5, 18, 0), 6: Coeffs(1, -3, 17, -3), 7: Coeffs(2, -5, 17, 0),
     8: Coeffs(2, -6, 16, 0), 9: Coeffs(2, -6, 15, -1), 10: Coeffs(0, 0, 16, -8)}
# 32 GT/s, Table 8-1 rounded to 1/24. P10 is set by LF (note 2).
P = {0: Coeffs(0, 0, 18, -6), 1: Coeffs(0, 0, 20, -4), 2: Coeffs(0, 0, 19, -5), 3: Coeffs(0, 0, 21, -3),
     4: Coeffs(0, 0, 24, 0), 5: Coeffs(0, -2, 22, 0), 6: Coeffs(0, -3, 21, 0), 7: Coeffs(0, -2, 17, -5),
     8: Coeffs(0, -3, 18, -3), 9: Coeffs(0, -4, 20, 0), 10: Coeffs(0, 0, 16, -8)}
DEEMPH_2G5 = Coeffs(0, 0, 20, -4)      # -3.5 dB


def legal(c: Coeffs, fs: int = FS, lf: int = LF) -> bool:
    """Coefficient rules of §4.2.4.1 (full swing)."""
    return (c.cm2 >= 0 and c.cm1 <= 0 and c.cp1 <= 0 and c.c0 >= 0
            and abs(c.cm1) <= fs // 4 and abs(c.cm2) <= fs // 8
            and abs(c.cm2) + abs(c.cm1) + c.c0 + abs(c.cp1) == fs
            and c.c0 - abs(c.cm1) + abs(c.cm2) - abs(c.cp1) >= lf)


def ffe(sym: np.ndarray, c: Coeffs, idle: np.ndarray | None = None) -> np.ndarray:
    """DAC codes for symbol values sym. Symbols before the start and after the end count as 0.

    idle marks symbols in Electrical Idle: they count as 0 for their neighbors, and their own code is 0
    (no differential voltage, not even a pre- or post-cursor of a symbol next to them).
    """
    if idle is not None:
        idle = np.asarray(idle, dtype=bool)
        return np.where(idle, 0, ffe(np.where(idle, 0, sym), c))
    s = np.concatenate(([0], np.asarray(sym, dtype=np.int64), [0, 0]))
    n = len(sym)
    return c.cm2 * s[3:n + 3] + c.cm1 * s[2:n + 2] + c.c0 * s[1:n + 1] + c.cp1 * s[0:n]


def rlm(v: np.ndarray) -> float:
    """Level mismatch ratio of the four level voltages V0..V3 (Equation 8-8)."""
    mid = (v[0] + v[3]) / 2
    es1 = (v[1] - mid) / (v[0] - mid)
    es2 = (v[2] - mid) / (v[3] - mid)
    return min(3 * es1, 3 * es2, 2 - 3 * es1, 2 - 3 * es2)


def driver(code: np.ndarray, rlm_target: float = 1.0) -> np.ndarray:
    """DAC code to differential volts. rlm_target < 1 compresses the outer levels (odd symmetric cubic).

    With u = code / 72: v = 0.4 * (u + k * (u - u^3)), k chosen so that the levels +/-1/3 sit at
    rlm_target's position: ES = (2 - RLM) / 3 > 1/3, so (2 - RLM) / 3 = 1/3 + k * 8/27.
    """
    u = np.asarray(code, dtype=float) / CODE_MAX
    k = ((2 - rlm_target) / 3 - 1 / 3) * 27 / 8
    return SWING_V * (u + k * (u - u ** 3))
