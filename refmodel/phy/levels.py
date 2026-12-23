"""Bits, level numbers and symbol values.

A UI at 64 GT/s carries a 2-bit pair; on PIPE the pair is already the level number (Gray coding and
precoding are in the MAC). Figure 4-24: pair 00, 01, 10, 11 = level 0, 1, 2, 3 = -400, -133, +133,
+400 mV = DC balance value -3, -1, +1, +3. The symbol value used by the models is the DC balance value.
At 2.5 and 32 GT/s (NRZ) a UI carries one bit: 0 = level 0, 1 = level 3.

Bit order: bit 0 of a byte is sent first (PIPE Table 6-1); PAM4 symbol j of a byte is bits [2j+1:2j].
"""

from __future__ import annotations

import numpy as np

VALUE = np.array([-3, -1, 1, 3])       # Figure 4-24, by level number


def bits_to_levels(bits: np.ndarray, pam4: bool) -> np.ndarray:
    """Serial bits (first sent first) to level numbers 0..3."""
    bits = np.asarray(bits, dtype=np.int64)
    if not pam4:
        return bits * 3
    if len(bits) % 2:
        raise ValueError("PAM4 needs an even number of bits")
    return bits[0::2] + 2 * bits[1::2]


def levels_to_bits(levels: np.ndarray, pam4: bool) -> np.ndarray:
    """Inverse of bits_to_levels. In NRZ the upper bit of the level is the data bit."""
    levels = np.asarray(levels, dtype=np.int64)
    if not pam4:
        return levels >> 1
    out = np.empty(2 * len(levels), dtype=np.int64)
    out[0::2] = levels & 1
    out[1::2] = levels >> 1
    return out


def bytes_to_bits(data: bytes) -> np.ndarray:
    return np.unpackbits(np.frombuffer(data, dtype=np.uint8), bitorder="little").astype(np.int64)


PRBS_TAPS = {7: (7, 6), 15: (15, 14), 31: (31, 28)}     # x^7+x^6+1, x^15+x^14+1, x^31+x^28+1 (ITU-T O.150)


def prbs(order: int, n: int, seed: int = 1) -> np.ndarray:
    """n bits of PRBS7 / 15 / 31: b[i] = b[i - order] ^ b[i - tap]."""
    a, b = PRBS_TAPS[order]
    if not 0 < seed < (1 << order):
        raise ValueError("seed must be non-zero and fit in the register")
    out = np.empty(n + a, dtype=np.int64)
    out[:a] = [(seed >> i) & 1 for i in range(a)]
    i = a
    while i < len(out):                 # b elements at a time: all inputs already known
        m = min(b, len(out) - i)
        out[i:i + m] = out[i - a:i - a + m] ^ out[i - b:i - b + m]
        i += m
    return out[a:]
