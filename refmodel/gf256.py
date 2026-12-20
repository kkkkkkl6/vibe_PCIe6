"""GF(2^8) arithmetic for the flit CRC and FEC.

The two codes use different fields (PCIe 6.0 §4.2.3.4.3, §4.2.3.4.4):
  CRC: primitive polynomial x^8 + x^5 + x^3 + x + 1          (0x12B)
  FEC: primitive polynomial x^8 + x^4 + x^3 + x^2 + 1        (0x11D)
A byte's value is its polynomial in alpha: bit k is the coefficient of alpha^k.
"""

from __future__ import annotations

from functools import lru_cache

POLY_CRC = 0x12B
POLY_FEC = 0x11D


class GF256:
    def __init__(self, poly: int):
        self.poly = poly
        self.exp = [0] * 512  # alpha^i, doubled to avoid a mod in mul
        self.log = [-1] * 256
        x = 1
        for i in range(255):
            self.exp[i] = x
            self.log[x] = i
            x <<= 1
            if x & 0x100:
                x ^= poly
        if x != 1:
            raise ValueError(f"{poly:#x} is not primitive")
        for i in range(255, 512):
            self.exp[i] = self.exp[i - 255]

    def mul(self, a: int, b: int) -> int:
        if a == 0 or b == 0:
            return 0
        return self.exp[self.log[a] + self.log[b]]

    def pow_alpha(self, n: int) -> int:
        return self.exp[n % 255]


@lru_cache(maxsize=None)
def field(poly: int) -> GF256:
    return GF256(poly)
