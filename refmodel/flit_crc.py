"""Flit CRC (PCIe 6.0 §4.2.3.4.3).

8 CRC bytes over flit bytes 0..241 (236 TLP bytes + 6 DLP bytes). The code is defined over
GF(2^8) with primitive polynomial x^8+x^5+x^3+x+1 and generator g(x) = (x+a)(x+a^2)...(x+a^8).

Convention (matches the generator matrix attached to the spec, Appendix K):
  * flit byte 0 is the highest-degree coefficient of the message polynomial a(x)
  * CRC = a(x) * x^8 mod g(x); its coefficient of x^k is flit byte 242 + k
"""

from __future__ import annotations

from functools import lru_cache

from refmodel.gf256 import POLY_CRC, field

CRC_IN_BYTES = 242
CRC_BYTES = 8


@lru_cache(maxsize=1)
def generator() -> tuple[int, ...]:
    """g(x) coefficients, highest degree first (leading 1 included)."""
    gf = field(POLY_CRC)
    g = [1]
    for i in range(1, 9):
        root = gf.pow_alpha(i)
        nxt = g + [0]
        for j, c in enumerate(g):
            nxt[j + 1] ^= gf.mul(c, root)
        g = nxt
    return tuple(g)


def crc8b(data: bytes) -> bytes:
    """Return the 8 CRC bytes for flit bytes 0..241, in flit order (byte 242 first)."""
    if len(data) != CRC_IN_BYTES:
        raise ValueError(f"expected {CRC_IN_BYTES} bytes, got {len(data)}")
    gf = field(POLY_CRC)
    g = generator()
    rem = [0] * CRC_BYTES  # rem[0] = x^7 coefficient ... rem[7] = x^0
    for b in data:
        fb = b ^ rem[0]
        rem = rem[1:] + [0]
        if fb:
            for j in range(CRC_BYTES):
                rem[j] ^= gf.mul(fb, g[j + 1])
    return bytes(reversed(rem))  # x^0 coefficient goes to byte 242
