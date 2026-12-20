"""Scramblers (PCIe 6.0 §4.2.1.3 for 2.5/5 GT/s, §4.2.2.4 for 8 GT/s and above, also 1b/1b).

Both are written as serial LFSRs straight from the polynomials in the spec. Appendix C's parallel
C code and example tables are used only as test vectors (dv/test/refmodel/test_scrambler.py).

State is an int: bit i = LFSR stage D(i). Data bits are scrambled LSB first: each data bit is
XORed with the top stage, then the LFSR advances one step (Galois form, feedback into the tap
stages and into D0).
"""

from __future__ import annotations


class _Lfsr:
    WIDTH = 0
    TAPS: tuple[int, ...] = ()  # exponents of the polynomial other than the top and +1

    def __init__(self, seed: int):
        self.seed = seed
        self.state = seed

    def reset(self) -> None:
        self.state = self.seed

    def _step(self) -> int:
        out = (self.state >> (self.WIDTH - 1)) & 1
        s = (self.state << 1) & ((1 << self.WIDTH) - 1)
        if out:
            s |= 1
            for t in self.TAPS:
                s ^= 1 << t
        self.state = s
        return out

    def advance(self, nbits: int = 8) -> None:
        for _ in range(nbits):
            self._step()

    def scramble_byte(self, byte: int) -> int:
        """XOR one byte with the LFSR output (LSB first) and advance 8 steps."""
        out = 0
        for k in range(8):
            out |= (((byte >> k) & 1) ^ self._step()) << k
        return out

    # Scrambling and descrambling are the same operation.
    descramble_byte = scramble_byte


class Lfsr8b10b(_Lfsr):
    """G(X) = X^16 + X^5 + X^4 + X^3 + 1, seed FFFFh. Reset by COM; not advanced on SKP;
    K symbols and Ordered Set symbols are not scrambled but still advance it."""
    WIDTH = 16
    TAPS = (3, 4, 5)

    def __init__(self) -> None:
        super().__init__(0xFFFF)


# Per-Lane seeds for 8 GT/s and above (§4.2.2.4), indexed by Lane number mod 8.
LANE_SEEDS = (0x1DBFBC, 0x0607BB, 0x1EC760, 0x18C0DB, 0x010F12, 0x19CFC9, 0x0277CE, 0x1BB807)


class Lfsr128b(_Lfsr):
    """G(X) = X^23 + X^21 + X^16 + X^8 + X^5 + X^2 + 1, seeded per Lane (used for 128b/130b and 1b/1b)."""
    WIDTH = 23
    TAPS = (2, 5, 8, 16, 21)

    def __init__(self, lane: int) -> None:
        super().__init__(LANE_SEEDS[lane % 8])
