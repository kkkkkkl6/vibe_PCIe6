"""Transmitter presets and coefficient rules at 32 and 64 GT/s (§4.2.4.1, Tables 8-1 and 8-2)."""

from __future__ import annotations

from .rates import R32G, R64G

Coef = tuple[int, int, int, int]          # magnitudes of C-2, C-1, C0, C+1

# Presets for FS = 24, LF = 8 (docs/design/phy_arch.md §11, from Tables 8-1 and 8-2)
PRESET_24: dict[int, list[Coef]] = {
    R32G: [(0, 0, 18, 6), (0, 0, 20, 4), (0, 0, 19, 5), (0, 0, 21, 3), (0, 0, 24, 0), (0, 2, 22, 0), (0, 3, 21, 0),
           (0, 2, 17, 5), (0, 3, 18, 3), (0, 4, 20, 0), (0, 0, 16, 8)],
    R64G: [(0, 0, 24, 0), (0, 2, 22, 0), (0, 4, 20, 0), (0, 0, 22, 2), (0, 0, 20, 4), (1, 5, 18, 0), (1, 3, 17, 3),
           (2, 5, 17, 0), (2, 6, 16, 0), (2, 6, 15, 1), (0, 0, 16, 8)]}


def preset_coef(rate: int, preset: int, fs: int) -> Coef:
    """Coefficients of a preset for a transmitter with this FS (a multiple of 24) and LF = FS / 3."""
    assert fs % 24 == 0
    return tuple(c * fs // 24 for c in PRESET_24[rate][preset])


def coef_legal(c: Coef, fs: int, lf: int) -> bool:
    """§4.2.4.1, rules a to d."""
    cm2, cm1, c0, cp1 = c
    return cm1 <= fs // 4 and sum(c) == fs and c0 - cm1 + cm2 - cp1 >= lf and cm2 <= fs // 8
