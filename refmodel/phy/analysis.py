"""Error rate formulas, statistical eye, eye height."""

from __future__ import annotations

import math

import numpy as np


def q_func(x: float) -> float:
    return 0.5 * math.erfc(x / math.sqrt(2))


def ser_awgn(half_gap: float, sigma: float, pam4: bool = True) -> float:
    """Symbol error rate with Gaussian noise only: 2 (M - 1) / M * Q(d / sigma), d = half the level spacing."""
    m = 4 if pam4 else 2
    return 2 * (m - 1) / m * q_func(half_gap / sigma)


def binomial_band(p: float, n: int, z: float = 1.96) -> tuple[float, float]:
    """Band that holds the measured rate of n trials with true rate p (z = 1.96: 95 %)."""
    s = z * math.sqrt(p * (1 - p) / n)
    return p - s, p + s


def isi_pdf(isi: np.ndarray, pam4: bool = True, bins: int = 4001, span: float = 4.0) -> tuple[np.ndarray, np.ndarray]:
    """Distribution of sum(h_k * s_k) for independent random symbols s_k. Grid -span .. +span."""
    grid = np.linspace(-span, span, bins)
    step = grid[1] - grid[0]
    pdf = np.zeros(bins)
    pdf[bins // 2] = 1.0
    for h in isi:
        new = np.zeros(bins)
        for v in ((-3, -1, 1, 3) if pam4 else (-3, 3)):
            shift = h * v / step
            lo = math.floor(shift)
            frac = shift - lo
            for off, w in ((lo, 1 - frac), (lo + 1, frac)):
                if abs(off) < bins and w:
                    if off >= 0:
                        new[off:] += w * pdf[:bins - off]
                    else:
                        new[:off] += w * pdf[-off:]
        pdf = new / (4 if pam4 else 2)
    return grid, pdf


def ser_statistical(isi: np.ndarray, sigma: float, pam4: bool = True, main: float = 1.0) -> float:
    """Symbol error rate from residual ISI (as a fraction of one symbol unit) and Gaussian noise.

    Symbol values are +/-1, +/-3, so half the level spacing is `main`. Decisions fed back by the DFE are
    taken as correct, so error bursts are not included.
    """
    grid, pdf = isi_pdf(isi, pam4)
    d = main if pam4 else 3 * main
    m = 4 if pam4 else 2
    q = np.array([q_func((d - g) / sigma) for g in grid])
    return float(2 * (m - 1) / m * np.dot(pdf, q))


def eye_heights(y: np.ndarray, sent: np.ndarray, pam4: bool = True) -> list[float]:
    """Height of each eye, bottom to top: lowest sample of the upper level - highest of the lower one."""
    vals = (-3, -1, 1, 3) if pam4 else (-3, 3)
    groups = [y[sent == v] for v in vals]
    return [float(hi.min() - lo.max()) for lo, hi in zip(groups, groups[1:])]


def smallest_eye(y: np.ndarray, sent: np.ndarray, target: int, pam4: bool = True) -> int:
    """255 * smallest eye height / ideal eye height, limited to 0..255 (diagnostic, rx.EyeResult.smallest_eye)."""
    ideal = 2 * target * (1 if pam4 else 3)
    return int(max(0, min(255, round(255 * min(eye_heights(y, sent, pam4)) / ideal))))
