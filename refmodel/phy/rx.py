"""Receiver data path in integers: ADC, FFE, DFE, slicer and sign-sign LMS. One 32-symbol block per call.

Formats (phy_model.md §4)
  ADC      6 bits, codes -32..31 at the middle of each step; the data path uses x = 2 * code + 1 (odd, 7 bits)
  FFE      y[n] = (sum over k = -3..8 of tap[k] * x[n - k] + 8) >> 4, limited to 10 bits; taps 8 bits signed
  DFE      z[n] = y[n] - d1 * s[n-1]
  Slicer   symbol value s: target points are T * s with T = 32, thresholds 0 and +/-2T
  LMS      e = z - T * s;  tap[k] -= 2^-mu * sum(sign(e[n]) * sign(x[n-k])),  d1 += 2^-mu * sum(sign(e[n]) * sign(s[n-1]))

|d1| is limited to 0.55 T, the limit of the reference receiver against error bursts (§8.4.1.10).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

BLOCK = 32
ADC_BITS = 6
PRE, POST = 3, 8
N_TAPS = PRE + 1 + POST
TAP_MIN, TAP_MAX = -128, 127
Y_SHIFT = 4
Y_MAX = 511
TARGET = 32
D1_MAX = 17                 # floor(0.55 * TARGET)
LMS_FRAC = 14               # fraction bits kept in the tap accumulators
ADC_FS = 0.3                # volts at the ADC for full scale (one side)
VGA_CODES = 64              # gain 0 .. 31.5 dB in steps of 0.5 dB


def vga_gain(code: int) -> float:
    if not 0 <= code < VGA_CODES:
        raise ValueError("VGA code out of range")
    return 10 ** (0.5 * code / 20)


VGA_TARGET = 0.125          # wanted rms at the ADC, volts: PAM4 peaks just reach full scale


def vga_for(rms: float) -> int:
    """Largest VGA code that keeps the signal at or below the wanted rms."""
    return int(np.clip(np.floor(2 * 20 * np.log10(VGA_TARGET / rms)), 0, VGA_CODES - 1))


def adc(v: np.ndarray) -> np.ndarray:
    """Volts to x = 2 * code + 1 (odd integers -63 .. 63)."""
    half = 1 << (ADC_BITS - 1)
    code = np.clip(np.floor(np.asarray(v) / ADC_FS * half), -half, half - 1).astype(np.int64)
    return 2 * code + 1


def slicer(z: int, pam4: bool) -> int:
    if not pam4:
        return 3 if z >= 0 else -3
    if z >= 0:
        return 3 if z >= 2 * TARGET else 1
    return -1 if z >= -2 * TARGET else -3


@dataclass
class RxDsp:
    """State of the data path of one Lane. taps[0] is k = -3 (newest sample), taps[3] the main tap."""
    pam4: bool = True
    taps: np.ndarray = field(default_factory=lambda: np.array([0] * PRE + [64] + [0] * POST, dtype=np.int64))
    d1: int = 0
    mu: int = 8                       # step size 2^-mu
    adapt: bool = False

    def __post_init__(self):
        self.load(self.taps, self.d1)
        self.xh = np.ones(N_TAPS - 1, dtype=np.int64)      # last samples of the block before
        self.sp = -1                                       # last decision of the block before

    def load(self, taps, d1: int) -> None:
        self.taps = np.clip(np.asarray(taps, dtype=np.int64), TAP_MIN, TAP_MAX)
        self.d1 = int(np.clip(d1, -D1_MAX, D1_MAX))
        self._acc = self.taps << LMS_FRAC
        self._dacc = self.d1 << LMS_FRAC

    def step(self, x: np.ndarray) -> dict:
        """One block of samples. The outputs belong to the symbols PRE samples earlier.

        Returns s (decisions), z (slicer input), e (error), x (the samples at the main tap).
        """
        h = np.concatenate((self.xh, x))
        # row n: x[n], x[n-1], ... x[n-11]
        win = np.lib.stride_tricks.sliding_window_view(h, N_TAPS)[:, ::-1]
        y = np.clip((win @ self.taps + (1 << (Y_SHIFT - 1))) >> Y_SHIFT, -Y_MAX - 1, Y_MAX)
        s = np.empty(BLOCK, dtype=np.int64)
        z = np.empty(BLOCK, dtype=np.int64)
        prev = self.sp
        for n, yn in enumerate(y.tolist()):
            zn = yn - self.d1 * prev
            prev = slicer(zn, self.pam4)
            z[n], s[n] = zn, prev
        s1 = np.concatenate(([self.sp], s[:-1]))
        e = z - TARGET * s
        if self.adapt:
            se = np.sign(e)
            lo, hi = TAP_MIN << LMS_FRAC, ((TAP_MAX + 1) << LMS_FRAC) - 1
            self._acc = np.clip(self._acc - ((se @ np.sign(win)) << (LMS_FRAC - self.mu)), lo, hi)
            dlo, dhi = -D1_MAX << LMS_FRAC, ((D1_MAX + 1) << LMS_FRAC) - 1
            self._dacc = int(np.clip(self._dacc + (int(se @ np.sign(s1)) << (LMS_FRAC - self.mu)), dlo, dhi))
            self.taps = self._acc >> LMS_FRAC
            self.d1 = self._dacc >> LMS_FRAC
        self.xh, self.sp = h[-(N_TAPS - 1):], int(s[-1])
        return {"s": s, "z": z, "e": e, "x": win[:, PRE].copy()}


class Equalizer:
    """FFE + DFE on a sampled pulse response, in floating point: best taps, and the error of given taps.

    A check for the LMS and a tool for studies, not part of the hardware. h[main] is the main cursor in volts per
    symbol unit, noise the rms noise in volts, both before the VGA. bits: ADC resolution.
    """

    def __init__(self, h: np.ndarray, main: int, noise: float, gain: float, pam4: bool = True, bits: int = ADC_BITS):
        k = 2 * (1 << (ADC_BITS - 1)) / ADC_FS * gain               # volts to x
        hx = np.asarray(h, dtype=float) * k
        self.var_s = 5.0 if pam4 else 9.0
        self.var_n = (noise * k) ** 2 + 4 ** (ADC_BITS + 1 - bits) / 12     # the quantization step of x is 2
        # x[n - j] = sum_i hx[i] * s[n - j - (i - main)]: column c is s[n - (c - PRE - main)]
        self.m = np.zeros((N_TAPS, len(hx) + N_TAPS - 1))
        for j in range(N_TAPS):
            self.m[j, j:j + len(hx)] = hx
        self.c0 = PRE + main
        self.r = self.var_s * self.m @ self.m.T + self.var_n * np.eye(N_TAPS)

    def error(self, taps: np.ndarray, d1: float) -> float:
        """rms of z - T * s, in units of z, for taps in tap units."""
        w = np.asarray(taps, dtype=float) / (1 << Y_SHIFT)
        want = np.zeros(self.m.shape[1])
        want[self.c0], want[self.c0 + 1] = TARGET, d1
        return float(np.sqrt(self.var_s * np.sum((w @ self.m - want) ** 2) + self.var_n * np.sum(w ** 2)))

    def best(self, dfe: bool = True) -> tuple[np.ndarray, float]:
        """MMSE taps (real numbers, in tap units) and d1, with |d1| <= D1_MAX."""
        want = np.zeros(self.m.shape[1])
        want[self.c0] = TARGET
        d1 = 0.0
        if dfe:
            col = self.m[:, self.c0 + 1]                            # free d1: the first post-cursor does not count
            w = np.linalg.solve(self.r - self.var_s * np.outer(col, col), self.var_s * self.m @ want)
            d1 = float(np.clip(w @ col, -D1_MAX, D1_MAX))
        want[self.c0 + 1] = d1
        return np.linalg.solve(self.r, self.var_s * self.m @ want) * (1 << Y_SHIFT), d1
