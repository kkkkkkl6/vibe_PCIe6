"""Clock recovery in integers: phase detectors, loop filter, phase code. One update per 32-symbol block.

Phase detectors: a positive result means "sample later".
  bang-bang      data and edge samples (NRZ levels only). The edge sample is half a UI before its data sample.
                 On a change of sign: edge already has the new sign = sampling late (-1), else early (+1).
  Mueller-Müller sum of x[n] * s[n-1] - x[n-1] * s[n] - beta / 16 * x[n] * s[n], on the ADC samples before the
                 FFE. The mean is proportional to h(+1) - h(-1) - beta / 16 * h(0) of the pulse at the ADC, so
                 the lock point does not move when the FFE and DFE taps adapt. beta moves the lock point.
  sign-sign      sum of sign(e[n]) * sign(s[n-1]) - sign(e[n-1]) * sign(s[n]) with the slicer error e. Depends on
                 the taps: use only with frozen taps.

Loop filter: integ += pd << ki;  phase += (pd << kp) + (integ >> 8). One phase step is 2^16. Each result keeps the gains
it was measured with on its way through the pipeline, so detector and gains can change at any time.
Phase code: 64 steps per UI (6 bits); upper bits count whole UIs.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

PI_STEPS = 64
PH_FRAC = 16
INT_FRAC = 8
INT_MAX = (4 << (PH_FRAC + INT_FRAC)) - 1       # +/-4 phase steps per block = +/-1953 ppm


def pd_bang_bang(x: np.ndarray, x_prev: int, edge: np.ndarray) -> int:
    d = np.concatenate(([x_prev], x)) > 0
    change = d[1:] != d[:-1]
    late = (edge > 0) == d[1:]
    return int(np.sum(np.where(change, np.where(late, -1, 1), 0)))


def pd_mueller_muller(x: np.ndarray, s: np.ndarray, x_prev: int, s_prev: int, beta: int = 0) -> int:
    x1 = np.concatenate(([x_prev], x[:-1]))
    s1 = np.concatenate(([s_prev], s[:-1]))
    return int(np.sum(x * s1 - x1 * s)) - ((beta * int(np.sum(x * s))) >> 4)


def pd_sign_sign(e: np.ndarray, s: np.ndarray, e_prev: int, s_prev: int) -> int:
    e1 = np.concatenate(([e_prev], e[:-1]))
    s1 = np.concatenate(([s_prev], s[:-1]))
    return int(np.sum(np.sign(e) * np.sign(s1) - np.sign(e1) * np.sign(s)))


@dataclass
class LoopFilter:
    """kp, ki: gain shifts. latency: blocks between a phase detector result and the new phase."""
    kp: int
    ki: int
    latency: int = 6
    phase: int = 0                  # 2^-16 phase steps
    integ: int = 0
    _pipe: list = field(default_factory=list)

    def __post_init__(self):
        self._pipe = [(0, 0)] * self.latency

    def step(self, pd: int) -> int:
        """Take one phase detector result; returns the phase (in steps) for the next block."""
        self._pipe.append((pd << self.kp, pd << self.ki))
        p, i = self._pipe.pop(0)
        self.integ = max(-INT_MAX - 1, min(INT_MAX, self.integ + i))
        self.phase += p + (self.integ >> INT_FRAC)
        return self.steps

    @property
    def steps(self) -> int:
        return self.phase >> PH_FRAC

    @property
    def code(self) -> int:
        return self.steps % PI_STEPS

    @property
    def ppm(self) -> float:
        """Frequency offset the loop has learned (sampling period against the nominal one)."""
        return self.integ / (1 << (PH_FRAC + INT_FRAC)) / PI_STEPS / 32 * 1e6
