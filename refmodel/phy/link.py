"""One Lane end to end: symbols -> TX FFE -> driver -> channel + CTLE -> noise -> VGA -> ADC -> RxDsp + CDR.

Time is in UI of the transmitter. Symbol n is launched at t = n (plus jitter). The receiver takes sample n at
    t = n * (1 + ppm * 1e-6) + phase / 64
with the phase from the loop filter (whole UIs included).

Voltage by superposition of steps, with the table of channel.step_response:
    v(t) = a_old * step(end) + sum over the last SPAN symbols of (a[k] - a[k-1]) * step(t - k - jitter[k])
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from refmodel.phy import cdr, channel, rx, tx
from refmodel.phy.channel import OSR, SPAN
from refmodel.phy.rx import BLOCK

LEAD = SPAN + 2


@dataclass
class Impairments:
    noise: float = 0.0             # V rms at the ADC input, before the VGA
    rj: float = 0.0                # UI rms, random jitter of each TX edge
    dj: float = 0.0                # UI peak to peak, dual Dirac jitter of each TX edge
    sj_amp: float = 0.0            # UI peak to peak, sinusoidal jitter
    sj_freq: float = 0.0           # cycles per UI
    ppm: float = 0.0               # receiver period against transmitter period
    rlm: float = 1.0


class Wire:
    """The analog signal at the VGA input."""

    def __init__(self, sym: np.ndarray, coeffs: tx.Coeffs, step: np.ndarray, imp: Impairments, seed: int = 1):
        self.rng = np.random.default_rng(seed)
        self.imp = imp
        volts = tx.driver(tx.ffe(sym, coeffs), imp.rlm)
        n = len(volts)
        self.n = n
        self.a = np.concatenate((np.zeros(LEAD), volts))    # 0 V before symbol 0; symbol k is at index k + LEAD
        self.delta = np.concatenate(([0.0], np.diff(self.a)))
        k = np.arange(-LEAD, n)
        j = np.zeros(len(k))
        if imp.rj:
            j += self.rng.normal(0, imp.rj, len(k))
        if imp.dj:
            j += self.rng.choice((-0.5, 0.5), len(k)) * imp.dj
        self.slow = imp.sj_amp / 2 * np.sin(2 * np.pi * imp.sj_freq * k)
        self.jit = j + self.slow
        self.table = np.concatenate((step, step[-1:]))
        self.end = step[-1]

    def sample(self, t: np.ndarray) -> np.ndarray:
        """Voltage at times t (UI) without noise."""
        # newest symbol to look at: one later than on time (its jitter can make it early), moved by slow jitter
        near = np.clip(np.floor(t).astype(np.int64) + LEAD, 0, len(self.a) - 1)
        last = np.floor(t - self.slow[near]).astype(np.int64) + 1
        k = last[:, None] - np.arange(SPAN + 2)              # all symbols younger than SPAN UI
        idx = np.clip(k + LEAD, 0, len(self.a) - 1)
        pos = np.clip((t[:, None] - k - self.jit[idx]) * OSR, 0, SPAN * OSR - 1)
        i = pos.astype(np.int64)
        f = pos - i
        st = self.table[i] * (1 - f) + self.table[i + 1] * f
        old = self.a[np.clip(last - SPAN - 2 + LEAD, 0, len(self.a) - 1)]
        return old * self.end + np.sum(self.delta[idx] * st, axis=1)

    def noisy(self, t: np.ndarray) -> np.ndarray:
        v = self.sample(t)
        return v + self.rng.normal(0, self.imp.noise, len(t)) if self.imp.noise else v


@dataclass
class Receiver:
    dsp: rx.RxDsp
    loop: cdr.LoopFilter
    vga: int = 0
    detector: str = "mm"           # "mm", "bb", "ss" or "off"
    beta: int = 0


@dataclass
class Result:
    s: np.ndarray                  # decisions
    z: np.ndarray                  # slicer inputs
    x: np.ndarray                  # ADC samples (2 * code + 1) at the main tap
    phase: np.ndarray              # phase in steps, one per block
    n0: int                        # sample index of s[0]
    taps: list = field(default_factory=list)


class Link:
    """Runs a Receiver on a Wire, a number of blocks at a time, so that settings can change in between."""

    def __init__(self, wire: Wire, rcv: Receiver):
        self.w, self.r = wire, rcv
        self.n = 0
        self.x_prev = self.xa_prev = 1
        self.s_prev = self.e_prev = 1

    def run(self, blocks: int) -> Result:
        r = self.r
        gain = rx.vga_gain(r.vga)
        start = self.n
        out = {"s": [], "z": [], "x": []}
        phases, taps = [], []
        for _ in range(blocks):
            ph = r.loop.steps
            phases.append(ph)
            t = (np.arange(self.n, self.n + BLOCK)) * (1 + self.w.imp.ppm * 1e-6) + ph / cdr.PI_STEPS
            x = rx.adc(self.w.noisy(t) * gain)
            d = r.dsp.step(x)
            if r.detector == "bb":
                edge = rx.adc(self.w.noisy(t - 0.5) * gain)
                pd = cdr.pd_bang_bang(x, self.x_prev, edge)
            elif r.detector == "mm":
                pd = cdr.pd_mueller_muller(d["x"], d["s"], self.xa_prev, self.s_prev, r.beta)
            elif r.detector == "ss":
                pd = cdr.pd_sign_sign(d["e"], d["s"], self.e_prev, self.s_prev)
            else:
                pd = 0
            r.loop.step(pd)                                  # detector off: the loop keeps its frequency
            self.x_prev = x[-1]
            self.xa_prev, self.s_prev, self.e_prev = int(d["x"][-1]), int(d["s"][-1]), int(d["e"][-1])
            for key in out:
                out[key].append(d[key])
            taps.append((r.dsp.taps.copy(), r.dsp.d1))
            self.n += BLOCK
        return Result(*(np.concatenate(out[key]) for key in ("s", "z", "x")), np.array(phases), start - rx.PRE, taps)


def align(res: Result, sent: np.ndarray, search: int = 12) -> tuple[int, np.ndarray]:
    """Find the delay in whole UIs between sent symbols and decisions; returns (delay, sent symbols lined up)."""
    n = len(res.s)
    best = None
    for d in range(-search, search + 1):
        i0 = res.n0 - d
        if i0 < 0 or i0 + n > len(sent):
            continue
        err = int(np.count_nonzero(sent[i0:i0 + n] != res.s))
        if best is None or err < best[0]:
            best = (err, d, sent[i0:i0 + n])
    if best is None:
        raise ValueError("not enough sent symbols around the result")
    return best[1], best[2]


# Bring-up at 64 and 32 GT/s: the order the firmware will use (phy_arch.md §7, §10)
T_LOCK, T_NRZ, T_PAM4 = 600, 3000, 4000        # blocks of 32 symbols
BB_GAIN = (13, 13)                             # kp, ki shifts for the bang-bang detector
MM_GAIN = (7, 9)                               # kp, ki shifts for the Mueller-Müller detector, PAM4
# Two levels (NRZ, TS0): the mean symbol power is 9 instead of 5, so the same shifts would give 1.8 times the loop gain
MM_GAIN_NRZ = (6, 8)
BETA = 4


def training_symbols(rng: np.random.Generator, pam4: bool, payload_blocks: int) -> np.ndarray:
    """Random levels 0 / 3 (like TS0) for the first two steps, then random data; a few blocks spare at the end."""
    nrz = rng.choice((-3, 3), (T_LOCK + T_NRZ) * BLOCK)
    data = rng.choice((-3, -1, 1, 3) if pam4 else (-3, 3), (T_PAM4 + payload_blocks + 4) * BLOCK)
    return np.concatenate((nrz, data))


def bring_up(wire: Wire, pam4: bool = True, beta: int = BETA) -> Link:
    """VGA from the signal level, bang-bang lock and LMS on levels 0 / 3, then PAM4 with smaller steps."""
    rms = float(np.std(wire.sample(np.arange(1000, 5000) + 0.3)))
    rcv = Receiver(rx.RxDsp(pam4=False, mu=7), cdr.LoopFilter(*BB_GAIN), vga=rx.vga_for(rms), detector="bb")
    link = Link(wire, rcv)
    link.run(T_LOCK)
    rcv.detector, rcv.beta = "mm", beta
    rcv.loop.kp, rcv.loop.ki = MM_GAIN_NRZ
    rcv.dsp.adapt = True
    link.run(T_NRZ)
    rcv.dsp.pam4, rcv.dsp.mu = pam4, 9
    if pam4:
        rcv.loop.kp, rcv.loop.ki = MM_GAIN
    link.run(T_PAM4)
    rcv.dsp.mu = 11
    return link
