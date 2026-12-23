"""Channel, TX edge and behavioral CTLE as frequency responses; pulse and step responses from them.

Loss model: loss_dB(f) = a * sqrt(f) + b * f (f in GHz; skin effect and dielectric loss), smooth, with
minimum phase, so it is causal. No reflections and no crosstalk. a and b of the default channel come from
the 64 GT/s Non-Root Port calibration channel limits (Table 8-8) plus the RX package (Table 8-8 notes: 32 dB
at 16 GHz in total). The other channels are the same line made shorter.

TX edge: Gaussian low-pass, 10 % to 90 % in 10.94 ps at 64 GT/s (Table 8-14, TTX-DIEPAD-EDGERATE).
CTLE: Equation 8-15 at 64 GT/s, Equation 8-14 at 32 GT/s, none at 2.5 GT/s (§8.4.1.6).

The step response is the table the simulation uses: v(t) = sum of (level changes) * step(t - edge time).
A level that does not change makes no edge, so jitter moves only real edges.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

OSR = 32                # table points per UI
SPAN = 64               # table length in UI
N_CTLE = 16             # settings: DC gain 0, -1, ... -15 dB (the spec range is -5 .. -15 dB)
_N = 1 << 16            # FFT length
GHZ = 1e9


@dataclass(frozen=True)
class Rate:
    baud: float                # symbols per second
    pam4: bool
    edge_10_90: float          # s, Table 8-14


RATES = {"2.5": Rate(2.5e9, False, 140e-12), "32": Rate(32e9, False, 10.94e-12), "64": Rate(32e9, True, 10.94e-12)}


@dataclass(frozen=True)
class Loss:
    """loss_dB(f) = a * sqrt(f) + b * f, f in GHz."""
    a: float
    b: float

    @staticmethod
    def through(f1: float, db1: float, f2: float, db2: float) -> "Loss":
        a, b = np.linalg.solve([[f1 ** 0.5, f1], [f2 ** 0.5, f2]], [db1, db2])
        return Loss(float(a), float(b))

    def db(self, f_hz):
        f = np.asarray(f_hz, dtype=float) / GHZ
        return self.a * np.sqrt(f) + self.b * f

    def scaled(self, total_db: float, f_hz: float = 16e9) -> "Loss":
        k = total_db / float(self.db(f_hz))
        return Loss(self.a * k, self.b * k)


CAL = Loss.through(1.0, 4.1, 16.0, 28.0)       # middle of the Table 8-8 limits, 64 GT/s Non-Root Port
CHANNELS = {"none": Loss(0.0, 0.0), "short": CAL.scaled(10.0), "medium": CAL.scaled(20.0), "long": CAL.scaled(32.0)}


def ctle_64(f_hz, dc_db: float):
    """Equation 8-15."""
    s = 2j * np.pi * np.asarray(f_hz, dtype=float)
    w = 2 * np.pi * GHZ
    z1, z3 = 0.25 * w, 7.7 * w
    p1, p2, p3, p4, p5, p6 = 1.30 * z1, 7.7 * w, 22 * w, 28 * w, 32 * w, 32 * w
    adc = 10 ** (dc_db / 20)
    return (p1 * p3 * p4 * p5 * p6 / (z1 * z3) * (s + z1) * (s + p2 * adc) * (s + z3)
            / ((s + p1) * (s + p2) * (s + p3) * (s + p4) * (s + p5) * (s + p6)))


def ctle_32(f_hz, dc_db: float):
    """Equation 8-14."""
    s = 2j * np.pi * np.asarray(f_hz, dtype=float)
    w = 2 * np.pi * GHZ
    z1 = 0.45 * w
    p1, p2, p3, p4 = 1.65 * z1, 9.5 * w, 28 * w, 28 * w
    adc = 10 ** (dc_db / 20)
    return p1 * p3 * p4 / z1 * (s + z1) * (s + p2 * adc) / ((s + p1) * (s + p2) * (s + p3) * (s + p4))


def ctle(rate: str, f_hz, setting: int | None):
    """setting None: no CTLE (flat), for tests against theory."""
    if rate == "2.5" or setting is None:
        return np.ones(len(f_hz), dtype=complex)
    if not 0 <= setting < N_CTLE:
        raise ValueError("CTLE setting out of range")
    return (ctle_64 if rate == "64" else ctle_32)(f_hz, -float(setting))


def _min_phase(mag: np.ndarray) -> np.ndarray:
    """Minimum-phase response with magnitude mag (bins 0 .. N/2), by folding the cepstrum."""
    cep = np.fft.irfft(np.log(mag))
    n = len(cep)
    cep[1:n // 2] *= 2
    cep[n // 2 + 1:] = 0
    return np.exp(np.fft.rfft(cep))


def step_response(rate: str, loss: Loss, ctle_setting: int | None = 0, span: int = SPAN) -> np.ndarray:
    """Response to a unit step at t = 0 of TX edge + channel + CTLE: span * OSR points, OSR per UI.

    The TX edge is centered 1 UI after t = 0, so that all of it is inside the table.
    """
    r = RATES[rate]
    dt = 1 / (r.baud * OSR)
    f = np.fft.rfftfreq(_N, dt)
    sigma = r.edge_10_90 / 2.5631031310892007          # 10 % to 90 % of a Gaussian integral
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2) * np.exp(-2j * np.pi * f / r.baud)
    h = _min_phase(10 ** (-loss.db(f) / 20)) * edge * ctle(rate, f, ctle_setting)
    imp = np.fft.irfft(h)                              # impulse response * dt
    # Integral up to each point (trapezoid). The start of the record includes the tail that wrapped around.
    acc = np.cumsum(imp) - 0.5 * imp - 0.5 * imp[0]
    return acc[:span * OSR]


TABLE_RATES = ("2.5", "32", "64")
TABLE_CHANNELS = ("none", "short", "medium", "long")
TABLE_FRAC = 28                 # table values are integers in units of 2^-28


def table_index(rate: str, name: str, ctle_setting: int | None) -> int:
    """Number of a step response in the file of write_tables. None: no CTLE, only stored for `none`."""
    r, c = TABLE_RATES.index(rate), TABLE_CHANNELS.index(name)
    if ctle_setting is None:
        if name != "none":
            raise ValueError("no table without CTLE for this channel")
        return 4 * N_CTLE * len(TABLE_RATES) + r
    return (r * len(TABLE_CHANNELS) + c) * N_CTLE + ctle_setting


def write_tables(path) -> None:
    """All step responses for the SystemVerilog channel model ($readmemh, 32-bit two's complement)."""
    keys = [(r, c, g) for r in TABLE_RATES for c in TABLE_CHANNELS for g in range(N_CTLE)]
    keys += [(r, "none", None) for r in TABLE_RATES]
    with open(path, "w", encoding="ascii") as f:
        for i, (r, c, g) in enumerate(keys):
            assert table_index(r, c, g) == i
            v = np.round(step_response(r, CHANNELS[c], g) * (1 << TABLE_FRAC)).astype(np.int64) & 0xFFFFFFFF
            f.write("\n".join(f"{x:08x}" for x in v) + "\n")


def pulse_response(step: np.ndarray) -> np.ndarray:
    """Response to a 1 UI pulse: step(t) - step(t - 1 UI)."""
    out = step.copy()
    out[OSR:] -= step[:-OSR]
    return out
