#!/usr/bin/env python3
"""Plots and tables from the PHY reference models (refmodel/phy). `make phy-report` writes build/phy/.

  ber.png        PAM4 and NRZ symbol error rate: counted, against the formula
  eye.png        32 dB channel: eye at the ADC input, eye at the slicer, histogram at the slicer
  channel.png    loss, CTLE curves, pulse responses
  training.png   bring-up from reset taps: error, taps, phase
  tables.md      receiver error for ADC resolution, FFE length, DFE, preset and CTLE setting
"""

from __future__ import annotations

import multiprocessing as mp
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from refmodel.phy import analysis, channel, link, rx, tx  # noqa: E402

OUT = ROOT / "build" / "phy"
NOISE = 1e-3
JITTER = dict(rj=0.215 / 31.25, dj=0.938 / 31.25)            # Table 8-14
SETUP = {"short": (5, 1), "medium": (7, 1), "long": (13, 1)}


def plot_ber() -> None:
    rng = np.random.default_rng(1)
    fig, ax = plt.subplots(figsize=(7, 5))
    x = np.linspace(4, 22, 200)
    for pam4, name, half in ((True, "PAM4", 1), (False, "NRZ", 3)):
        vals = (-3, -1, 1, 3) if pam4 else (-3, 3)
        rms = np.sqrt(np.mean(np.square(vals)))
        ax.semilogy(x, [analysis.ser_awgn(half, rms / 10 ** (d / 20), pam4) for d in x], label=f"{name} formula")
        for d in np.arange(5, 21, 1.0):
            s = rng.choice(vals, 2_000_000)
            y = s + rng.normal(0, rms / 10 ** (d / 20), len(s))
            dec = 2 * np.clip(np.floor(y / 2), -2, 1) + 1 if pam4 else np.where(y >= 0, 3, -3)
            n = int(np.count_nonzero(dec != s))
            if n >= 10:
                ax.semilogy(d, n / len(s), "o", color="C0" if pam4 else "C1", mfc="none")
    ax.set(xlabel="Signal to noise ratio (dB)", ylabel="Symbol error rate", ylim=(1e-7, 1),
           title="Gaussian noise only: counted (circles) and formula (lines)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.savefig(OUT / "ber.png", dpi=110, bbox_inches="tight")


def plot_channel() -> None:
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
    f = np.logspace(7.5, 10.7, 400)
    for name in ("short", "medium", "long"):
        ax[0].semilogx(f / 1e9, -channel.CHANNELS[name].db(f), label=name)
        p = channel.pulse_response(channel.step_response("64", channel.CHANNELS[name], SETUP[name][0]))
        ax[2].plot(np.arange(12 * channel.OSR) / channel.OSR, p[:12 * channel.OSR], label=f"{name}, CTLE {SETUP[name][0]}")
    for g in range(0, channel.N_CTLE, 3):
        ax[1].semilogx(f / 1e9, 20 * np.log10(np.abs(channel.ctle("64", f, g))), label=f"setting {g}")
    ax[0].set(title="Channel with package", xlabel="GHz", ylabel="dB")
    ax[1].set(title="CTLE at 64 GT/s (Equation 8-15)", xlabel="GHz", ylabel="dB")
    ax[2].set(title="Pulse response after the CTLE", xlabel="UI", ylabel="fraction of the pulse sent")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend()
    fig.savefig(OUT / "channel.png", dpi=110, bbox_inches="tight")


def run_long(blocks: int = 3000) -> tuple:
    setting, preset = SETUP["long"]
    sym = link.training_symbols(np.random.default_rng(1), True, blocks)
    st = channel.step_response("64", channel.CHANNELS["long"], setting)
    wire = link.Wire(sym, tx.Q[preset], st, link.Impairments(noise=NOISE, ppm=300, **JITTER))
    lk = link.bring_up(wire)
    res = lk.run(blocks)
    return wire, lk, res, link.align(res, sym)[1]


def plot_eye() -> None:
    wire, lk, res, sent = run_long()
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    # The eye in time: the same taps and decisions, sampled at other phases
    offs = np.arange(-32, 33) / 64
    count = 800 * 32
    n = np.arange(res.n0 + rx.PRE, res.n0 + rx.PRE + count)         # sample numbers of whole blocks
    t0 = n * (1 + wire.imp.ppm * 1e-6) + np.repeat(res.phase[:800], 32) / 64
    gain = rx.vga_gain(lk.r.vga)
    raw, eq = [], []
    for o in offs:
        v = wire.noisy(t0 + o) * gain
        raw.append(v * 1000)
        win = np.lib.stride_tricks.sliding_window_view(rx.adc(v), rx.N_TAPS)[:, ::-1]     # main tap: sample POST + i
        y = win @ lk.r.dsp.taps / 16
        prev = sent[rx.PRE + rx.POST - 1:][:len(y)]
        eq.append((y - lk.r.dsp.d1 * prev) / rx.TARGET)
    for a, data, lim, title, unit in ((ax[0], raw, (-300, 300), "ADC input, 32 dB channel after CTLE and VGA", "mV"),
                                      (ax[1], eq, (-5, 5), "Slicer input: after FFE and DFE", "symbol value")):
        img = np.array([np.histogram(d, bins=160, range=lim)[0] for d in data]).T
        a.imshow(np.log1p(img), origin="lower", aspect="auto", extent=(-0.5, 0.5, *lim), cmap="inferno")
        a.set(title=title, xlabel="UI from the sampling point", ylabel=unit)
    for v in (-3, -1, 1, 3):
        ax[2].hist(res.z[sent == v], bins=np.arange(-150, 151), alpha=0.7, label=f"sent {v:+d}")
    for t in (-64, 0, 64):
        ax[2].axvline(t, color="k", lw=0.8, ls="--")
    fom = rx.eye_monitor(res.z, res.s, True, 0).figure_of_merit()
    ax[2].set(title=f"Slicer input at the sampling point, FOM {fom}", xlabel="z", ylabel="count")
    ax[2].legend()
    fig.savefig(OUT / "eye.png", dpi=110, bbox_inches="tight")


def plot_training() -> None:
    setting, preset = SETUP["long"]
    sym = link.training_symbols(np.random.default_rng(1), True, 0)
    st = channel.step_response("64", channel.CHANNELS["long"], setting)
    wire = link.Wire(sym, tx.Q[preset], st, link.Impairments(noise=NOISE, ppm=300, **JITTER))
    log: list = []
    plain_run = link.Link.run
    link.Link.run = lambda self, n: (log.append(plain_run(self, n)), log[-1])[1]
    try:
        link.bring_up(wire)
    finally:
        link.Link.run = plain_run
    err = np.concatenate([np.sqrt(np.mean((r.z - rx.TARGET * r.s).reshape(-1, 32) ** 2, axis=1)) for r in log])
    taps = np.array([np.append(t, d) for r in log for t, d in r.taps])
    phase = np.concatenate([r.phase for r in log])
    us = np.arange(len(err)) / 1000
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.2))
    ax[0].plot(us, np.convolve(err, np.ones(20) / 20, "same"))
    ax[0].set(title="Slicer error, rms (target spacing 64)", xlabel="us")
    ax[1].plot(us, taps[:, :-1])
    ax[1].plot(us, taps[:, -1], "k--", label="DFE d1")
    ax[1].legend()
    ax[1].set(title="FFE taps and d1", xlabel="us")
    ax[2].plot(us, (phase + 300e-6 * 64 * 32 * np.arange(len(phase))) / 64)
    ax[2].set(title="CDR phase without the 300 ppm ramp (UI)", xlabel="us")
    for a in ax:
        a.grid(alpha=0.3)
        for t in (link.T_LOCK, link.T_LOCK + link.T_NRZ):
            a.axvline(t / 1000, color="gray", ls=":")
    fig.savefig(OUT / "training.png", dpi=110, bbox_inches="tight")


# ------------------------------------------------------------------------------------------ tables
def best_error(name: str, setting: int, preset: int, bits: int = 6, dfe: bool = True, n_post: int = rx.POST,
               rounded: bool = False) -> float:
    """Smallest error (rms, % of the distance from a level to its threshold) over sampling phase and main cursor."""
    st = channel.step_response("64", channel.CHANNELS[name], setting)
    one = np.zeros(80, dtype=int)
    one[10] = 1
    w = link.Wire(one, tx.Q[preset], st, link.Impairments())
    rng = np.random.default_rng(1)
    data = link.Wire(rng.choice((-3, -1, 1, 3), 3000), tx.Q[preset], st, link.Impairments())
    best = np.inf
    for ph in np.arange(0, 1, 1 / 16):
        h = w.sample(np.arange(5, 75) + ph)
        gain = rx.vga_gain(rx.vga_for(float(np.std(data.sample(np.arange(100, 2900) + ph)))))
        for main in range(5, 13):
            eq = rx.Equalizer(h, main, NOISE, gain, bits=bits)
            if n_post < rx.POST:                                    # shorter FFE: remove the last taps
                keep = rx.PRE + 1 + n_post
                eq.m[keep:] = 0
                eq.r[keep:, :] = eq.r[:, keep:] = 0
                eq.r[keep:, keep:] = np.eye(rx.N_TAPS - keep)
            taps, d1 = eq.best(dfe)
            if np.max(np.abs(taps)) > 127:
                continue
            best = min(best, eq.error(np.round(taps), round(d1)) if rounded else eq.error(taps, d1))
    return 100 * best / rx.TARGET


def _job(a):
    return best_error(*a[0], **a[1])


def tables() -> str:
    names = ("short", "medium", "long")
    rows = [("6 bits, 12 taps, DFE", {}), ("ADC 5 bits", dict(bits=5)), ("ADC 7 bits", dict(bits=7)),
            ("ADC 8 bits", dict(bits=8)), ("FFE 8 taps (4 post)", dict(n_post=4)), ("no DFE", dict(dfe=False)),
            ("taps rounded to 8 bits", dict(rounded=True))]
    jobs = [((n, *SETUP[n]), kw) for _, kw in rows for n in names]
    jobs += [(("long", 13, q), {}) for q in range(10)] + [((n, c, 1), {}) for n in names for c in range(16)]
    with mp.Pool(min(12, mp.cpu_count())) as pool:
        res = iter(pool.map(_job, jobs, chunksize=1))
    out = ["Receiver error with the best taps: rms, in % of the distance from a level to its threshold.", ""]
    out += ["| Setup | " + " | ".join(names) + " |", "|---|---|---|---|"]
    out += [f"| {label} | " + " | ".join(f"{next(res):.1f}" for _ in names) + " |" for label, _ in rows]
    out += ["", "32 dB channel, CTLE 13, by preset", "", "| " + " | ".join(f"Q{q}" for q in range(10)) + " |",
            "|---" * 10 + "|", "| " + " | ".join(f"{next(res):.1f}" for _ in range(10)) + " |"]
    out += ["", "Preset Q1, by CTLE setting", "", "| Channel | " + " | ".join(map(str, range(16))) + " |", "|---" * 17 + "|"]
    out += [f"| {n} | " + " | ".join(f"{next(res):.1f}" for _ in range(16)) + " |" for n in names]
    return "\n".join(out) + "\n"


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    text = tables()
    (OUT / "tables.md").write_text(text)
    print(text)
    procs = [mp.Process(target=f) for f in (plot_ber, plot_channel, plot_eye, plot_training)]
    for p in procs:
        p.start()
    for p in procs:
        p.join()
    if any(p.exitcode for p in procs):
        raise SystemExit("a plot failed")
    print("written to", OUT)


if __name__ == "__main__":
    main()
