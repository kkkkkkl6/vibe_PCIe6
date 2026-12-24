"""Receiver lane bench (dv/phy/tb_phy_rx_lane.sv): PRBS through TX, a lossy channel, front end and receiver RTL with
fixed taps. The receiver runs on its own clock, made by its CDR.

  Bit exact   decisions, slicer values, phase code and frequency register of a whole bring-up against refmodel.phy,
              fed with the ADC codes of the simulation; the codes themselves against the Python channel and ADC
  Lock        three channels with receiver clocks up to +/-600 ppm off: lock from reset, no errors, right RxData
  Error rate  no error in 3.2 million symbols on the 32 dB channel: below 1e-6 (the FBER limit, PCIe 6.0 §4.2.3.1.1)
              with 95 % confidence; with more noise the counted rate agrees with the Python Lane
  Jitter      tones of the Sj mask, Figure 8-49
  Other       2.5 and 32 GT/s; signal lost and back; clock kept with the detector off
"""

from __future__ import annotations

import os

import cocotb
import numpy as np
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

from dv.common.runner import REPO_ROOT, run_cocotb
from dv.test.phy.test_phy_rx_blocks import pack, unpack
from refmodel.phy import cdr, channel, levels, link, rx, tx

RATE = {"2.5": (0, 16_000, 12_800, 400.0), "32": (4, 2_000, 1_000, 31.25), "64": (5, 1_000, 1_000, 31.25)}
DUMP = "phy_rx_dump.txt"
NOISE, RJ, DJ = 1e-3, 0.215 / 31.25, 0.938 / 31.25          # as in test_phy_link.py (Table 8-14 jitter)
OFF, BB, MM = 0, 1, 2
Z = 3.9
# Hand-set receiver settings: rate, channel -> CTLE, preset, VGA, taps, d1
SETUP = {
    ("64", "short"): (5, tx.Q[1], 0, (0, 1, 3, 36, -3, 3, -1, 0, 0, 0, 0, 0), 2),
    ("64", "medium"): (7, tx.Q[1], 3, (0, 1, -2, 59, -7, 1, -2, -1, 0, 0, 0, 0), 5),
    ("64", "long"): (13, tx.Q[1], 17, (-2, 4, -14, 72, -10, 2, 1, 0, 0, 0, 0, 0), 10),
    ("32", "long"): (10, tx.P[8], 22, (-4, 11, -21, 76, -12, -2, 0, -1, 0, 0, 0, 0), 10),
    ("2.5", "long"): (0, tx.DEEMPH_2G5, 0, (0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0), 0),
}


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.clocks = []

    def set(self, **kw) -> None:
        for k, v in kw.items():
            getattr(self.dut, k + "_i").value = v

    def gains(self, det: int, pam4: bool = False) -> None:
        kp, ki = {OFF: (0, 0), BB: link.BB_GAIN, MM: link.MM_GAIN if pam4 else link.MM_GAIN_NRZ}[det]
        self.set(det=det, kp=kp, ki=ki, beta=link.BETA)

    async def start(self, rate: str, name: str, order: int = 31, salt: int = 0, **kw) -> None:
        """Transmitter on, receiver clock on, receiver still in reset."""
        d = self.dut
        self.rate, self.name = rate, name
        setting, c, vga, taps, d1 = SETUP[rate, name]
        code, pclk, dsp, ui = RATE[rate]
        d.rx_en_i.value = 0
        d.rst_n.value = 0
        d.rx_rst_n.value = 0
        for clk in self.clocks:
            clk.stop()
        await Timer(100, unit="ns")
        jit = 1.0 if rate != "2.5" else 0.5
        knobs = dict(ppm=0.0, noise=NOISE, rj=RJ * jit, dj=DJ * jit, sj_amp=0.0, sj_freq=0.0, ui_ps=ui)
        ints = dict(rate=code, order=order, levels03=int(rate == "64"), loss=0, clear=0, dump=0, stable=0, pam4=0,
                    seed=(cocotb.RANDOM_SEED + salt) & 0x7FFFFFFF, table=channel.table_index(rate, name, setting),
                    cm2=c.cm2, cm1=-c.cm1, c0=c.c0, cp1=-c.cp1, vga=vga, taps=pack(taps, 8), d1=d1 & 0x3F)
        self.set(**{**knobs, **ints, **kw})
        self.gains(OFF)
        self.clocks = [Clock(d.pclk, pclk, unit="ps"), Clock(d.dsp_clk, dsp, unit="ps")]
        for clk in self.clocks:
            clk.start()
        await Timer(5 * pclk, unit="ps")
        await FallingEdge(d.pclk)
        d.rst_n.value = 1
        await ClockCycles(d.dsp_clk, 40)                    # the receiver starts 256 UI behind
        d.rx_en_i.value = 1
        await self.blocks(4)

    async def blocks(self, n: int) -> None:
        await ClockCycles(self.dut.rx_dsp_clk_o, n)
        await FallingEdge(self.dut.rx_dsp_clk_o)

    async def bring_up(self) -> None:
        """Bang-bang on two levels, Mueller-Müller, then PAM4 at 64 GT/s (link.bring_up without the LMS)."""
        d = self.dut
        d.rx_rst_n.value = 1
        await self.blocks(6)
        self.gains(BB)
        await self.blocks(link.T_LOCK)
        if self.rate != "2.5":
            self.gains(MM)
            await self.blocks(1000)
        if self.rate == "64":
            self.set(levels03=0)
            await self.blocks(20)
            self.set(pam4=1)
            self.gains(MM, pam4=True)
            await self.blocks(400)
        self.set(stable=1)
        await self.blocks(200)
        assert int(d.locked_o.value) == 1 and int(d.pipe_locked_o.value) == 1, "no lock"

    def pipe(self) -> tuple[int, int]:
        return int(self.dut.pipe_errors_o.value), int(self.dut.pipe_bits_o.value)

    async def count(self, blocks: int) -> tuple[int, int]:
        """Errors and symbols of the decisions; RxData on the PIPE side must tell the same story."""
        d = self.dut
        d.clear_i.value = 1
        await self.blocks(1)
        d.clear_i.value = 0
        pe0, pn0 = self.pipe()
        await self.blocks(blocks)
        e, n = int(d.errors_o.value), int(d.symbols_o.value)
        pe, pn = self.pipe()
        pe, pn = pe - pe0, pn - pn0
        assert int(d.lost_o.value) == 0 and n >= 32 * (blocks - 2) and int(d.flow_errors_o.value) == 0
        assert abs(pn - n * (2 if self.rate == "64" else 1)) <= 400
        assert (pe == 0) if e == 0 else (e * 0.5 < pe < e * 3)
        return e, n

    def ppm(self) -> float:
        return self.dut.integ_o.value.to_signed() / (1 << 24) / 64 / 32 * 1e6

    async def dump_on(self) -> None:
        self.file = open(DUMP, encoding="ascii")
        self.file.seek(0, 2)
        self.dut.dump_i.value = 1

    async def dump_off(self) -> dict:
        d = self.dut
        d.dump_i.value = 0
        await self.blocks(2)
        d.flush_i.value = not int(d.flush_i.value)
        await Timer(1, unit="ns")
        rows = [r.split() for r in self.file.read().splitlines()]
        self.file.close()
        return dict(phase=[int(r[0]) for r in rows], integ=[int(r[1]) for r in rows],
                    codes=[unpack(int(r[2], 16), 6) for r in rows],
                    edge=[unpack(int(r[3], 16), 1, False) for r in rows],
                    level=[unpack(int(r[4], 16), 2, False) for r in rows],
                    z=[unpack(int(r[5], 16), 11) for r in rows], t=[float(r[6]) for r in rows],
                    cfg=[tuple(int(x) for x in r[7:]) for r in rows])


@cocotb.test()
async def bit_exact(dut):
    """Python runs on the ADC codes of the simulation and must give the same decisions and the same phases."""
    b = Bench(dut)
    for name in ("long", "short"):
        await b.start("64", name, ppm=300.0)
        await b.dump_on()                                  # rows from before the end of the reset
        await b.blocks(2)
        await b.bring_up()
        r = await b.dump_off()
        _, _, _, taps, d1 = SETUP["64", name]
        n = len(r["phase"])
        # Row i is written half a clock after clock i. It holds the settings clock i took, the codes clock i + 1 takes,
        # and the decisions of the codes of row i - 3. Python starts one clock before the first bang-bang result.
        i0 = next(i for i in range(n) if r["cfg"][i][0] == BB) - 1
        xs = [2 * c + 1 for c in r["codes"]]

        def bang_bang(row: int) -> int:
            return cdr.pd_bang_bang(xs[row], int(xs[row - 1][-1]), 1 - 2 * r["edge"][row])

        dsp = rx.RxDsp(pam4=False, taps=np.array(taps), d1=d1)
        dsp.xh, dsp.sp = xs[i0 - 1][-(rx.N_TAPS - 1):], int(levels.VALUE[r["level"][i0 + 2][-1]])
        loop = cdr.LoopFilter(0, 0, latency=2)
        assert r["integ"][i0] == r["phase"][i0] == 0
        prev = dict(x=1, s=1)
        out = {}
        for i in range(i0, n - 1):
            det, beta, kp, ki, pam4 = r["cfg"][i + 1]
            dsp.pam4 = bool(pam4)
            out[i] = dsp.step(xs[i])
            pd = {OFF: 0, BB: bang_bang(i - 3)}.get(det)
            if i - 3 in out:
                o = out.pop(i - 3)
                assert np.array_equal(levels.VALUE[r["level"][i]], o["s"]), i
                assert np.array_equal(r["z"][i], o["z"]), i
                if det == MM:
                    pd = cdr.pd_mueller_muller(o["x"], o["s"], prev["x"], prev["s"], beta)
                prev = dict(x=int(o["x"][-1]), s=int(o["s"][-1]))
            loop.kp, loop.ki = kp, ki
            loop.step(pd)
            assert (r["phase"][i + 1], r["integ"][i + 1]) == (loop.code, loop.integ), (i, det)
        dut._log.info("%s: %d blocks equal, detectors %s", name, n - i0 - 4, sorted({c[0] for c in r["cfg"]}))
        assert n - i0 > 2000 and {c[0] for c in r["cfg"]} == {OFF, BB, MM} and {c[4] for c in r["cfg"]} == {0, 1}


@cocotb.test()
async def front_end_matches_python(dut):
    """ADC codes and edge signs against the Python channel, VGA and ADC, at the sample times of the interpolator."""
    b = Bench(dut)
    for name, ppm in (("long", -300.0), ("medium", 200.0)):
        await b.start("64", name, order=7, ppm=ppm, noise=0.0, rj=0.0, dj=0.0)
        await b.bring_up()
        await b.dump_on()
        await b.blocks(120)
        r = await b.dump_off()
        setting, c, vga, _, _ = SETUP["64", name]
        st = channel.step_response("64", channel.CHANNELS[name], setting)
        n = len(r["codes"])
        bits = levels.prbs(7, 2 * (32 * n + 400), seed=127)
        w = link.Wire(levels.VALUE[levels.bits_to_levels(bits, True)], c, st, link.Impairments())
        # Row i holds the codes of one block and, set half a clock later, the time of the next one.
        gain = rx.vga_gain(vga)
        lsb = rx.ADC_FS / 32
        codes, edge = np.array(r["codes"][1:]).ravel(), np.array(r["edge"][1:]).ravel()
        t = (np.array(r["t"][:-1])[:, None] + np.arange(32) * (1 + ppm * 1e-6)).ravel()
        t -= np.floor(t[0])                                # the place in the pattern (127 symbols) by trying all
        score = [np.sum(np.abs(rx.adc(w.sample(t[:128] + 100 + s) * gain) - 2 * codes[:128] - 1)) for s in range(127)]
        shift = 100 + int(np.argmin(score))
        v, ve = w.sample(t + shift) * gain, w.sample(t + shift - 0.5) * gain
        diff = (rx.adc(v) - 1) // 2 != codes
        near = np.abs(v / lsb - np.round(v / lsb)) < 0.01                # so close to a step that rounding decides
        dut._log.info("%s: %d codes, %d differ, %d away from a step", name, len(codes), diff.sum(), (diff & ~near).sum())
        assert not np.any(diff & ~near) and diff.mean() < 0.005
        clear = np.abs(ve) > 0.01 * lsb
        assert np.array_equal((ve < 0)[clear], edge[clear] == 1) and clear.mean() > 0.98
        assert len(np.unique(codes)) > 30


@cocotb.test()
async def lock_and_no_errors(dut):
    b = Bench(dut)
    for name in ("short", "medium", "long"):
        for ppm in (-600.0, 0.0, 600.0):
            await b.start("64", name, ppm=ppm)
            await b.bring_up()
            e, n = await b.count(4000)
            dut._log.info("%s %+.0f ppm: %d errors in %d symbols, loop at %.1f ppm", name, ppm, e, n, b.ppm())
            assert e == 0 and b.ppm() == pytest.approx(-ppm, abs=25)


async def _target(dut, salt: int) -> None:
    b = Bench(dut)
    await b.start("64", "long", ppm=300.0, salt=salt)
    await b.bring_up()
    e, n = await b.count(50_100)
    dut._log.info("%d errors in %d symbols", e, n)
    assert e == 0 and n >= 1_600_000


@cocotb.test()
async def ber_target_a(dut):
    """With ber_target_b: 3.2 million symbols without an error. 0 of n: rate below 3.0 / n with 95 % confidence."""
    await _target(dut, 1)


@cocotb.test()
async def ber_target_b(dut):
    await _target(dut, 2)


def python_rate(noise: float) -> tuple[int, int]:
    """Symbol errors of the Python Lane with the same fixed taps."""
    setting, c, vga, taps, d1 = SETUP["64", "long"]
    rng = np.random.default_rng(11)
    sym = np.concatenate((rng.choice((-3, 3), 1700 * 32), rng.choice((-3, -1, 1, 3), 6500 * 32)))
    st = channel.step_response("64", channel.CHANNELS["long"], setting)
    w = link.Wire(sym, c, st, link.Impairments(noise=noise, rj=RJ, dj=DJ), seed=12)
    r = link.Receiver(rx.RxDsp(pam4=False, taps=np.array(taps), d1=d1), cdr.LoopFilter(*link.BB_GAIN), vga=vga,
                      detector="bb")
    lk = link.Link(w, r)
    lk.run(600)
    r.detector, r.beta, (r.loop.kp, r.loop.ki) = "mm", link.BETA, link.MM_GAIN_NRZ
    lk.run(1100)
    r.dsp.pam4, (r.loop.kp, r.loop.ki) = True, link.MM_GAIN
    lk.run(400)
    res = lk.run(6000)
    _, sent = link.align(res, sym)
    return int(np.count_nonzero(res.s != sent)), len(sent)


@cocotb.test()
async def error_rate_like_python(dut):
    b = Bench(dut)
    for noise in (5e-3, 4e-3):
        pe, pn = python_rate(noise)
        await b.start("64", "long")
        await b.bring_up()                                 # lock with the normal noise, then more
        b.set(noise=noise)
        await b.blocks(100)
        e, n = await b.count(12_000)
        p = (pe + e) / (pn + n)
        spread = Z * np.sqrt(p * (1 - p) * (1 / pn + 1 / n)) * 1.3          # errors come in small bursts (DFE)
        dut._log.info("noise %.1f mV: RTL %.3e (%d), Python %.3e (%d)", noise * 1e3, e / n, e, pe / pn, pe)
        assert min(e, pe) > 50 and abs(e / n - pe / pn) < spread


async def _jitter(dut, tones) -> None:
    b = Bench(dut)
    for f in tones:
        amp = 1.9156e12 / f ** 1.9969 if f < 1e6 else 8.192e9 / f ** 1.6021 if f < 10e6 else 0.05     # Figure 8-49
        await b.start("64", "long", sj_amp=amp, sj_freq=f / 32e9)
        await b.bring_up()
        e, n = await b.count(4000)
        dut._log.info("%.1f MHz, %.3f UI: %d errors in %d", f / 1e6, amp, e, n)
        assert e == 0


@cocotb.test()
async def sj_mask_low(dut):
    await _jitter(dut, (400e3, 1e6, 2e6))


@cocotb.test()
async def sj_mask_high(dut):
    await _jitter(dut, (4e6, 10e6, 20e6, 100e6))


@cocotb.test()
async def other_rates(dut):
    b = Bench(dut)
    for rate, ppm in (("2.5", 600.0), ("2.5", -300.0), ("32", -600.0), ("32", 300.0)):
        await b.start(rate, "long", ppm=ppm, noise=5e-3 if rate == "2.5" else NOISE)
        await b.bring_up()
        e, n = await b.count(4000)
        dut._log.info("%s GT/s %+.0f ppm: %d errors in %d, loop at %.1f ppm", rate, ppm, e, n, b.ppm())
        assert e == 0


@cocotb.test()
async def lost_signal_and_holdover(dut):
    b = Bench(dut)
    await b.start("64", "medium", ppm=200.0)
    await b.bring_up()
    # detector off: the loop goes on with the frequency it knows
    b.gains(OFF)
    await b.blocks(3)
    f0 = dut.integ_o.value.to_signed()
    e, _ = await b.count(100)
    assert e == 0 and dut.integ_o.value.to_signed() == f0 != 0
    b.gains(MM, pam4=True)
    assert (await b.count(1000))[0] == 0
    # signal lost: errors are seen; after a new bring-up everything is fine again
    b.set(loss=1)
    await b.blocks(300)
    assert int(dut.locked_o.value) == 0 and int(dut.lost_o.value) >= 1
    b.set(loss=0, levels03=1, pam4=0, stable=0)
    dut.rx_rst_n.value = 0
    b.gains(OFF)
    await b.blocks(5)
    await b.bring_up()
    assert (await b.count(2000))[0] == 0


CASES = ("bit_exact", "front_end_matches_python", "lock_and_no_errors", "ber_target_a", "ber_target_b",
         "error_rate_like_python", "sj_mask_low", "sj_mask_high", "other_rates", "lost_signal_and_holdover")


@pytest.mark.parametrize("case", CASES)
def test_phy_rx_lane(case):
    table = REPO_ROOT / "build" / "phy" / f"step_tables.{case}.{os.getpid()}.hex"
    table.parent.mkdir(parents=True, exist_ok=True)
    channel.write_tables(table)
    try:
        run_cocotb("dv/phy/tb_phy_rx_lane.f", "tb_phy_rx_lane", "dv.test.phy.test_phy_rx_lane", testcase=case,
                   expect_tests=1, build_args=["-O3", "--timing", "--assert"], defines={"P6_CHECKS": 1},
                   plusargs=[f"+phy_tables={table}", f"+phy_dump={DUMP}"])
    finally:
        table.unlink()
