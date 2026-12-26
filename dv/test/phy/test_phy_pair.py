"""Two PHYs on a link (dv/phy/tb_phy_pair.sv): a PIPE MAC agent at each end, and the firmware sequences of
dv/phy/firmware_model.py, which use only registers. Each end has its own reference clock. Every case runs with the
Python sequences and with the C firmware (dv/phy/firmware_c.py).

  bring_up        receiver detection, P0, 2.5 GT/s both ways, change to 64 GT/s, training on two levels, PAM4: no errors
                  on RxData, on three channels, clocks up to 600 ppm apart
  bring_up_strong the preset with the most boost on the short channel: the training needs a second attempt,
                  and the eye has margin afterwards (lock point of the clock recovery)
  bring_up_preset10  the same with preset 10, the boost limit test of the transmitter
  presets         figure of merit of all presets over RxEqEval, against the Python Lane: the same order
  interruptions   evaluation ended early, late answers, RxStandby and loss of signal during a training, RxEqTraining
  rate_32g        32 GT/s, evaluation in NRZ, back to 2.5 GT/s
"""

from __future__ import annotations

import os
import random

import cocotb
import numpy as np
import pytest
from cocotb.clock import Clock
from cocotb.triggers import Combine, Timer, with_timeout

from dv.common.runner import REPO_ROOT, run_cocotb
from dv.phy import firmware_model
from dv.phy.csr import PhyCsr
from dv.phy.firmware_c import CFirmware
from dv.phy.firmware_model import PhyFirmware
from dv.phy.pipe_mac import P0, P1, Pins, PipeMac
from refmodel.phy import channel, link, rx, tx

CHANNEL = {"none": 0, "short": 1, "medium": 2, "long": 3}
NOISE, RJ, DJ = 1e-3, 0.215 / 31.25, 0.938 / 31.25


class CsrPort:
    """The register bus of one end, for PhyCsr."""

    def __init__(self, dut, pins: Pins, end: int):
        for n in ("addr_i", "wdata_i"):
            setattr(self, "csr_" + n, getattr(dut, "csr_" + n)[end])
        for n in ("req_i", "wr_i"):
            setattr(self, "csr_" + n, BitPin(pins, "csr_" + n, end))
        self.csr_ack_o, self.csr_rdata_o = dut.g_end[end].u_end.csr_ack_o, dut.g_end[end].u_end.csr_rdata_o


class BitPin:
    def __init__(self, pins: Pins, name: str, end: int):
        self.pins, self.name, self.end = pins, name, end

    @property
    def value(self) -> int:
        return self.pins.now[self.name] >> self.end & 1

    @value.setter
    def value(self, v: int) -> None:
        self.pins.bit(self.name, self.end, v)


class Pair:
    def __init__(self, dut):
        self.dut = dut

    async def start(self, name: str, ppm: tuple[float, float] = (300.0, -300.0)) -> None:
        d = self.dut
        pins = Pins(d)
        for n in ("csr_req_i", "csr_wr_i"):
            pins.bit(n, 0, 0)
        d.channel_i.value = CHANNEL[name]
        d.noise_i.value, d.rj_i.value, d.dj_i.value = NOISE, RJ, DJ
        d.seed_i.value = cocotb.RANDOM_SEED & 0x7FFFFFFF
        d.order_i.value = 31
        self.adc_off = [random.Random(cocotb.RANDOM_SEED + e).uniform(-0.03, 0.03) for e in (0, 1)]       # +/-3.2 LSB
        d.receiver_i.value = 3
        d.adc_off0_i.value, d.adc_off1_i.value = self.adc_off
        d.ppm0_i.value, d.ppm1_i.value = ppm
        d.rst_n.value = 0
        for e in (0, 1):
            d.csr_addr_i[e].value = d.csr_wdata_i[e].value = 0
        self.mac = [PipeMac(d, pins, e, cocotb.RANDOM_SEED + e) for e in (0, 1)]
        if not hasattr(self, "clk"):
            self.clk = Clock(d.csr_clk, 4_000, unit="ps")
            self.clk.start()
        csr = [PhyCsr(CsrPort(d, pins, e), d.csr_clk) for e in (0, 1)]
        if os.environ.get("PHY_FW") == "c":
            self.run = [CFirmware([c], d._log.info) for c in csr]
            self.fw = [f.lanes[0] for f in self.run]
        else:
            self.run = self.fw = [PhyFirmware(c, d._log.info) for c in csr]
        await Timer(300, unit="ns")
        assert [d.g_end[e].u_end.ppm_i.value for e in (0, 1)] == list(ppm)
        d.rst_n.value = 1
        self.tasks = [cocotb.start_soon(f.run()) for f in self.run]

    async def both(self, fn) -> None:
        await Combine(*(cocotb.start_soon(fn(m)) for m in self.mac))

    async def to_l0(self) -> None:
        """Reset, detection, P0, data at 2.5 GT/s."""
        async def one(m: PipeMac) -> None:
            await m.reset()
            assert await m.detect()
            await m.power(P0)
            m.send()
            await m.wait_lock(60_000)

        await self.both(one)

    async def change(self, rate: int, coeffs: tx.Coeffs) -> None:
        """Both ends to another rate, not at the same moment; then data (two levels first at 64 GT/s)."""
        async def one(m: PipeMac) -> None:
            await m.clocks(3 + 40 * m.end)
            await m.change_rate(rate)
            await m.settings(coeffs, two_levels=rate == 5)
            await m.listen()
            m.send(two_levels=rate == 5)

        await self.both(one)
        for f, m in zip(self.fw, self.mac):
            await m.until(lambda f=f: f.trained, "end of the training", 200_000)

    async def pam4(self) -> None:
        """TS0 are over: PAM4 data, then PAM4RestrictedLevels = 0."""
        for m in self.mac:
            m.send()
        await self.both(lambda m: m.restricted(False))
        for f, m in zip(self.fw, self.mac):
            await m.until(lambda f=f: f.pam4, "PAM4", 20_000)

    async def margin(self) -> list[float]:
        """Smallest distance to a threshold in 65,536 symbols (levels are 64 apart), mean of 12 measurements, each end."""
        async def one(f: PhyFirmware) -> float:
            worst = []
            for _ in range(12):
                await f.csr.write("eye_ctrl", len=11)
                await f.csr.write("rx_cmd", eye_start=1)
                for _ in range(200):                               # one takes about 2 us
                    if (await f.csr.read("rx_status"))["eye_done"]:
                        break
                    await Timer(100, unit="ns")
                else:
                    raise AssertionError("the eye measurement does not end")
                eyes = [await f.csr.read(f"eye{i}") for i in range(3)]
                worst.append(min(min(e.values()) for e in eyes))
            return sum(worst) / len(worst)

        tasks = [cocotb.start_soon(one(f)) for f in self.fw]
        return [await with_timeout(t, 200, "us") for t in tasks]

    async def no_errors(self, bits: int) -> list[tuple[int, int]]:
        out: dict[int, tuple[int, int]] = {}

        async def one(m: PipeMac) -> None:
            await m.wait_lock(30_000)
            out[m.end] = await m.count(bits)

        await self.both(one)
        assert all(e == 0 for e, _ in out.values()), out
        return [out[0], out[1]]

    async def offsets(self, name: str) -> None:
        """The offset of each ADC is trimmed away."""
        trim = [(await f.csr.read("rx_start"))["offset"] for f in self.fw]
        want = [-off / (0.3 / 512) for off in self.adc_off]            # steps of 1/16 LSB
        self.dut._log.info("%s: ADC offset trimmed by %s, exact %s", name, trim, [round(w, 1) for w in want])
        assert all(abs(t - w) <= 3 for t, w in zip(trim, want)), (trim, want)

    async def end(self) -> None:
        """Last step of each test: no broken rule on the message buses, firmware stopped."""
        assert sum(m.bus.errors for m in self.mac) == 0
        for f, t in zip(self.run, self.tasks):
            f.stop = True                                          # ends after its step: a cancelled register access
            await with_timeout(t, 200, "us")                       # can keep the lock of the bus


async def _bring_up(dut, name: str, ppm: tuple[float, float], preset: int = 0) -> Pair:
    p = Pair(dut)
    await p.start(name, ppm)
    await p.to_l0()
    await p.no_errors(20_000)
    await p.change(5, tx.Q[preset])
    await p.pam4()
    await Timer(3, unit="us")
    n = await p.no_errors(200_000)
    for f in p.fw:
        now = await f.csr.read("rx_now")
        dut._log.info("%s: CTLE %d, VGA %d, taps %s, d1 %d, errors %s, times %s", name, f.ctle, now["vga"],
                      await f.csr.read_taps(), now["d1"], n, {k: [round(t) for t in v] for k, v in f.times.items()})
    dut._log.info("%s: stopped %s", name, [f.stopped for f in p.fw])
    await p.offsets(name)
    await p.end()
    return p


@cocotb.test()
async def bring_up_long(dut):
    await _bring_up(dut, "long", (300.0, -300.0))


@cocotb.test()
async def bring_up_medium(dut):
    await _bring_up(dut, "medium", (-300.0, 300.0))


@cocotb.test()
async def bring_up_short(dut):
    p = await _bring_up(dut, "short", (0.0, 100.0))
    m = await p.margin()
    dut._log.info("short, preset 0: distance to a threshold %s", [round(x, 1) for x in m])
    assert min(m) >= 10, m


@cocotb.test()
async def bring_up_strong(dut):
    """Preset 4 on the short channel: far too much boost, no lock from the first CTLE setting."""
    p = await _bring_up(dut, "short", (0.0, 100.0), 4)
    assert all(f.attempt > 0 and f.trained for f in p.fw), [f.attempt for f in p.fw]
    m = await p.margin()
    dut._log.info("short, preset 4: distance to a threshold %s", [round(x, 1) for x in m])
    assert min(m) >= 10, m                                         # 4 to 9 with the lock point of the long channel


@cocotb.test()
async def bring_up_preset10(dut):
    """Even more boost than with preset 4."""
    p = await _bring_up(dut, "short", (0.0, 100.0), 10)
    m = await p.margin()
    dut._log.info("short, preset 10: distance to a threshold %s", [round(x, 1) for x in m])
    assert min(m) >= 6, m


def python_foms(name: str, ctle: int) -> dict[int, int]:
    """Figure of merit of the Python Lane for each preset, fully adapted, at this CTLE setting; mean of three runs."""
    st = channel.step_response("64", channel.CHANNELS[name], ctle)
    out = {}
    for q in range(10):
        runs = []
        for k in range(3):
            sym = link.training_symbols(np.random.default_rng(20 + q + 100 * k), True, 1024)
            w = link.Wire(sym, tx.Q[q], st, link.Impairments(noise=NOISE, rj=RJ, dj=DJ), seed=q + 100 * k)
            res = link.bring_up(w).run(1024)
            runs.append(rx.eye_monitor(res.z, res.s, True, 0).figure_of_merit())
        out[q] = round(sum(runs) / 3)
    return out


async def _presets(dut, name: str) -> None:
    p = Pair(dut)
    await p.start(name)
    await p.to_l0()
    await p.change(5, tx.Q[0])
    await p.pam4()
    rcv, far = p.mac
    foms: dict[int, int] = {}
    longest = 0.0
    order = list(range(10))
    np.random.default_rng(cocotb.RANDOM_SEED).shuffle(order)
    for q in order:
        await far.coeffs(tx.Q[q])                                  # the partner applies the preset asked for
        await Timer(500, unit="ns")
        foms[q] = await rcv.evaluate()
        longest = max(longest, rcv.eval_ns)
    foms = dict(sorted(foms.items()))
    await p.offsets(name)
    want = python_foms(name, p.fw[0].ctle)
    # One evaluation scatters by 2 to 3: a difference of 10 is clear
    clear = [(a, b) for a in range(10) for b in range(10) if want[a] - want[b] >= 10]
    wrong = [(a, b) for a, b in clear if foms[a] <= foms[b]]
    dut._log.info("%s, CTLE %d: PHY %s", name, p.fw[0].ctle, foms)
    dut._log.info("%s, Python Lane: %s; %d clear pairs, wrong order %s; longest evaluation %.1f us", name, want,
                  len(clear), wrong, longest / 1000)
    assert not wrong and len(clear) >= 12
    assert max(abs(foms[q] - want[q]) for q in foms) <= 12
    assert longest < 2_000_000                                     # 2 ms, PCIe 6.0 §4.2.7.4.2
    # the best preset in use: a last evaluation, the end of the equalization phase, then data without errors
    best = max(foms, key=foms.get)
    await far.coeffs(tx.Q[best])
    await Timer(500, unit="ns")
    assert abs(await rcv.evaluate() - foms[best]) <= 8
    await rcv.bus.write((0x006, 0))
    await rcv.until(lambda: p.fw[0].eq_since is None, "end of the equalization mode", 5_000)
    await p.no_errors(100_000)
    await p.end()


@cocotb.test()
async def presets_long(dut):
    await _presets(dut, "long")


@cocotb.test()
async def presets_medium(dut):
    await _presets(dut, "medium")


@cocotb.test()
async def interruptions(dut):
    p = Pair(dut)
    await p.start("medium")
    await p.to_l0()
    await p.change(5, tx.Q[1])
    await p.pam4()
    a, b = p.mac
    fw = p.fw[0]
    good = await a.evaluate()
    # the MAC ends the evaluation: 0 comes at once, and the firmware stops; the next one gets its own answer
    for ns in (100, 900, 2_400):
        n = fw.stopped
        await a.bus.write((0x006, 3))
        await Timer(ns, unit="ns")
        await a.bus.write((0x006, 2))
        t, g = await a.bus.answer(60)
        assert g == [(0x00A, 0)]
        again = await a.evaluate()
        assert abs(again - good) <= 8 and fw.stopped > n, (good, again)
    # RxEqTraining: RxEqTrainDone comes once
    await a.bus.write((0x004, 1))
    await a.until(lambda: a.bus.got, "RxEqTrainDone", 20_000)
    assert [g for _, g in a.bus.got] == [[(0x007, 1)]]
    a.bus.got.clear()
    # RxStandby during an evaluation
    n = fw.stopped
    await a.bus.write((0x006, 3))
    await Timer(500, unit="ns")
    a.bit("rx_standby_i", 1)
    await Timer(1, unit="us")
    assert fw.stopped > n
    await a.bus.write((0x006, 0))
    await a.listen()
    a.bus.got.clear()
    await Timer(3, unit="us")
    await p.no_errors(50_000)
    # the partner goes to Electrical Idle and comes back: RxElecIdle, RxValid = 0, a new training
    b.idle()
    await a.until(lambda: int(a.pin.rx_elec_idle_o.value), "RxElecIdle", 1_000)
    await a.until(lambda: not int(a.pin.rx_valid_o.value), "end of RxValid", 5_000)
    await a.restricted(True)
    b.send(two_levels=True)
    await a.until(lambda: not int(a.pin.rx_elec_idle_o.value), "end of RxElecIdle", 1_000)
    # and again idle in the middle of this training
    await Timer(2, unit="us")
    n = fw.stopped
    b.idle()
    await Timer(2, unit="us")
    assert fw.stopped > n and not fw.trained
    b.send(two_levels=True)
    await a.until(lambda: fw.trained, "training", 100_000)
    b.send()
    await a.restricted(False)
    await a.until(lambda: fw.pam4, "PAM4", 20_000)
    await Timer(3, unit="us")
    await p.no_errors(50_000)
    await p.end()


@cocotb.test()
async def rate_32g(dut):
    p = Pair(dut)
    await p.start("long", (200.0, -400.0))
    await p.to_l0()
    await p.change(4, tx.P[8])
    await p.no_errors(100_000)
    foms = {}
    for k in (4, 7, 0):
        await p.mac[1].coeffs(tx.P[k])
        await Timer(500, unit="ns")
        foms[k] = await p.mac[0].evaluate()
    dut._log.info("32 GT/s: figure of merit %s, CTLE %d", foms, p.fw[0].ctle)
    assert all(0 < v < 255 for v in foms.values()) and len(set(foms.values())) > 1
    await p.change(0, tx.Q[0])
    await p.no_errors(20_000)
    await p.change(5, tx.Q[0])
    await p.pam4()
    await Timer(3, unit="us")
    await p.no_errors(50_000)

    async def end(m: PipeMac) -> None:                            # Electrical Idle, P1, detection without a receiver
        m.idle()
        m.bit("chk_en_i", 0)
        await m.clocks(20)
        await m.power(P1)

    await p.both(end)
    dut.receiver_i.value = 2
    assert [await m.detect() for m in p.mac] == [False, True]
    await p.end()


CASES = ("bring_up_long", "bring_up_medium", "bring_up_short", "bring_up_strong", "bring_up_preset10", "presets_long",
         "presets_medium", "interruptions", "rate_32g")
assert firmware_model.EYE_LEN == 9


@pytest.mark.parametrize("fw", ("python", "c"))
@pytest.mark.parametrize("case", CASES)
def test_phy_pair(case, fw):
    table = REPO_ROOT / "build" / "phy" / f"step_tables.pair.{case}.{os.getpid()}.hex"
    table.parent.mkdir(parents=True, exist_ok=True)
    channel.write_tables(table)
    try:
        run_cocotb("dv/phy/tb_phy_pair.f", "tb_phy_pair", "dv.test.phy.test_phy_pair", testcase=case, expect_tests=1,
                   build_args=["-O3", "--timing", "--assert"], defines={"P6_CHECKS": 1},
                   plusargs=[f"+phy_tables={table}"], pins_only=True, extra_env={"PHY_FW": fw})
    finally:
        table.unlink()
