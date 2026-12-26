"""PH6: the full link. Our controller on our PHY at both ends (dv/phy/tb_full_link.sv), firmware in control.

    p6_link (Downstream Port) - PIPE - p6_phy - wires with loss, noise, jitter, skew - p6_phy - PIPE - p6_link (Upstream Port)

The test drives nothing between the two: it asks for the highest speed, gives TLP bytes at both ends and reads counters.

  train    2.5 GT/s, equalization at 32 GT/s, equalization at 64 GT/s with real evaluations by the PHY; then every Payload
           Flit arrives once, in order and unchanged, both ways, also through a Recovery
  noise    64 GT/s traffic at rising noise on the wires: corrected bytes and replays grow with it as the error rate
           measured by the eye monitor of the PHY says, and still no Payload Flit is lost or changed
"""

from __future__ import annotations

import math
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Lock, Timer
from cocotb.utils import get_sim_time

from dv.common.runner import REPO_ROOT, run_cocotb
from dv.phy.csr import PhyCsr, registers
from dv.phy.firmware_c import CFirmware
from refmodel.phy import channel

CHANNEL = {"none": 0, "short": 1, "medium": 2, "long": 3}
NOISE, RJ, DJ = 1e-3, 0.215 / 31.25, 0.938 / 31.25
L0, RCV_EQ, DL_ACTIVE = 10, 16, 4
STATES = ("Detect.Quiet", "Detect.Active", "Polling.Active", "Polling.Configuration", "Cfg.Linkwidth.Start",
          "Cfg.Linkwidth.Accept", "Cfg.Lanenum.Wait", "Cfg.Lanenum.Accept", "Cfg.Complete", "Cfg.Idle", "L0",
          "Rcv.RcvrLock", "Rcv.RcvrCfg", "Rcv.Idle", "Hot Reset", "Rcv.Speed", "Rcv.Equalization", "L1", "L2")
COUNTERS = ("tlp_tx", "tlp_rx", "tlp_bad", "flits", "fixed", "invalid", "replays", "naks", "timeouts", "recoveries")


class EndBus:
    """The register bus of one PHY; one access at a time."""

    def __init__(self, dut, end: int, bits: dict[str, int]):
        self.dut, self.end, self.bits, self.lock = dut, end, bits, Lock()

    def _bit(self, name: str, v: int) -> None:
        self.bits[name] = self.bits[name] & ~(1 << self.end) | v << self.end
        getattr(self.dut, name).value = self.bits[name]

    async def access(self, wr: int, addr: int, data: int) -> int:
        d, e = self.dut, self.end
        async with self.lock:
            await FallingEdge(d.csr_clk)
            d.csr_addr_i[e].value, d.csr_wdata_i[e].value = addr, data
            self._bit("csr_wr_i", wr)
            self._bit("csr_req_i", 1)
            await FallingEdge(d.csr_clk)
            self._bit("csr_req_i", 0)
            for _ in range(4):
                if int(d.csr_ack_o.value) >> e & 1:
                    return int(d.csr_rdata_o[e].value)
                await FallingEdge(d.csr_clk)
        raise AssertionError(f"no answer from register {addr:#x} of end {e}")


class LaneCsr(PhyCsr):
    def __init__(self, bus: EndBus, lane: int):
        self.bus, self.base = bus, lane << 7
        self.shadow = dict.fromkeys(registers(), 0)              # of the writes of the test, not of the firmware

    async def _access(self, wr: int, addr: int, data: int) -> int:
        return await self.bus.access(wr, self.base | addr, data)


class Full:
    def __init__(self, dut):
        self.dut = dut
        self.nl = len(dut.invert_i)

    async def start(self, name: str, ppm: tuple[float, float], noise: float = NOISE) -> None:
        d = self.dut
        rng = random.Random(cocotb.RANDOM_SEED)
        bits = {"csr_req_i": 0, "csr_wr_i": 0}
        for n in bits:
            getattr(d, n).value = 0
        for e in (0, 1):
            d.csr_addr_i[e].value = d.csr_wdata_i[e].value = 0
        d.seed_i.value = rng.getrandbits(24)
        d.ppm0_i.value, d.ppm1_i.value = ppm
        d.channel_i.value = CHANNEL[name]
        d.noise_i.value, d.rj_i.value, d.dj_i.value = noise, RJ, DJ
        d.skew_i.value = rng.uniform(0, 5)
        d.invert_i.value = rng.getrandbits(self.nl)
        d.reverse_i.value = int(self.nl > 1 and rng.random() < 0.5)
        d.adc_off_i.value = 0.03
        d.speed_req_i.value = d.retrain_req_i.value = d.tlp_goal_i.value = d.rst_n.value = 0
        Clock(d.csr_clk, 4_000, unit="ps").start()
        self.fw = [CFirmware([LaneCsr(EndBus(d, e, bits) if l == 0 else None, l) for l in range(self.nl)], self._fw_log(e))
                   for e in (0, 1)]
        for f in self.fw:
            for lane in f.lanes[1:]:
                lane.csr.bus = f.lanes[0].csr.bus
        await Timer(300, unit="ns")
        d.rst_n.value = 1
        self.tasks = [cocotb.start_soon(f.run()) for f in self.fw]
        self.watch = cocotb.start_soon(self._watch())

    def _fw_log(self, e: int):
        return lambda msg, *a: self.dut._log.info(f"end {e} " + msg, *a)

    async def _watch(self) -> None:
        """Every LTSSM change into the log; no broken rule of the PIPE interface."""
        d = self.dut
        last = [None, None]
        self.states: list[list[tuple[int, int]]] = [[], []]
        while True:
            await FallingEdge(d.csr_clk)
            assert int(d.err_o.value) == 0, "the MAC broke a rule of the PIPE interface"
            for e in (0, 1):
                now = int(d.ltssm_o[e].value), int(d.rate_o[e].value), int(d.eq_phase_o[e].value)
                if now != last[e]:
                    if self.states[e][-1:] != [now[:2]]:
                        self.states[e].append(now[:2])
                    phase = f" phase {now[2]}" if now[0] == RCV_EQ else ""
                    d._log.info("end %d: %s%s, rate %d", e, STATES[now[0]], phase, now[1])
                    last[e] = now

    def count(self) -> list[dict[str, int]]:
        return [{n: int(getattr(self.dut, n + "_o")[e].value) for n in COUNTERS} for e in (0, 1)]

    async def until(self, cond, what: str, us: float) -> None:
        t0 = get_sim_time("us")
        while not cond():
            await Timer(100, unit="ns")
            if self.watch.done():
                self.watch.result()
            assert get_sim_time("us") - t0 < us, (what, [[STATES[s], r] for s, r in (x[-1] for x in self.states)], self.count())

    def up(self, rate: int) -> bool:
        d = self.dut
        return all(int(d.ltssm_o[e].value) == L0 and int(d.rate_o[e].value) == rate for e in (0, 1))

    async def to_64g(self) -> None:
        d = self.dut
        await self.until(lambda: self.up(0), "L0 at 2.5 GT/s", 400)
        assert [int(d.width_o[e].value) for e in (0, 1)] == [self.nl] * 2
        d.speed_req_i.value = 3
        await self.until(lambda: self.up(5) and all(int(d.dl_state_o[e].value) == DL_ACTIVE for e in (0, 1)),
                         "DL_Active at 64 GT/s", 4_000)
        assert [int(d.width_o[e].value) for e in (0, 1)] == [self.nl] * 2

    async def traffic(self, n: int, us: float) -> list[dict[str, int]]:
        """n more Payload Flits each way; what the counters show for them."""
        d = self.dut
        a = self.count()
        goal = int(d.tlp_goal_i.value) + n
        d.tlp_goal_i.value = goal
        await self.until(lambda: all(c["tlp_rx"] == goal for c in self.count()), f"{n} Payload Flits", us)
        b = self.count()
        assert [c["tlp_bad"] for c in b] == [0, 0], b
        return [{k: y[k] - x[k] for k in x} for x, y in zip(a, b)]

    async def rms(self, e: int, lane: int = 0) -> float:
        """rms error of the slicer of one Lane over 2048 blocks (levels are 64 apart), by the eye monitor."""
        csr = self.fw[e].lanes[lane].csr
        await csr.write("eye_ctrl", len=11, off=16)
        await csr.write("rx_cmd", eye_start=1)
        await Timer(100, unit="ns")
        while not (await csr.read("rx_status"))["eye_done"]:
            await Timer(200, unit="ns")
        mse = (await csr.read("eye_mse_lo"))["mse"] | (await csr.read("eye_mse_hi"))["mse"] << 32
        return math.sqrt(mse / (32 << 11))

    async def end(self) -> None:
        self.watch.cancel()
        for f, t in zip(self.fw, self.tasks):
            f.stop = True
            await t


@cocotb.test()
async def train(dut):
    p = Full(dut)
    await p.start(os.environ["CHANNEL"], (300.0, -300.0))
    await p.to_64g()
    for e in (0, 1):
        eq = [r for s, r in p.states[e] if s == RCV_EQ]
        assert eq == [4, 5], p.states[e]                          # one equalization at 32 GT/s, one at 64 GT/s
        dut._log.info("end %d: evaluations %s", e, [len(l.times.get("evaluate", ())) for l in p.fw[e].lanes])
    dut._log.info("64 GT/s after %.0f us", get_sim_time("us"))
    got = await p.traffic(300, 200)
    dut._log.info("traffic: %s", got)
    dut.retrain_req_i.value = 2
    await FallingEdge(dut.csr_clk)
    dut.retrain_req_i.value = 0
    got = await p.traffic(300, 300)
    dut._log.info("traffic with a Recovery: %s", got)
    assert all(c["recoveries"] >= 1 for c in got)
    await p.end()


def _expected(rms: float, flits: int) -> tuple[float, float]:
    """Corrected bytes and lost flits. Symbol errors of PAM4 with Gaussian error, and what they do: 1024 symbols per flit, in
    three FEC groups. A group corrects one wrong byte; two in a group spoil the flit, and it is sent again."""
    ser = 0.75 * math.erfc(32 / rms / math.sqrt(2))                     # 1.5 Q(distance / rms)
    lam = 1024 * ser / 3                                                # per group
    return 3 * flits * lam * math.exp(-lam), flits * (1 - ((1 + lam) * math.exp(-lam)) ** 3)


@cocotb.test()
async def noise(dut):
    p = Full(dut)
    await p.start(os.environ["CHANNEL"], (-300.0, 300.0))
    await p.to_64g()
    rows = []
    for mv in LEVELS:
        dut.noise_i.value = mv * 1e-3
        await Timer(5, unit="us")
        rms = [await p.rms(e) for e in (0, 1)]
        got = await p.traffic(1000, 400)
        if mv == LEVELS[-1]:
            # more flits until so many lost ones are due that their number can be compared with the theory below
            for _ in range(11):
                if min(_expected(rms[e], got[e]["flits"])[1] for e in (0, 1)) >= 20:
                    break
                more = await p.traffic(1000, 400)
                got = [{k: g[k] + m[k] for k in g} for g, m in zip(got, more)]
        for e in (0, 1):
            c = got[e]
            fixed, invalid = _expected(rms[e], c["flits"])
            rows.append((fixed, c["fixed"], invalid, c["invalid"]))
            dut._log.info("noise %.1f mV, end %d: rms %.2f, corrected %d (expected %.1f), invalid %d (%.1f); %s", mv, e,
                          rms[e], c["fixed"], fixed, c["invalid"], invalid, c)
            assert c["fixed"] + c["invalid"] > 0 or fixed < 10
            for want, is_ in ((fixed, c["fixed"]), (invalid, c["invalid"])):
                if want >= 20:
                    assert want / 2 <= is_ <= want * 2, f"{mv} mV, end {e}: {is_}, expected {want:.0f}"
                elif want < 1:
                    assert is_ <= 8, f"{mv} mV, end {e}: {is_}, expected {want:.2f}"
        # a flit that one end cannot use is asked for again, and sent again by the other end
        for e in (0, 1):
            if got[e]["invalid"] >= 10:
                assert got[e]["naks"] >= got[e]["invalid"] // 4 and got[1 - e]["replays"] > 0, got
        if all(g["invalid"] == 0 and g["recoveries"] == 0 for g in got):
            assert all(g["replays"] == 0 for g in got), got
    for e in (0, 1):
        assert rows[e][1] == 0 and rows[-2 + e][1] > 50, rows                      # none at first, many at the end
        seen = [r[1] for r in rows[e::2]]
        assert seen == sorted(seen), f"end {e}: corrected {seen} does not grow with the noise"
    assert rows[-1][3] + rows[-2][3] > 10, rows                                    # flits lost, and replayed
    await p.end()


# mV rms at the VGA input. At 8.5 mV one flit in three or more is lost: the Link only replays and goes through Recovery
LEVELS = (1.0, 5.0, 6.0, 7.0)


@pytest.mark.parametrize("lanes, name, case", [(1, "medium", "train"), (4, "medium", "train"), (1, "medium", "noise")])
def test_full_link(lanes, name, case):
    table = REPO_ROOT / "build" / "phy" / f"step_tables.full.{os.getpid()}.hex"
    table.parent.mkdir(parents=True, exist_ok=True)
    channel.write_tables(table)
    try:
        run_cocotb("dv/phy/tb_full_link.f", "tb_full_link", "dv.test.full.test_full_link", testcase=case, expect_tests=1,
                   parameters={"NL": lanes}, build_name=f"tb_full_link_x{lanes}",
                   build_args=["-O3", "--timing", "--assert", "-CFLAGS", "-O3 -march=native"], defines={"P6_CHECKS": 1},
                   plusargs=[f"+phy_tables={table}"], pins_only=True, extra_env={"CHANNEL": name})
    finally:
        table.unlink()
