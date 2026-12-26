"""PIPE handshakes of the whole PHY digital part (p6_phy, two Lanes) with the C firmware on its registers. No analog
models: the receivers see random codes, so they never lock.

  abort_eval, abort_train    RxStandby or PowerDown changes during RxEqEval or RxEqTraining: "the PHY must abort the
                  request and return the handshake acknowledgment" (PIPE 7.1 Table 6-5, PowerDown and RxStandby). The
                  acknowledgment is a write of register Ah (§8.21) or RxEqTrainDone in 7h (Table 7-6)
  abort_race      the same with the change 1 to 8 PCLKs after the last byte of the request
  random_aborts   PowerDown (P1, or P2 with PCLK stopped after PhyStatus) and RxStandby of either Lane at random moments
                  during both requests, other writes on the message bus, answers of the firmware at any time, also late:
                  exactly one acknowledgment for each request (the figure of merit of this evaluation, or 0), before
                  PhyStatus of a new PowerDown; PhyStatus always comes, one PCLK long; the bus works after each P2
  other_lane      RxStandby is one signal per Lane: a change on Lane 0 does not end the training of Lane 1
  no_old_settings after a rate change the receiver starts with the values written during the calibration
                  (phy_csr.md §3): RxValid stays 0 until the firmware sets `stable` again
  every_lane      the calibration ends (PhyStatus) when the last Lane has said so, in any order (phy_top.md §1)
  elec_idle       RxElecIdle rises after 4 PCLKs without a signal, not before, and falls at once; in P2 it follows the
                  detector without PCLK (phy_top.md §1)
"""

from __future__ import annotations

import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

from dv.common.runner import run_cocotb
from dv.phy.csr import PhyCsr
from dv.phy.firmware_c import CFirmware
from dv.phy.msgbus_mac import Mac

NL = 2
P0, P1 = 0, 2


class LanePins:
    """Pins of one Lane's message bus, for Mac."""

    class Pin:
        def __init__(self, get, put=None):
            self.get, self.put = get, put

        @property
        def value(self) -> int:
            return self.get()

        @value.setter
        def value(self, v: int) -> None:
            self.put(v)

    def __init__(self, bench, l: int):
        d = bench.dut
        self.clk = d.pclk
        self.p2m_o = self.Pin(lambda: int(d.p2m_o.value) >> 8 * l & 0xFF)
        self.err_o = self.Pin(lambda: int(d.err_o.value))
        self.m2p_i = self.Pin(lambda: bench.m2p[l], lambda v: bench.set_m2p(l, v))


class LaneCsr(PhyCsr):
    def __init__(self, dut, l: int, lock):
        super().__init__(dut, dut.csr_clk)
        self.l, self.lock = l, lock or self.lock

    async def _bus(self, wr: int, addr: int, data: int) -> int:
        return await super()._bus(wr, self.l << 7 | addr, data)


class Bench:
    def __init__(self, dut):
        self.dut, self.m2p, self.stby = dut, [0] * NL, 0
        self.rng = random.Random(cocotb.RANDOM_SEED)

    def set_m2p(self, l: int, v: int) -> None:
        self.m2p[l] = v
        self.dut.m2p_i.value = sum(x << 8 * k for k, x in enumerate(self.m2p))

    async def start(self, firmware: bool, codes: bool = True) -> None:
        """codes: random ADC codes; without them the simulation is much faster."""
        d = self.dut
        for n in ("reset_n_i", "rate_i", "pclk_rate_i", "tx_detect_rx_i", "pclk_change_ack_i", "tx_data_i",
                  "tx_data_valid_i", "rx_standby_i", "m2p_i", "rxdet_done_i", "rxdet_i", "rx_codes_i", "rx_edge_neg_i",
                  "csr_req_i", "csr_wr_i", "csr_addr_i", "csr_wdata_i"):
            getattr(d, n).value = 0
        d.power_down_i.value, d.tx_elec_idle_i.value, d.pll_lock_i.value, d.rx_sig_i.value = P1, 0xFF, 1, 3
        for c in (d.tx_clk, d.csr_clk):
            Clock(c, 1000 if c is d.tx_clk else 4000, unit="ps").start()
        self.pclk = Clock(d.pclk, 16_000, unit="ps")
        self.pclk.start()
        cocotb.start_soon(self._rx(codes))
        first = LaneCsr(d, 0, None)
        self.csr = [first, LaneCsr(d, 1, first.lock)]
        await Timer(100, unit="ns")
        d.reset_n_i.value = 1
        self.fw = None
        if firmware:
            self.fw = CFirmware(self.csr, d._log.info)
            self.fw_task = cocotb.start_soon(self.fw.run())
        self.bus = [Mac(LanePins(self, l), random.Random(self.rng.random())) for l in range(NL)]
        await Timer(100, unit="ns")
        self.bus_tasks = [cocotb.start_soon(b.run()) for b in self.bus]

    async def _rx(self, codes: bool) -> None:
        """Receiver clocks of 1 GHz and random codes."""
        d = self.dut
        while True:
            d.rx_dsp_clk.value = 0
            if codes:
                d.rx_codes_i.value, d.rx_edge_neg_i.value = self.rng.getrandbits(384), self.rng.getrandbits(64)
            await Timer(500, unit="ps")
            d.rx_dsp_clk.value = 3
            await Timer(500, unit="ps")

    async def until(self, cond, what: str, ns: int = 20_000) -> None:
        for _ in range(ns):
            if cond():
                return
            await Timer(1, unit="ns")
        raise AssertionError(f"no {what} within {ns} ns")

    async def status(self, what: str) -> None:
        await self.until(lambda: int(self.dut.phy_status_o.value) == 1, f"PhyStatus after {what}")
        await self.until(lambda: int(self.dut.phy_status_o.value) == 0, f"end of PhyStatus after {what}")

    async def power(self, pd: int) -> None:
        await FallingEdge(self.dut.pclk)
        self.dut.power_down_i.value = pd
        await self.status("PowerDown")

    def standby(self, lanes: int) -> None:
        self.stby = lanes
        self.dut.rx_standby_i.value = lanes

    async def rate(self, rate: int) -> None:
        """Rate change with RxStandby on every Lane; leaves RxStandby on."""
        d = self.dut
        await FallingEdge(d.pclk)
        self.standby(3)
        await Timer(100, unit="ns")
        await FallingEdge(d.pclk)
        d.rate_i.value, d.pclk_rate_i.value = rate, {0: 0, 4: 3, 5: 4}[rate]
        await self.until(lambda: int(d.pclk_change_ok_o.value) == 1, "PclkChangeOk")
        self.pclk.stop()
        self.pclk = Clock(d.pclk, {0: 16_000, 4: 2000, 5: 1000}[rate], unit="ps")
        self.pclk.start()
        await FallingEdge(d.pclk)
        d.pclk_change_ack_i.value = 1

    async def rate_end(self) -> None:
        await self.status("Rate")
        await FallingEdge(self.dut.pclk)
        self.dut.pclk_change_ack_i.value = 0
        for _ in range(4):
            await FallingEdge(self.dut.pclk)

    async def ready(self) -> None:
        """64 GT/s, P0, receivers on, the firmware is in its training."""
        await self.until(lambda: int(self.dut.phy_status_o.value) == 0, "end of reset")
        await self.power(P0)
        await self.rate(5)
        await self.rate_end()
        self.standby(0)
        await Timer(1, unit="us")
        for b in self.bus:
            b.got.clear()

    async def end(self) -> None:
        if self.fw:
            self.fw.stop = True
            await self.fw_task


ACK = {"eval": ((0x006, 3), 0x00A), "train": ((0x004, 1), 0x007)}


async def _abort(dut, what: str) -> None:
    b = Bench(dut)
    await b.start(True)
    await b.ready()
    request, answer = ACK[what]
    result = {}
    for change in ("standby", "power"):
        await b.bus[0].write(request)
        await Timer(1, unit="us")
        assert not b.bus[0].got                                      # still open: the receiver never locks
        if change == "standby":
            b.standby(3)
        else:
            await b.power(P1)
        await Timer(5, unit="us")
        result[change] = [g for _, g in b.bus[0].got]
        b.bus[0].got.clear()
        if what == "eval":
            await b.bus[0].write((0x006, 0))
        if change == "standby":
            b.standby(0)
        else:
            await b.power(P0)
        await Timer(2, unit="us")
        b.bus[0].got.clear()
    await b.end()
    dut._log.info("%s: writes to the MAC after the abort: %s", what, result)
    for change, got in result.items():
        assert len(got) == 1 and got[0][0][0] == answer, f"{what} ended by {change}: no acknowledgment, got {got}"


@cocotb.test()
async def abort_eval(dut):
    await _abort(dut, "eval")


@cocotb.test()
async def abort_train(dut):
    await _abort(dut, "train")


@cocotb.test()
async def abort_race(dut):
    b = Bench(dut)
    await b.start(False)
    fw = cocotb.start_soon(_calibrate(b, 2))
    await b.ready()
    await fw
    bad = []
    for what, change, gap in ((w, c, g) for w in ACK for c in ("standby", "power") for g in range(1, 9)):
        request, answer = ACK[what]
        bus = b.bus[0]
        t0 = bus.last_sent
        task = cocotb.start_soon(bus.write(request))
        while bus.out or bus.last_sent == t0:                         # the last byte is on the bus from here on
            await FallingEdge(dut.pclk)
        for _ in range(gap - (bus.t - bus.last_sent)):
            await FallingEdge(dut.pclk)
        assert bus.t - bus.last_sent == gap
        if change == "standby":
            b.standby(1)
        else:
            dut.power_down_i.value = P1
        await Timer(1, unit="us")
        await task
        got = [g for _, g in bus.got]
        if [g[0][0] for g in got] != [answer]:
            bad.append((what, change, gap, got))
        if change == "standby":
            b.standby(0)
        else:
            dut.power_down_i.value = P0
        await Timer(200, unit="ns")
        if what == "eval":
            await bus.write((0x006, 0))
        for l in (0, 1):                                              # a request that is still open must not go on
            st = await b.csr[l].read("pipe_status")
            await b.csr[l].write("pipe_train", seq=st["train_seq"])
            await b.csr[l].write("pipe_cmd", train_done=1)
        await Timer(300, unit="ns")
        bus.got.clear()
    assert not bad, f"not acknowledged once: (request, change, PCLKs between, writes) {bad}"


@cocotb.test()
async def random_aborts(dut):
    b = Bench(dut)
    rng = b.rng
    dut._log.info("SEED=%d", cocotb.RANDOM_SEED)
    await b.start(False, codes=False)
    stat = {"answered": 0, "aborted": 0, "late": 0, "P1": 0, "P2": 0, "standby": 0}
    value: dict[tuple[int, int], int] = {}                            # figure of merit given: (Lane, number)
    trained: set[tuple[int, int]] = set()                             # train_done given: (Lane, number)

    async def firmware(l: int, seed: int) -> None:
        """Answers each request once, after a random time, with its number; also when it has been ended meanwhile."""
        own, c = random.Random(seed), b.csr[l]
        while True:
            st = await c.read("pipe_status")
            what = next((w for w in ("cal", "eval", "train") if st[w]), None)
            num = (await c.read("pipe_eval"))["seq"] if what == "eval" else None
            if what in ("eval", "train"):
                await Timer(own.choice((1, 50, 200, 1000, 4000)) + own.randrange(40), unit="ns")
                if not (await c.read("pipe_status"))[what]:
                    stat["late"] += 1
            if what == "eval":
                value[l, num] = v = own.randint(1, 255)
                await c.write("pipe_fom", value=v, seq=num)
                await c.write("pipe_cmd", fom=1)
            elif what == "train":
                await c.write("pipe_train", seq=st["train_seq"])
                trained.add((l, st["train_seq"]))
                await c.write("pipe_cmd", train_done=1)
            elif what == "cal":
                await c.write("pipe_cmd", cal_done=1)
            else:
                await Timer(20 + own.randrange(40), unit="ns")

    for l in range(NL):
        cocotb.start_soon(firmware(l, rng.getrandbits(32)))
    await b.ready()
    on = [True, True]                                                 # RxStandby = 0 on this Lane
    p0 = True
    n_eval, n_train = [0, 0], [0, 0]
    open_ = [None, None]                                              # request that waits for its acknowledgment
    count = [0, 0]
    ended_at = [None, None]                                           # PCLK of the change that ends the request

    async def lane(l: int, seed: int) -> None:
        own, bus = random.Random(seed), b.bus[l]
        while True:
            await bus.clocks(own.choice((0, 3, 20, 200)))
            if own.random() < 0.5:                                    # other traffic
                await bus.write(*((0x402 + k, own.randrange(25)) for k in range(3)))
            preset = own.random() < 0.3
            if not (p0 and on[l] and not hold):
                continue
            busy[l] = True
            if preset:
                await bus.write((0x405, 0x80 | own.randint(22, 33)))
            what = own.choice(tuple(ACK))
            if not (p0 and on[l] and not hold):
                busy[l] = False
                continue
            request, answer = ACK[what]
            if what == "eval":
                n_eval[l] = (n_eval[l] + 1) % 4096
                value.pop((l, n_eval[l]), None)
            else:
                n_train[l] += 1
            await bus.write(request)                                  # returns with the write_ack
            open_[l], ended_at[l] = what, None
            busy[l] = False
            for _ in range(60_000):
                hit = [g for _, g in bus.got if g[0][0] in (0x00A, 0x007)]
                if hit:
                    break
                assert ended_at[l] is None or bus.t - ended_at[l] < 80, f"Lane {l}: {what} not acknowledged after its end"
                await FallingEdge(dut.pclk)
            else:
                raise AssertionError(f"Lane {l}: {what} never acknowledged")
            assert len(hit) == 1 and hit[0][0][0] == answer, (l, what, hit)
            if what == "eval":
                v = hit[0][0][1]
                assert v == 0 and ended_at[l] is not None or v == value.get((l, n_eval[l])), (l, v, value, n_eval)
            else:                                                     # not by the late answer to an earlier training
                assert ended_at[l] is not None or (l, n_train[l]) in trained, (l, n_train[l])
            stat["aborted" if ended_at[l] is not None else "answered"] += 1
            open_[l] = None
            count[l] += 1
            bus.got.clear()
            if what == "eval":
                await bus.write((0x006, 0))
            await bus.clocks(own.choice((1, 10, 100)))
            assert not [g for _, g in bus.got if g[0][0] in (0x00A, 0x007)], f"Lane {l}: a second acknowledgment"
            bus.got.clear()

    hold = False                                                      # a change comes: no new request
    busy = [False, False]

    async def quiet() -> None:
        """No request is just being written: the change comes after its write_ack (abort_race has the clocks before)."""
        nonlocal hold
        hold = True
        while any(busy):
            await FallingEdge(dut.pclk)

    def end(lanes) -> None:
        for l in lanes:
            if open_[l] and ended_at[l] is None:
                ended_at[l] = b.bus[l].t

    async def change_power(pd: int) -> None:
        await FallingEdge(dut.pclk)
        dut.power_down_i.value = pd
        end((0, 1))
        for k in range(400):
            await FallingEdge(dut.pclk)
            if int(dut.phy_status_o.value):
                break
        else:
            raise AssertionError(f"no PhyStatus for PowerDown {pd}")
        await Timer(1, unit="ps")
        for l in (0, 1):
            assert open_[l] is None or b.bus[l].got, f"PhyStatus before the acknowledgment on Lane {l}"
        await FallingEdge(dut.pclk)
        assert not int(dut.phy_status_o.value)

    tasks = [cocotb.start_soon(lane(l, rng.getrandbits(32))) for l in range(NL)]
    for _ in range(250):
        await Timer(rng.choice((20, 100, 400, 1500)) + rng.randrange(100), unit="ns")
        for t in tasks:
            if t.done():
                t.result()
        await quiet()
        if rng.random() < 0.5:                                        # RxStandby of one Lane or both
            await FallingEdge(dut.pclk)
            new = b.stby ^ rng.choice((1, 2, 3))
            end([l for l in (0, 1) if (new ^ b.stby) >> l & 1])
            b.standby(new)
            on = [not new >> l & 1 for l in (0, 1)]
            stat["standby"] += 1
        else:
            pd = rng.choice((P1, 3))
            p0 = False
            await change_power(pd)
            stat["P2" if pd == 3 else "P1"] += 1
            if pd == 3:                                               # PCLK stops right after PhyStatus
                for _ in range(rng.choice((0, 1, 5))):
                    await FallingEdge(dut.pclk)
                b.pclk.stop()
                dut.pclk.value = 0
                await Timer(rng.choice((10, 500, 3000)), unit="ns")
                b.pclk = Clock(dut.pclk, 1000, unit="ps")
                b.pclk.start()
            await Timer(rng.choice((10, 300)), unit="ns")
            await change_power(P0)
            p0 = True
        hold = False
    for t in tasks:
        if t.done():
            t.result()
        t.cancel()
    dut._log.info("requests %s, %s", count, stat)
    assert min(count) > 40 and stat["aborted"] > 60 and stat["answered"] > 30 and stat["late"] > 20 and stat["P2"] > 25


@cocotb.test()
async def other_lane(dut):
    b = Bench(dut)
    await b.start(False)
    fw = cocotb.start_soon(_calibrate(b, 2))
    await b.ready()
    await fw
    await b.bus[1].write((0x004, 1))
    await Timer(500, unit="ns")
    assert (await b.csr[1].read("pipe_status"))["train"] == 1
    b.standby(1)                                                      # Lane 0 only
    await Timer(500, unit="ns")
    st = await b.csr[1].read("pipe_status")
    assert st["standby"] == 0
    assert st["train"] == 1, "RxStandby of Lane 0 ends the RxEqTraining of Lane 1"
    await b.csr[1].write("pipe_train", seq=st["train_seq"])          # the answer needs its number (phy_csr.md §3)
    await b.csr[1].write("pipe_cmd", train_done=1)
    await Timer(500, unit="ns")
    assert [g for _, g in b.bus[1].got] == [[(0x007, 1)]]


async def _calibrate(b: Bench, times: int, before=None) -> None:
    """The firmware's part of a calibration, on both Lanes."""
    for _ in range(times):
        for c in b.csr:
            while not (await c.read("pipe_status"))["cal"]:
                await Timer(20, unit="ns")
            await c.write("rx_ctrl", stable=0, det=0, run_ffe=0, run_dfe=0, run_agc=0, pam4=0)
            await c.write("rx_start", vga=5)
            await c.write("pipe_cmd", cal_done=1)


@cocotb.test()
async def no_old_settings(dut):
    b = Bench(dut)
    await b.start(False)
    await _calibrate(b, 1)
    await b.until(lambda: int(dut.phy_status_o.value) == 0, "end of reset")
    await b.power(P0)
    for c in b.csr:                                                   # the receiver works
        await c.write("rx_start", vga=40)
        await c.write("rx_ctrl", stable=1, pam4=1, det=2, run_agc=0)
        await c.write("rx_cmd", load=1)
        await c.settle()
    await Timer(1, unit="us")
    assert int(dut.rx_valid_o.value) == 3 and int(dut.rx_vga_o.value) == 40 << 6 | 40
    await b.rate(5)
    cal = cocotb.start_soon(_calibrate(b, 1))
    bad = {"RxValid": 0, "gain": set()}

    async def watch() -> None:
        while True:
            await FallingEdge(dut.tx_clk)
            bad["RxValid"] += int(dut.rx_valid_o.value) != 0
            bad["gain"].add(int(dut.rx_vga_o.value) & 0x3F)

    await FallingEdge(dut.pclk)
    await Timer(5, unit="ns")
    task = cocotb.start_soon(watch())
    await b.rate_end()
    await cal
    await Timer(1, unit="us")
    task.cancel()
    dut._log.info("after the rate change: RxValid = 1 for %d ns, gain codes seen %s", bad["RxValid"], bad["gain"])
    assert bad["RxValid"] == 0, f"RxValid = 1 for {bad['RxValid']} ns before the receiver was trained at the new rate"
    assert bad["gain"] <= {0, 5}, f"start values of the old rate were loaded: {bad['gain']}"


@cocotb.test()
async def every_lane(dut):
    b = Bench(dut)
    await b.start(False)
    for k, order in enumerate(((0, 1), (1, 0), (0, 1), (1, 0))):
        if k:
            await b.rate((5, 4, 0)[k - 1])
        for l in order:
            while not (await b.csr[l].read("pipe_status"))["cal"]:
                await Timer(20, unit="ns")
        end = "end of reset" if k == 0 else "rate change"
        await b.csr[order[0]].write("pipe_cmd", cal_done=1)
        for _ in range(400):                                          # one Lane is not enough
            await FallingEdge(dut.tx_clk)
            assert int(dut.phy_status_o.value) == (k == 0) and not int(dut.rx_en_o.value), end
        await b.csr[order[1]].write("pipe_cmd", cal_done=1)
        if k == 0:
            await b.until(lambda: int(dut.phy_status_o.value) == 0, end)
        else:
            await b.rate_end()
        assert int(dut.rx_en_o.value) == 3


@cocotb.test()
async def elec_idle(dut):
    b = Bench(dut)
    await b.start(False)
    await _calibrate(b, 1)
    await b.until(lambda: int(dut.phy_status_o.value) == 0, "end of reset")
    await b.power(P0)
    for clocks in (1, 2, 3, 5, 9, 30):                                # length of the gap in PCLKs, on Lane 1
        await FallingEdge(dut.pclk)
        dut.rx_sig_i.value = 1
        high = []
        for k in range(clocks + 6):
            if k == clocks:
                dut.rx_sig_i.value = 3
            await FallingEdge(dut.pclk)
            v = int(dut.rx_elec_idle_o.value)
            assert not v & 1, "the other Lane"
            high.append(v >> 1)
        # 2 clocks of synchronizer, 4 without a signal; falls 3 clocks after the signal is back
        assert high == [int(6 <= k + 1 <= clocks + 2) for k in range(clocks + 6)], (clocks, high)
    await b.power(3)
    b.pclk.stop()
    for v in (0, 1, 2, 3, 0):
        dut.rx_sig_i.value = v
        await Timer(1, unit="ns")
        assert int(dut.rx_elec_idle_o.value) == 3 - v


@pytest.mark.parametrize("case", ["every_lane", "elec_idle", "abort_eval", "abort_train", "abort_race", "random_aborts",
                                  "other_lane", "no_old_settings"])
def test_phy_handshakes(case):
    run_cocotb("phy/rtl/phy.f", "p6_phy", "dv.test.phy.test_phy_handshakes", testcase=case, parameters={"NL": NL},
               build_name="p6_phy_nl2", expect_tests=1)
