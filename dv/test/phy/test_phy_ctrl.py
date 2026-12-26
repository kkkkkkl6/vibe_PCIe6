"""PIPE handshakes: the controller's p6_pipe_ctrl with the PHY's p6_phy_ctrl, and a PCLK that really changes.

  both_ends    reset, power states, receiver detection, rate changes in P0 and P1 in random order, with random times of
               the PLL, the calibration and the detection. Checks written here from PIPE 7.1: PhyStatus is 1 in reset and
               then one clock long per command; PclkChangeOk ends with PhyStatus; PCLK changes only between PclkChangeOk
               and PclkChangeAck, with the data path in reset; FS and LF of the new rate come before PhyStatus
  phy_alone    sequences this controller never makes: calibration done in the clock it starts, Rate and PowerDown changed in
               the same clock (Rate goes first, §8.4.1), a new Rate while PclkChangeAck of the last one is still 1;
               aborts (Table 6-5): only the Lane whose RxStandby changes, every Lane for PowerDown, and PhyStatus only
               after the bus has sent the acknowledgment
  bad_commands Rate and PCLK Rate that do not fit, Rate in P0 without RxStandby, PowerDown that does not exist
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from dv.common.runner import run_cocotb
from dv.phy.msgbus_mac import Mac
from dv.vip.pipe.pclk import PCLK_PS, start_pclk

PCLK_CODE = {0: 0, 4: 3, 5: 4}


class PortMap:
    """The names Mac uses, on the pins of the bench."""

    def __init__(self, dut):
        self.clk, self.m2p_i, self.p2m_o, self.err_o = dut.pclk, dut.m2p_i, dut.p2m_o, dut.bus_err_o


@cocotb.test()
async def both_ends(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    for n in ("want_p0_i", "want_rate_i", "cfg_ok_i", "det_req_i", "m2p_i", "cal_done_i", "pll_lock_i", "rxdet_done_i",
              "rxdet_i", "rst_n"):
        getattr(dut, n).value = 0
    dut.tx_idle_i.value = dut.bus_idle_i.value = 1
    start_pclk(dut)
    seen = dict(status=0, cal=0, det=0, rates=0, abort=0)
    present = 0

    async def analog():
        """PLL, calibration and receiver detection, each after a random time."""
        cal = det = None
        lock = rng.randint(5, 40)
        while True:
            await FallingEdge(dut.pclk)
            lock -= lock > 0
            dut.pll_lock_i.value = int(lock == 0)
            if int(dut.cal_go_o.value):
                cal, seen["cal"] = rng.randint(0, 30), seen["cal"] + 1
            dut.cal_done_i.value = int(cal == 0)
            cal = None if cal in (None, 0) else cal - 1
            if int(dut.rxdet_go_o.value):
                det, seen["det"] = rng.randint(0, 20), seen["det"] + 1
            dut.rxdet_done_i.value = int(det == 0)
            dut.rxdet_i.value = present if det == 0 else rng.getrandbits(4)
            det = None if det in (None, 0) else det - 1

    async def check():
        """Every PCLK: the rules of the PIPE signals."""
        ready = False
        last = dict(st=1, ok=0, ack=0, rate=0, t=0, period=PCLK_PS[0], cur=0)
        while True:
            await FallingEdge(dut.pclk)
            st, ok, ack = int(dut.phy_status.value), int(dut.pclk_change_ok.value), int(dut.pclk_change_ack.value)
            now = get_sim_time("ps")
            period, last["t"] = now - last["t"], now
            if not int(dut.pipe_reset_n.value):
                assert st == 1
                last["period"] = period
                continue
            if ready:
                assert not (st and last["st"]), "PhyStatus longer than one clock"
                seen["status"] += st
            ready |= st == 0
            if last["ok"] and not ok:
                assert last["st"] and not st, "PclkChangeOk does not end with PhyStatus"
            cur = int(dut.pclk_cur.value)
            if cur != last["cur"]:                          # the clock generator has moved PCLK since the last clock
                assert last["ok"] and not last["ack"], "PCLK moved before PclkChangeOk or after PclkChangeAck"
                last["cur"] = cur
            if period != last["period"]:
                assert last["ok"] and ok and not int(dut.dp_rst_n_o.value), "PCLK moved while the data path runs"
                last["period"] = period
            if int(dut.rate_o.value) != last["rate"]:
                last["rate"], seen["rates"] = int(dut.rate_o.value), seen["rates"] + 1
                assert ok and ack and period == PCLK_PS[PCLK_CODE[last["rate"]]]
            if int(dut.p0_o.value):
                assert int(dut.dp_rst_n_o.value) == 1 and int(dut.power_down.value) == 0
            seen["abort"] += int(dut.abort_o.value)
            assert int(dut.err_o.value) == 0 and int(dut.bus_err_o.value) == 0
            last.update(st=st, ok=ok, ack=ack)

    cocotb.start_soon(analog())
    cocotb.start_soon(check())
    for _ in range(3):
        await FallingEdge(dut.pclk)
    dut.rst_n.value = 1
    mac = Mac(PortMap(dut), rng)
    cocotb.start_soon(mac.run())

    async def until(cond, limit: int = 2000) -> None:
        for _ in range(limit):
            if cond():
                return
            await FallingEdge(dut.pclk)
        raise AssertionError("the handshake does not end")

    await until(lambda: int(dut.ready_o.value))
    assert seen["cal"] == 1
    want_status = 0
    p0, rate = 0, 0
    for _ in range(150):
        op = rng.choice(("power", "rate", "detect", "both"))
        if op in ("power", "both"):
            p0 ^= 1
            dut.want_p0_i.value = p0
            want_status += 1
        if op in ("rate", "both"):
            rate = rng.choice([r for r in PCLK_CODE if r != rate])
            dut.want_rate_i.value = rate
            want_status += 1
            await until(lambda: int(dut.cfg_req_o.value))
            groups = [g for _, g in mac.got]
            assert groups == {0: [], 4: [[(0x00C, 24), (0x00D, 8)]], 5: [[(0x408, 24), (0x409, 8)]]}[rate]
            mac.got.clear()
            for _ in range(rng.randint(0, 20)):
                await FallingEdge(dut.pclk)
            dut.cfg_ok_i.value = 1
            await until(lambda: not int(dut.cfg_req_o.value))
            dut.cfg_ok_i.value = 0
        if op == "detect" and not p0:
            present = rng.getrandbits(4)
            dut.det_req_i.value = 1
            await FallingEdge(dut.pclk)
            dut.det_req_i.value = 0
            await until(lambda: int(dut.det_done_o.value))
            assert int(dut.det_mask_o.value) == present
            want_status += 1
        await FallingEdge(dut.pclk)
        await until(lambda: int(dut.rate_ok_o.value) and int(dut.pwr_ok_o.value))
        for _ in range(4):
            await FallingEdge(dut.pclk)
        assert int(dut.rate_o.value) == rate and int(dut.p0_o.value) == p0 and seen["status"] == want_status
        assert int(dut.dp_rst_n_o.value) == 1
    dut._log.info("%s", seen)
    assert seen["rates"] > 40 and seen["det"] > 5 and seen["cal"] == seen["rates"] + 1 and seen["abort"] > 40


def test_phy_ctrl_with_mac():
    run_cocotb("dv/phy/tb_phy_ctrl.f", "tb_phy_ctrl", "dv.test.phy.test_phy_ctrl", testcase="both_ends",
               build_args=["--assert"], expect_tests=1)


@cocotb.test()
async def bad_commands(dut):
    for n in ("tx_detect_rx_i", "pclk_change_ack_i", "bus_busy_i", "rxdet_done_i", "rxdet_i", "rst_n", "rate_i",
              "pclk_rate_i", "rx_standby_i"):
        getattr(dut, n).value = 0
    dut.power_down_i.value = 2
    dut.pll_lock_i.value = dut.cal_done_i.value = 1
    Clock(dut.clk, 1000, unit="ps").start()

    async def restart() -> None:
        dut.rst_n.value = 0
        dut.rate_i.value = dut.pclk_rate_i.value = dut.tx_detect_rx_i.value = 0
        dut.power_down_i.value = 2
        for _ in range(3):
            await FallingEdge(dut.clk)
        assert int(dut.phy_status_o.value) == 1 and int(dut.dp_rst_n_o.value) == 0
        dut.rst_n.value = 1
        for _ in range(8):
            await FallingEdge(dut.clk)
        assert int(dut.phy_status_o.value) == 0

    async def errors(clocks: int = 20) -> int:
        n = 0
        for _ in range(clocks):
            await FallingEdge(dut.clk)
            n += int(dut.err_o.value)
        return n

    for rate, pclk, bad in ((4, 3, 0), (5, 4, 0), (4, 4, 1), (5, 0, 1), (1, 0, 1), (0, 3, 0)):
        await restart()
        dut.rate_i.value, dut.pclk_rate_i.value = rate, pclk
        assert await errors() == bad, (rate, pclk)
    for pd, bad in ((0, 0), (3, 0), (1, 1), (4, 1)):
        await restart()
        dut.power_down_i.value = pd
        assert await errors() == bad, pd
    for stby, bad in ((0xF, 0), (0xE, 1), (0, 1)):                 # Rate in P0: every receiver must be in standby
        await restart()
        dut.power_down_i.value = 0
        assert await errors() == 0
        dut.rx_standby_i.value = stby
        dut.rate_i.value, dut.pclk_rate_i.value = 5, 4
        assert await errors() == bad, stby
        dut.rx_standby_i.value = 0
    await restart()
    dut.power_down_i.value = 0
    await errors()
    dut.tx_detect_rx_i.value = 1                                   # detection exists only in P1
    assert await errors() == 1 and int(dut.phy_status_o.value) == 0


@cocotb.test()
async def phy_alone(dut):
    for n in ("tx_detect_rx_i", "pclk_change_ack_i", "bus_busy_i", "rxdet_done_i", "rxdet_i", "rst_n", "rate_i",
              "pclk_rate_i", "cal_done_i"):
        getattr(dut, n).value = 0
    dut.power_down_i.value = 2
    dut.rx_standby_i.value = 0xF
    dut.pll_lock_i.value = 1
    Clock(dut.clk, 1000, unit="ps").start()

    async def step(n: int = 1) -> None:
        """Clocks with a calibration that is done in the clock it starts."""
        for _ in range(n):
            await FallingEdge(dut.clk)
            dut.cal_done_i.value = int(dut.cal_go_o.value)

    async def until(name: str, value: int = 1, limit: int = 40) -> None:
        for _ in range(limit):
            if int(getattr(dut, name).value) == value:
                return
            await step()
        raise AssertionError(f"{name} does not become {value}")

    await step(3)
    dut.rst_n.value = 1
    await until("phy_status_o", 0)
    # Rate and PowerDown in the same clock: the rate change first, then the power state, one PhyStatus each
    dut.rate_i.value, dut.pclk_rate_i.value, dut.power_down_i.value = 5, 4, 0
    await until("pclk_change_ok_o")
    dut.pclk_change_ack_i.value = 1
    await until("phy_status_o")
    assert int(dut.rate_o.value) == 5 and int(dut.p0_o.value) == 0
    # the MAC is slow to drop PclkChangeAck and already asks for the next Rate: this old Ack must not count for it
    dut.rate_i.value, dut.pclk_rate_i.value = 4, 3
    await step()
    for _ in range(40):
        assert int(dut.pclk_change_ok_o.value) == 0 and int(dut.rate_o.value) == 5
        await step()
    dut.pclk_change_ack_i.value = 0
    await until("pclk_change_ok_o")
    await step(10)
    assert int(dut.rate_o.value) == 5                              # waits for the new PclkChangeAck
    dut.pclk_change_ack_i.value = 1
    await until("phy_status_o")
    assert int(dut.rate_o.value) == 4
    dut.pclk_change_ack_i.value = 0
    await step()
    await until("phy_status_o")                                    # now the power state
    await until("p0_o")
    for stby in (0xE, 0x6, 0x7, 0x0, 0xF):
        old = int(dut.rx_standby_i.value)
        dut.rx_standby_i.value = stby
        await step()
        assert int(dut.abort_o.value) == old ^ stby
        await step()
        assert int(dut.abort_o.value) == 0
    for pd, busy in ((3, 30), (0, 0), (2, 12)):
        dut.power_down_i.value = pd
        dut.bus_busy_i.value = int(busy > 0)
        await step()
        assert int(dut.abort_o.value) == 0xF
        for _ in range(busy):
            await step()
            assert int(dut.abort_o.value) == int(dut.phy_status_o.value) == 0
        dut.bus_busy_i.value = 0
        await until("phy_status_o")
        await step()
        assert int(dut.phy_status_o.value) == 0


def test_phy_ctrl_alone():
    run_cocotb("phy/rtl/phy_ctrl.f", "p6_phy_ctrl", "dv.test.phy.test_phy_ctrl", testcase="phy_alone", expect_tests=1)


def test_phy_ctrl_bad_commands():
    run_cocotb("phy/rtl/phy_ctrl.f", "p6_phy_ctrl", "dv.test.phy.test_phy_ctrl", testcase="bad_commands", expect_tests=1)
