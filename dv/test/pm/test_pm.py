"""p6_pm against the negotiation rules of §5.2, §5.3.2.1, §5.3.3 and §5.4.1.3.1.

The test plays the flit layer (a TX Retry Buffer that empties after some time), the LTSSM and the Downstream Port, at
random speeds, and checks every clock:
  * no Payload Flit is taken from the first request DLLP until the Link has left L1 or the request was refused
  * a request goes out only with the retry buffer empty and credits for the largest TLP
  * the request matches the reason (ASPM enabled, D3Hot, after PME_TO_Ack); L1 / L2 only after PM_Request_Ack
  * after PM_Active_State_Nak no ASPM request for 10 us in L0; time in Recovery does not count
  * a negotiation cut by Recovery starts again with the request, also if a TLP waits
  * no negotiation begins while an L0p width change is in progress (busy_i), not even for a clock: it would make p6_l0p
    drop the DLLPs of the other Port
  * an UpdateFC gets through during a long negotiation; a waiting TLP wakes L1 up, L2 is not left
  * PM_PME: only with PME_En, once, again after the service timeout, not after PME_Turn_Off
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb

REQ = {0x23: "ASPM", 0x20: "PM", 0x21: "L23"}
ACK = 0x24
US = {0: 63, 4: 500, 5: 1000}


class Tb:
    def __init__(self, dut, rng) -> None:
        self.d, self.rng = dut, rng
        self.rate = int(os.environ["PM_RATE"])
        self.us = US[self.rate]
        self.state = "L0"              # L0, RCV, LOW
        self.unacked = 0
        self.tlps = 0                  # TLPs waiting in front of the flit layer
        self.sent = 0
        self.msgs: list[str] = []
        self.reqs: list[tuple[int, str]] = []
        self.busy = False              # a request was sent, not refused, L1 / L2 not left yet
        self.acked = False
        self.answer = "ack"            # ack, nak, slow (after 40 requests)
        self.credits = 1
        self.lows: list[int] = []
        self.k = self.l0_us = 0
        self.upd = self.run = 0        # flits in a row without / with a request
        self.nak_l0: int | None = None
        self.cut = 0                   # leave L0 this many times during a negotiation
        self.low_exit = False
        self.waited = False
        self.fast = False
        self.l0p = self.l0p_left = self.l0p_n = 0       # an L0p width change is in progress
        self.blocked = 0

    async def start(self) -> None:
        d = self.d
        cocotb.start_soon(Clock(d.clk, 2, unit="ns").start())
        for s in ("in_l0_i", "in_low_i", "normal_i", "tl_pend_i", "retry_empty_i", "credits_ok_i", "rx_dllp_valid_i",
                  "rx_dllp_i", "dllp_take_i", "busy_i", "aspm_l1_i", "d3_i", "pme_en_i", "pme_sts_i", "nak_i", "turn_off_i",
                  "msg_ready_i"):
            getattr(d, s).value = 0
        d.rate_i.value = self.rate
        d.rst_n.value = 0
        await ClockCycles(d.clk, 3)
        await FallingEdge(d.clk)
        d.rst_n.value = 1
        cocotb.start_soon(self._run())

    async def _run(self) -> None:
        """One flit every 8 clocks; everything is driven at the falling edge from what the DUT shows then."""
        d, rng = self.d, self.rng
        ack_at = low_at = rcv_end = nak_at = None
        while True:
            await FallingEdge(d.clk)
            self.k += 1
            low = int(d.low_o.value)
            d.rx_dllp_valid_i.value = d.nak_i.value = d.dllp_take_i.value = 0
            in_l0 = self.state == "L0"
            self.l0_us += in_l0
            # --- L0p: starts only when no negotiation is on the way (p6_l0p, hold_i), ends with L0
            blk = int(d.block_o.value)
            assert not (blk and not self.blocked and self.l0p), "a negotiation begins during an L0p width change"
            self.blocked = blk
            self.l0p_left -= self.l0p_left > 0
            if self.l0p and (not in_l0 or not self.l0p_left):
                self.l0p = 0
            elif not self.l0p and in_l0 and not blk and not self.fast and rng.random() < 0.04 / self.us:
                self.l0p, self.l0p_left = 1, rng.randint(50, 12 * self.us)
                self.l0p_n += 1
            d.busy_i.value = self.l0p
            if not in_l0:
                self.run = 0
            # --- LTSSM
            if in_l0 and low:
                assert self.acked, "L1 or L2 without PM_Request_Ack"
                if self.cut and rng.random() < 0.3:
                    self.cut -= 1
                    self.state, rcv_end = "RCV", self.k + rng.randint(50, 400)
                    self.acked = False
                elif low_at is None:
                    low_at = self.k + rng.randint(3, 60)
                elif self.k >= low_at:
                    self.lows.append(low)
                    self.state, low_at = "LOW", None
            elif in_l0 and self.busy and self.cut and rng.random() < 0.05:
                self.cut -= 1
                self.state, rcv_end, ack_at = "RCV", self.k + rng.randint(50, 400), None
                self.acked = False
            elif self.state == "LOW" and (int(d.wake_o.value) or self.low_exit):
                assert not int(d.wake_o.value) or self.lows[-1] == 1, "L2 left by the Endpoint"
                self.low_exit = False
                self.state, rcv_end = "RCV", self.k + rng.randint(50, 200)
                self.busy = self.acked = False
            elif self.state == "RCV" and self.k >= rcv_end:
                self.state = "L0"
            # --- flit layer
            if in_l0 and self.state == "L0" and self.k % 8 == 0 and not low:
                d.dllp_take_i.value = 1
                if int(d.dllp_ov_o.value):
                    v = int(d.dllp_o.value)
                    assert v & 0xFFFFFF == 0
                    name = REQ[v >> 24]
                    assert self.unacked == 0 and self.credits, "request with an unacknowledged flit or without credits"
                    assert int(d.block_o.value)
                    if name == "ASPM":
                        assert int(d.aspm_l1_i.value), "ASPM request while disabled"
                        if self.nak_l0 is not None:
                            assert self.l0_us - self.nak_l0 >= 10 * self.us, "ASPM request less than 10 us after a Nak"
                            self.nak_l0 = None
                    if not self.busy or not self.reqs or self.reqs[-1][1] != name:
                        ack_at = self.k + rng.randint(1, 40)
                    self.busy = True
                    self.run += 1
                    assert self.run <= 3, "no UpdateFC for four flits of a negotiation"
                    self.reqs.append((self.k, name))
                    self.upd = 0
                    if ack_at is None:
                        ack_at = self.k + rng.randint(1, 40)
                    if self.answer == "slow" and len(self.reqs) % 40 == 0:
                        self.answer = "ack"
                elif self.busy:
                    self.run = 0
                    self.upd += 1
                    assert self.upd < 2, "the request is not repeated"
                if not self.busy:
                    self.run = 0
                if self.tlps and not int(d.block_o.value):
                    assert not self.busy, "Payload Flit during a negotiation"
                    self.tlps -= 1
                    self.unacked += 1
                    self.sent += 1
            if self.unacked and in_l0 and rng.random() < 0.05:
                self.unacked -= 1
            # --- Downstream Port
            if ack_at is not None and self.k >= ack_at and in_l0 and self.state == "L0":
                if self.answer == "slow":
                    ack_at = self.k + 8
                elif self.answer == "nak" and self.reqs[-1][1] == "ASPM":
                    nak_at = self.k
                    if rng.random() < 0.5:              # a Recovery longer than the 10 us, maybe before the Nak is seen
                        self.state, rcv_end = "RCV", self.k + 12 * self.us
                        nak_at += rng.choice([0, 1, 2, 20])
                else:
                    d.rx_dllp_valid_i.value, d.rx_dllp_i.value = 1, ACK
                    self.acked = True
                if self.answer != "slow":
                    ack_at = None
            elif rng.random() < 0.1:
                d.rx_dllp_valid_i.value = 1
                d.rx_dllp_i.value = rng.choice([0x88, 0x98, 0x00, 0x20, 0x23])       # not an answer
            if not self.fast and rng.random() < 0.0004 and self.tlps < 4:
                self.tlps += 1
            if nak_at is not None and self.k >= nak_at:
                d.nak_i.value, nak_at = 1, None
                self.busy, self.nak_l0 = False, self.l0_us
            d.in_l0_i.value = self.state == "L0"
            d.in_low_i.value = self.state == "LOW"
            d.normal_i.value = self.state == "L0"
            d.tl_pend_i.value = self.tlps > 0
            d.retry_empty_i.value = self.unacked == 0
            d.credits_ok_i.value = self.credits
            # --- messages
            # valid seen now and ready driven now: taken at the next rising edge
            take = int(d.msg_valid_o.value) and rng.random() < 0.3
            d.msg_ready_i.value = int(take)
            if take:
                self.msgs.append("ack" if int(d.msg_ack_o.value) else "pme")
                self.tlps += 1

    async def until(self, cond, us: float, what: str) -> None:
        for _ in range(int(us * self.us)):
            await RisingEdge(self.d.clk)
            if cond():
                return
        raise AssertionError(f"{what}: state {self.state}, requests {self.reqs[-3:]}, lows {self.lows}, tlps {self.tlps}")


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def pm_aspm(dut):
    t = Tb(dut, random.Random(int(os.environ["PM_SEED"])))
    await t.start()
    await ClockCycles(dut.clk, 20 * t.us)
    assert not t.reqs, "a request with ASPM off and in D0"
    dut.aspm_l1_i.value = 1
    for k in range(int(os.environ["PM_ROUNDS"])):
        t.cut = t.rng.choice([0, 0, 1, 2])
        t.answer = t.rng.choice(["ack", "slow", "nak"])
        n, r = len(t.lows), len(t.reqs)
        if t.answer == "nak":
            await t.until(lambda: t.nak_l0 is not None, 200, "an ASPM request to refuse")
            await ClockCycles(dut.clk, t.rng.randint(1, 5 * t.us))
            assert int(dut.block_o.value) == 0
            t.answer = "ack"
        await t.until(lambda: len(t.lows) > n and t.state == "LOW", 300, "L1")
        assert t.lows[-1] == 1 and len(t.reqs) > r
        if t.rng.random() < 0.5:
            t.low_exit = True                       # the partner leaves L1
        else:
            t.tlps += 1
        s = t.sent + t.tlps
        await t.until(lambda: t.sent >= s, 60, "the TLPs after L1")
    assert t.l0p_n >= 2, t.l0p_n
    # no credits for the largest TLP: no request
    await t.until(lambda: t.state == "L0" and not t.busy, 300, "L0") if t.state != "LOW" else None
    t.low_exit = t.state == "LOW"
    t.credits = 0
    t.fast = True
    await ClockCycles(dut.clk, 2 * t.us)
    r = len(t.reqs)
    await ClockCycles(dut.clk, 20 * t.us)
    assert len(t.reqs) == r, "a request without credits"
    t.credits = 1
    await t.until(lambda: len(t.reqs) > r, 20, "the request once the credits are there")
    # ASPM off
    await t.until(lambda: t.state == "LOW", 60, "L1")
    dut.aspm_l1_i.value = 0
    t.low_exit = True
    n = len(t.lows)
    await ClockCycles(dut.clk, 30 * t.us)
    assert len(t.lows) == n and t.state == "L0", "L1 with ASPM off"


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def pm_d3_pme(dut):
    t = Tb(dut, random.Random(int(os.environ["PM_SEED"]) + 1))
    await t.start()
    d = dut
    t.fast = True
    d.d3_i.value = 1
    await t.until(lambda: t.state == "LOW", 20, "L1 in D3Hot")
    assert t.reqs[-1][1] == "PM"
    # nothing happens in L1 until a TLP comes
    await ClockCycles(d.clk, 5 * t.us)
    assert t.state == "LOW" and not int(d.wake_o.value)
    # negotiation cut by Recovery with a TLP waiting: the request comes again first (§5.2)
    t.low_exit, t.cut = True, 3
    for _ in range(20):                             # L1 may be reached without an interruption: out again
        await t.until(lambda: t.cut == 0 or t.state == "LOW", 100, "an interruption")
        if t.cut == 0:
            break
        t.low_exit = True
    assert t.cut == 0
    s = t.sent
    t.tlps += 1
    await t.until(lambda: t.state == "LOW", 60, "L1 after the interruptions")
    assert t.sent == s, "a TLP went out before the negotiation was finished"
    await t.until(lambda: t.sent > s, 60, "the TLP")
    # PME: status without enable, then enabled; the Link stays in L0 until the status is cleared
    await t.until(lambda: t.state == "LOW", 60, "L1")
    d.pme_sts_i.value = 1
    await ClockCycles(d.clk, 3 * t.us)
    assert t.state == "LOW" and not t.msgs
    d.pme_en_i.value = 1
    await t.until(lambda: t.msgs == ["pme"], 20, "PM_PME")
    await ClockCycles(d.clk, 90 * t.us)
    assert t.msgs == ["pme"] and t.state == "L0", (t.msgs, t.state)
    await t.until(lambda: t.msgs == ["pme"] * 2, 60, "PM_PME again after the service timeout")
    d.pme_sts_i.value = 0
    await t.until(lambda: t.state == "LOW", 20, "L1 after the PME was served")
    # PME_Turn_Off: PME_TO_Ack, no PM_PME, L2 and no way out from here
    t.low_exit = True
    await t.until(lambda: t.state == "L0", 20, "L0")
    await FallingEdge(d.clk)
    d.turn_off_i.value = 1
    await FallingEdge(d.clk)
    d.turn_off_i.value = 0
    d.pme_sts_i.value = 1
    await t.until(lambda: t.state == "LOW" and t.lows[-1] == 2, 60, "L2")
    assert t.msgs == ["pme", "pme", "ack"] and t.reqs[-1][1] == "L23", (t.msgs, t.reqs[-1])
    t.tlps += 1
    await ClockCycles(d.clk, 10 * t.us)
    assert t.state == "LOW" and not int(d.wake_o.value), "L2 left"


@pytest.mark.parametrize("rate", [0, 4, 5])
def test_pm(rate):
    run_cocotb(filelist="rtl/ctrl/pm/pm.f", toplevel="p6_pm", test_module="dv.test.pm.test_pm", build_name=f"p6_pm_{rate}",
               parameters={"FAST_SIM": 1}, expect_tests=2,
               extra_env={"PM_RATE": str(rate), "PM_SEED": os.environ.get("SEED", "1"),
                          "PM_ROUNDS": "60" if rate == 0 else "15"})
