"""Power management of the Endpoint core over the link (docs/design/pm_arch.md): the Root Complex as system software.

  aspm      ASPM L1 on: bursts of random reads and writes in both directions with pauses in between; the Link goes to
            L1 in the pauses and comes back for the next TLP of either side. Every read is checked, so nothing is lost
            or done twice. Some requests are refused (PM_Active_State_Nak)
  d3        D3Hot: the Link goes to L1 by itself, memory requests are Unsupported Requests, configuration requests
            wake the Link up, back to D0
  pme       a wake-up event in D3Hot: the Link leaves L1, PM_PME, sent again until software clears PME_Status
  l0p       (32 and 64 GT/s) width changes asked for by software (Target Link Width), the application and the Root Port
            while both sides read and write; Hardware Autonomous Width Disable; L0p Enable; L1 from a smaller width
  turn_off  PME_Turn_Off, PME_TO_Ack, L2; the Root Port wakes the Link up: training and a new enumeration
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, with_timeout

from dv.vip.link.l0p import L0p
from dv.vip.link.pm import ACK, ACTIVE, BLOCK, DspPm
from dv.vip.tl.completer import Memory
from dv.vip.tl.rc import Request
from refmodel import tlp as tlpmod

ST_L0, ST_L1, ST_L2 = 10, 17, 18
PMCSR, LINKCTL = 0x44, 0x60


class PmCase:
    def __init__(self, test, nak_prob: float = 0.3) -> None:
        self.t, self.rc, self.dut = test, test.rc, test.dut
        self.pm = DspPm(test.env.vip.partner, test.fl, test.tl, nak_prob, seed=test.cfg["seed"])
        self.l0p = L0p(test.env.vip.partner, seed=test.cfg["seed"])
        self.aspm = self.d3 = False
        self.pm.aspm_ok = lambda: self.aspm
        self.pm.d3 = lambda: self.d3
        self.pm.to_ack = lambda: any(m == 0x1B for m, _ in self.rc.messages)
        self.l1 = self.app_wakes = 0
        cocotb.start_soon(self._watch())

    async def _watch(self) -> None:
        prev = 0
        while True:
            await RisingEdge(self.dut.pclk)
            st = int(self.dut.ltssm_state.value)
            self.l1 += st == ST_L1 and prev != ST_L1
            prev = st

    def us(self, n: float) -> int:
        """Clocks of n microseconds."""
        return int(n * 1000 / {0: 16, 4: 2, 5: 1}[int(self.dut.rate.value)])

    async def _wait(self, cond, what: str, us: float = 400) -> None:
        for _ in range(int(us * 10)):
            if cond():
                return
            await ClockCycles(self.dut.pclk, max(1, self.us(0.1)))
        raise AssertionError(f"{what}: DUT state {int(self.dut.ltssm_state.value)}, VIP {self.t.env.vip.partner.state}, "
                             f"pm {self.pm.state} {self.pm.stats}")

    def _state(self, dut: int, vip: str) -> bool:
        return int(self.dut.ltssm_state.value) == dut and self.t.env.vip.partner.state == vip

    async def _seq(self, *reqs) -> list[Request]:
        out = []

        def gen():
            for r in reqs:
                out.append((yield r))
        await self.t._run_seq(gen(), 2_000_000)
        return out

    async def set_aspm(self, on: bool) -> None:
        # §5.4.1.3: the upstream component first when enabling, last when disabling
        if on:
            self.aspm = True
        await self._seq(self.rc.cfg_wr(LINKCTL, 2 * on, be=0x1))
        if not on:
            self.aspm = False

    async def run_aspm(self, bursts: int) -> None:
        t, rng = self.t, self.t.rng
        cap = (await self._seq(self.rc.cfg_rd(0x5C)))[0].dw
        assert cap >> 10 & 3 == 2, f"ASPM Support {cap:08x}"
        await self.set_aspm(True)
        l1_0, seen = self.l1, 0
        for k in range(bursts):
            before = self.l1
            who = rng.choice(["rc", "app", "both"])
            if who != "app":
                await t._run_seq(self.rc.random_rw(rng.randint(1, 30), rng), 3_000_000)
            if who != "rc":
                await with_timeout(t.app.dma(rng.randint(1, 20), size=0x1000), 5, "ms")
            # a pause: sometimes too short for L1, sometimes right when it is being entered
            await ClockCycles(self.dut.pclk, self.us(rng.choice([1, 4, 5, 6, 7, 9, 12, 20])))
            seen += self.l1 > before
        # a TLP of either side that shows up during the negotiation: it waits until the Link was in L1
        for k in range(6):
            await self._seq(self.rc.cfg_rd(0x00))                          # wakes the Link up
            await self._wait(lambda: self.pm.state == ACTIVE, "L0 before the race")
            before = self.l1
            await self._wait(lambda: self.pm.state in (BLOCK, ACK), "a request", 100)
            host = 0x7000 + 16 * k
            if k % 3 != 2:
                t.app.write(host, bytes([k + 1] * 16))
            if k % 3 != 1:
                await self._seq(self.rc.cfg_rd(0x00))
            await self._wait(lambda: self._state(ST_L0, "L0") and self.l1 > before, "L1 and back", 100)
            await ClockCycles(self.dut.pclk, self.us(3))
            assert k % 3 == 2 or bytes(self.rc.host.read(host, 16)) == bytes([k + 1] * 16), "the write is lost"
        assert seen >= bursts // 4, f"L1 in {seen} of {bursts} pauses"
        await self._wait(lambda: self._state(ST_L1, "L1"), "L1 at the end")
        self.t.logger.info("ASPM: L1 entered %d times, VIP %s", self.l1 - l1_0, self.pm.stats)
        assert self.pm.stats["wakes"] and self.pm.stats["naks"], self.pm.stats
        await self.set_aspm(False)
        n = self.l1
        await ClockCycles(self.dut.pclk, self.us(30))
        assert self.l1 == n, "L1 with ASPM off"

    async def to_d3(self, on: bool) -> None:
        if on:
            self.d3 = True
        await self._seq(self.rc.cfg_wr(PMCSR, 3 * on, be=0x1))
        if not on:
            self.d3 = False

    async def run_l0p(self) -> None:
        t, rc, dut, l0p = self.t, self.rc, self.dut, self.l0p
        full = t.cfg["lanes"]
        self.l0p_ok = []

        async def done():
            while True:
                await RisingEdge(dut.pclk)
                if int(dut.app_l0p_done.value):
                    self.l0p_ok.append(int(dut.app_l0p_ok.value))
        cocotb.start_soon(done())

        async def app(w: int) -> None:
            n = len(self.l0p_ok)
            dut.app_l0p_wl.value, dut.app_l0p_req.value = w.bit_length() - 1, 1
            await RisingEdge(dut.pclk)
            dut.app_l0p_req.value = 0
            await self._wait(lambda: len(self.l0p_ok) > n, f"answer for x{w}")

        async def at(w: int, what: str) -> None:
            await self._wait(lambda: l0p.state == "IDLE" and l0p.width == w == int(dut.link_width.value), what)

        r = await self._seq(rc.cfg_rd(0x224), rc.cfg_rd(0x228), rc.cfg_rd(0x22C))
        assert r[0].dw >> 3 & 1 and r[1].dw >> 3 & 0xF == 0xF and r[2].dw >> 4 & 1, [hex(x.dw) for x in r]
        # changes from all three sides under traffic
        traffic = cocotb.start_soon(t.app.dma(400, size=0x2000))
        rc.start(rc.random_rw(400, t.rng))
        for who, w in (("sw", 2), ("app", 1), ("vip", 4), ("app", 2), ("vip", 1), ("sw", 4)):
            if who == "sw":                          # Target Link Width (§7.7.9.3): 000b x1 ... 100b x16
                await self._seq_busy(rc.cfg_wr(0x228, 1 << 3 | (w.bit_length() - 1) << 4, be=0x1))
            elif who == "app":
                await app(w)
                assert self.l0p_ok[-1]
            else:
                await self._wait(lambda: l0p.request(w), "request of the Root Port")
            await at(w, f"x{w} asked for by {who}")
            r = await self._seq_busy(rc.cfg_rd(LINKCTL))
            assert r.dw >> 20 & 0x3F == w, f"Negotiated Link Width {r.dw:08x} at x{w}"
            await ClockCycles(dut.pclk, self.us(1.5))
        await with_timeout(traffic, 5, "ms")
        await self._wait(lambda: not rc.busy, "end of the traffic")
        # Hardware Autonomous Width Disable: back to the full width at once, nothing narrower
        await app(1)
        await at(1, "x1")
        l0p.peer_may_shrink = False
        await self._seq(rc.cfg_wr(LINKCTL, 1 << 9, be=0x2))
        await at(full, "full width with Hardware Autonomous Width Disable")
        n = len(self.l0p_ok)
        dut.app_l0p_wl.value, dut.app_l0p_req.value = 0, 1
        await RisingEdge(dut.pclk)
        dut.app_l0p_req.value = 0
        await self._seq(rc.cfg_wr(0x228, 1 << 3, be=0x1))
        await ClockCycles(dut.pclk, self.us(5))
        await at(full, "still the full width")
        assert len(self.l0p_ok) == n
        await self._seq(rc.cfg_wr(LINKCTL, 0, be=0x2))
        l0p.peer_may_shrink = True
        # L0p Enable = 0: refused, and nothing is asked for
        await self._seq(rc.cfg_wr(0x228, 7 << 4, be=0x1))
        n = l0p.stats["naks_rx"]
        await self._wait(lambda: l0p.request(2), "request of the Root Port")
        await self._wait(lambda: l0p.stats["naks_rx"] == n + 1, "Nak with L0p disabled")
        await app(2)
        assert self.l0p_ok[-1] == 0
        await self._seq(rc.cfg_wr(0x228, 1 << 3 | 7 << 4, be=0x1))
        # L1 from x1; the configured width afterwards
        await app(1)
        await at(1, "x1 before L1")
        n = self.l1
        await self.set_aspm(True)
        await self._wait(lambda: self.l1 > n and self._state(ST_L1, "L1"), "L1 from x1")
        await self._seq(rc.cfg_rd(0x00))
        assert int(dut.link_width.value) == full == l0p.width
        # the Root Port asks for x2 just when the Endpoint has begun to enter L1: no answer, L1 comes first (pm_arch §6)
        asked, retries = 0, l0p.stats["retries"]
        for _ in range(6):
            await self._wait(lambda: self._state(ST_L0, "L0") and self.pm.state == ACTIVE and not int(dut.pm_block.value),
                             "L0 before the race")
            n = self.l1
            await self._wait(lambda: l0p.now - l0p.t_done > 1_200, "cool-down")
            while not int(dut.pm_block.value):
                await RisingEdge(dut.pclk)
            asked += l0p.request(2)
            await self._wait(lambda: self.l1 > n and self._state(ST_L1, "L1"), "L1 with an L0p Request on the way")
            await self._seq(rc.cfg_rd(0x00))
            assert int(dut.link_width.value) == full == l0p.width
        assert asked >= 4 and l0p.stats["rx_blocked"] == 0, (asked, retries, l0p.stats)
        await self.set_aspm(False)
        assert not l0p.errors, l0p.errors[:3]
        t.logger.info("L0p: %s", l0p.stats)

    async def _seq_busy(self, r: Request) -> Request:
        """One request while the random traffic runs."""
        self.rc.start(x for x in [r])
        await self._wait(lambda: r.done, "a configuration request")
        return r

    async def run_d3(self) -> None:
        rc, bar = self.rc, self.rc.enum["bars"][0]
        await self.to_d3(True)
        await self._wait(lambda: self._state(ST_L1, "L1"), "L1 in D3Hot")
        assert int(self.dut.pm_d3.value) == 1
        n = self.l1
        r = await self._seq(rc.cfg_rd(PMCSR), Request("mrd", bar["base"], 1), rc.cfg_rd(0x00))
        assert r[0].dw & 3 == 3 and r[1].status == 1 and r[2].status == 0, [(x.status, x.data) for x in r]
        await self._wait(lambda: self.l1 > n, "L1 again after the requests")
        # the application may not send Requests in D3Hot; it waits for D0
        w = self.t.app.read(0x40_0000, 1)
        await ClockCycles(self.dut.pclk, self.us(20))
        assert w["status"] is None and self._state(ST_L1, "L1"), "a Request of the application in D3Hot"
        # an interrupt source waits too, and is served after the return to D0
        self.dut.app_irq.value = 1
        await ClockCycles(self.dut.pclk, self.us(20))
        assert not rc.messages and self._state(ST_L1, "L1"), rc.messages
        await self.to_d3(False)
        await self._wait(lambda: w["status"] == 0 and [m for m, _ in rc.messages] == [0x20], "after the return to D0")
        self.dut.app_irq.value = 0
        await self._wait(lambda: [m for m, _ in rc.messages] == [0x20, 0x24], "INTA deasserted")
        rc.messages.clear()
        n = self.l1
        await ClockCycles(self.dut.pclk, self.us(20))
        assert self.l1 == n and self._state(ST_L0, "L0"), "L1 in D0"

    async def _pme_pulse(self) -> None:
        self.dut.app_pme.value = 1
        await RisingEdge(self.dut.pclk)
        self.dut.app_pme.value = 0

    async def run_pme(self) -> None:
        rc = self.rc
        # PME_En = 0: only the status bit
        await self._pme_pulse()
        r = await self._seq(rc.cfg_rd(PMCSR))
        assert r[0].dw >> 15 & 1 and not rc.messages, (hex(r[0].dw), rc.messages)
        await self._seq(rc.cfg_wr(PMCSR, 1 << 15 | 1 << 8, be=0x2))         # clear it, PME_En = 1
        await self.to_d3(True)
        await self._wait(lambda: self._state(ST_L1, "L1"), "L1 before the wake-up")
        await self._pme_pulse()
        await self._wait(lambda: [m for m, _ in rc.messages] == [0x18], "PM_PME")
        # not served: the Link stays in L0 and the message comes again (100 ms, here 100 us)
        n = self.l1
        await self._wait(lambda: len(rc.messages) == 2, "PM_PME again", 180)
        assert rc.messages[1][0] == 0x18 and self.l1 == n, rc.messages
        r = await self._seq(rc.cfg_rd(PMCSR), rc.cfg_wr(PMCSR, 1 << 15 | 1 << 8, be=0x2))
        assert r[0].dw & 0x8103 == 0x8103, hex(r[0].dw)
        await self._wait(lambda: self.l1 > n and self._state(ST_L1, "L1"), "L1 after PME_Status was cleared")
        rc.messages.clear()
        await ClockCycles(self.dut.pclk, self.us(150))
        assert not rc.messages, rc.messages

    async def run_turn_off(self) -> None:
        """From D3Hot and L1 (§5.2, first example)."""
        rc, vip = self.rc, self.t.env.vip.partner
        rc.tl.send(tlpmod.message(0x19, route=3))
        await self._wait(lambda: self._state(ST_L2, "L2"), "L2 after PME_Turn_Off")
        assert [m for m, _ in rc.messages] == [0x1B], rc.messages
        await self._pme_pulse()                                             # no PM_PME any more, the Link stays down
        await ClockCycles(self.dut.pclk, self.us(20))
        assert self._state(ST_L2, "L2") and len(rc.messages) == 1, rc.messages
        rc.messages.clear()
        vip.l2_leave = True
        await self._wait(lambda: int(self.dut.dl_up.value) == 0 and int(self.dut.link_up.value) == 0, "link down")
        self.d3 = False
        await self.t._wait_dl_active()
        self.t.app.mem = {b: Memory() for b in self.t.app.bar_bits}
        await self.t._run_seq(rc.enumerate_ep(), 400_000)
        r = await self._seq(rc.cfg_rd(PMCSR))
        assert r[0].dw & 0x8103 == 0, hex(r[0].dw)

    async def run(self, bursts: int) -> None:
        if not bursts:
            await self.run_l0p()
            assert not self.pm.errors, self.pm.errors[:5]
            return
        await self.run_aspm(bursts)
        await self.run_d3()
        if int(self.dut.rate.value) == 0:           # its 100 us timer is slow to simulate with a faster PCLK
            await self.run_pme()
        else:
            await self._seq(self.rc.cfg_wr(PMCSR, 1 << 8, be=0x2))
            await self.to_d3(True)
            await self._wait(lambda: self._state(ST_L1, "L1"), "L1 before PME_Turn_Off")
        await self.run_turn_off()
        assert not self.pm.errors, self.pm.errors[:5]
        self.t.logger.info("power management: DUT L1 %d, VIP %s", self.l1, self.pm.stats)
