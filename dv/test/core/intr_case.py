"""Interrupts of the Endpoint core over the link: the VIP Root Complex plays system software (§6.1.4, §2.2.8.1).

INTx first, then MSI (all 16 vectors, then only 4 allocated, masked and unmasked), then MSI-X (Table written with DWORD
and QWORD writes and read back, masks, Function Mask, Pending Bit Array). Random DMA writes run before each interrupt:
the interrupt must arrive after every write that the application sent before it (§6.1.4.7)."""

from __future__ import annotations

import random

from cocotb.triggers import ClockCycles, RisingEdge

from dv.vip.tl.rc import Request
from refmodel import tlp as tlpmod

NV = 16
ASSERT, DEASSERT = 0x20, 0x24


class IntrCase:
    def __init__(self, test) -> None:
        self.t, self.rc, self.app, self.dut = test, test.rc, test.app, test.dut
        self.checks = 0

    async def seq(self, *reqs) -> list[int]:
        """Run requests one after the other; the DWs read."""
        out = []

        def gen():
            for r in reqs:
                x = yield r
                assert x.kind == "mwr" or x.status == 0, x
                out.append(int.from_bytes(x.data, "little") if x.kind in ("cfgrd", "mrd") else 0)
        await self.t._run_seq(gen(), 400_000)
        return out

    async def irq(self, v: int) -> None:
        self.dut.app_irq.value = v
        await ClockCycles(self.dut.pclk, 4)

    async def expect(self, msi: list, intx: list, what: str) -> None:
        await ClockCycles(self.dut.pclk, 700)
        got = [(a, d) for a, d, _ in self.rc.msi]
        assert sorted(got) == sorted(msi), f"{what}: interrupts {got}, expected {msi}"
        assert [c for c, _ in self.rc.messages] == intx, f"{what}: messages {self.rc.messages}, expected {intx}"
        self.rc.msi.clear()
        self.rc.messages.clear()
        self.checks += 1

    async def run(self) -> None:
        rc, dut = self.rc, self.dut
        e = rc.enum
        caps = e["caps"]
        msi, msix = caps[0x05], caps[0x11]
        # ---- INTx: assert, more sources change nothing, Interrupt Disable takes the wire back
        await self.irq(0x0008)
        await self.expect([], [ASSERT], "INTx assert")
        assert (await self.seq(rc.cfg_rd(0x04)))[0] >> 19 & 1, "Interrupt Status"
        await self.irq(0x0018)
        await self.expect([], [], "second source")
        await self.seq(rc.cfg_wr(0x04, 0x6 | 1 << 10, be=0x3))
        await self.expect([], [DEASSERT], "Interrupt Disable")
        await self.seq(rc.cfg_wr(0x04, 0x6, be=0x3))
        await self.expect([], [ASSERT], "enabled again")
        await self.irq(0)
        await self.expect([], [DEASSERT], "INTx deassert")
        # ---- MSI, 16 vectors
        rng = random.Random(self.t.cfg["seed"] + 9)              # software chooses the addresses and the data
        addr, data = rng.getrandbits(54) << 8 | 0xF << 60, rng.getrandbits(12) << 4
        rc.msi_ranges.append((addr, 4))
        ctl = (await self.seq(rc.cfg_rd(msi)))[0] >> 16
        assert ctl >> 1 & 7 == 4 and ctl >> 7 & 3 == 3, f"MSI Message Control {ctl:04x}"
        await self.seq(rc.cfg_wr(msi + 4, addr & 0xFFFFFFFF), rc.cfg_wr(msi + 8, addr >> 32), rc.cfg_wr(msi + 12, data),
                       rc.cfg_wr(msi, 1 << 16 | 4 << 20, be=0xC))
        for k in (0, 7, 15):
            n = 6
            self.app_writes(n)
            before = rc.stats["ep_mwr"]
            await self.app_idle()
            await self.irq(1 << k)
            await self.expect([(addr, data | k)], [], f"MSI vector {k}")
            assert rc.last_msi_after >= before + n, "an MSI passed a write that was sent before it"
            await self.irq(0)
        await self.irq(0xFFFF)
        await self.expect([(addr, data | k) for k in range(16)], [], "all MSI vectors")
        await self.irq(0)
        # masked: pending; dropped when the source goes away; sent after unmasking
        await self.seq(rc.cfg_wr(msi + 16, 0x0022))
        await self.irq(0x0022)
        await self.expect([], [], "masked MSI")
        assert (await self.seq(rc.cfg_rd(msi + 20)))[0] == 0x0022, "MSI Pending Bits"
        await self.irq(0x0002)
        await self.seq(rc.cfg_wr(msi + 16, 0))
        await self.expect([(addr, data | 1)], [], "unmasked MSI")
        await self.irq(0)
        # fewer vectors than sources: 4 allocated
        await self.seq(rc.cfg_wr(msi, 0, be=0xC), rc.cfg_wr(msi, 1 << 16 | 2 << 20, be=0xC))
        await self.irq(1 << 6)
        await self.expect([(addr, data | 2)], [], "MSI with 4 vectors")
        await self.irq(0)
        await self.seq(rc.cfg_wr(msi, 0, be=0xC))
        # ---- MSI-X
        tbl = (await self.seq(rc.cfg_rd(msix), rc.cfg_rd(msix + 4), rc.cfg_rd(msix + 8)))
        assert tbl[0] >> 16 & 0x7FF == NV - 1
        bar = {b["index"]: b["base"] for b in e["bars"]}
        table, pba = bar[tbl[1] & 7] + (tbl[1] & ~7), bar[tbl[2] & 7] + (tbl[2] & ~7)
        lo, hi = 0xF000_0000 | rng.getrandbits(14) << 12, 0xE << 60 | rng.getrandbits(46) << 12      # 32- and 64-bit
        rc.msi_ranges += [(lo, 0x1000), (hi, 0x1000)]
        vec = [((hi if v & 1 else lo) + 16 * v, rng.getrandbits(32)) for v in range(NV)]
        w = lambda a, x, n: Request("mwr", a, n, x.to_bytes(4 * n, "little"), last_be=0xF * (n > 1))  # noqa: E731
        for v, (a, d) in enumerate(vec):
            if v % 3:                                     # QWORD writes, or DWORD writes
                await self.seq(w(table + 16 * v, a, 2), w(table + 16 * v + 8, d, 2))
            else:
                await self.seq(w(table + 16 * v, a & 0xFFFFFFFF, 1), w(table + 16 * v + 4, a >> 32, 1),
                               w(table + 16 * v + 8, d, 1), w(table + 16 * v + 12, 0, 1))
        for v, (a, d) in enumerate(vec):
            q = await self.seq(Request("mrd", table + 16 * v, 2, last_be=0xF), Request("mrd", table + 16 * v + 8, 1))
            assert q == [a, d], f"MSI-X Table entry {v}: {[hex(x) for x in q]}"
        await self.seq(rc.cfg_wr(msix, 1 << 31, be=0x8))
        await self.irq(0x8421)
        await self.expect([vec[v] for v in (0, 5, 10, 15)], [], "MSI-X")
        await self.irq(0)
        await self.seq(w(table + 16 * 3 + 12, 1, 1), rc.cfg_wr(msix, 1 << 31 | 1 << 30, be=0x8))    # vector 3, function
        await self.irq(0x000C)
        await self.expect([], [], "Function Mask")
        assert await self.seq(Request("mrd", pba, 2, last_be=0xF)) == [0x000C], "Pending Bit Array"
        await self.seq(rc.cfg_wr(msix, 1 << 31, be=0x8))
        await self.expect([vec[2]], [], "Function Mask off, vector 3 still masked")
        await self.seq(w(table + 16 * 3 + 12, 0, 1))
        await self.expect([vec[3]], [], "vector 3 unmasked")
        await self.irq(0)
        # an error message and an interrupt in the same clock, or a few clocks apart: both arrive
        await self.seq(rc.cfg_rd(0x58), rc.cfg_wr(0x58, 0x5F, be=0x1))              # error reporting on, MPS kept
        bad = max(b["base"] + b["size"] for b in e["bars"] if not b["is64"])
        for d in range(8):
            rc.tl.send(tlpmod.mem_write(bad, bytes(4)))
            while not int(dut.ev_ur.value):
                await RisingEdge(dut.pclk)
            await ClockCycles(dut.pclk, d)
            self.dut.app_irq.value = 1 << 9
            await self.expect([vec[9]], [0x31], f"interrupt {d} clocks after an error")
            await self.irq(0)
            await self.seq(rc.cfg_wr(0x104, 1 << 20))
        await self.seq(rc.cfg_wr(0x58, 0x50, be=0x1))
        # an access longer than a QWORD is not supported
        r = Request("mrd", table, 4, last_be=0xF)

        def gen():
            yield r
        await self.t._run_seq(gen(), 100_000)
        assert r.status == 1, r
        await self.seq(rc.cfg_wr(msix, 0, be=0x8))

    def app_writes(self, n: int) -> None:
        for i in range(n):
            self.app.write(0x50_0000 + 64 * i, self.app.rng.randbytes(64))

    async def app_idle(self) -> None:
        while self.app.tx_q or int(self.dut.app_tx_valid.value):
            await ClockCycles(self.dut.pclk, 1)
