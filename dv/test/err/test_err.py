"""p6_err with the registers of p6_cfg against the model of Figure 6-2 (refmodel/aer.py).

err_random  bursts of 1 to 8 errors in the same clock or a few clocks apart, with random masks, severities and
            enables; software reads and clears bits between bursts. After every burst: all AER registers, Device
            Status, the header log and the messages
err_race    software clears a status bit in the very clock in which the same error happens again: the bit stays set.
            Also the PCI Status bits (§7.5.1.1.4)
err_sticky  a Hot Reset (rst_n) keeps the sticky registers and clears the others (§7.4); power-on clears all
"""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from dv.cov import func
from refmodel.aer import ANFE, COR_MASK_DEFAULT, FEP_NONE, SEVERITY_DEFAULT, UR, Aer

CMD, DEVCTL, AER = 0x04, 0x58, 0x100
UNC_ST, UNC_MASK, UNC_SEV, COR_ST, COR_MASK, CTL, LOG_LO, LOG_HI = (AER + o for o in
                                                                    (4, 8, 0xC, 0x10, 0x14, 0x18, 0x1C, 0x38))
UNC_BITS = [4, 12, 13, 14, 16, 17, 18, 20]
COR_BITS = [0, 6, 7, 8, 12, 13]                    # 6, 7: mask bits only (Non-Flit Mode errors)
CODE = {0x30: "COR", 0x31: "NONFATAL", 0x33: "FATAL"}
# pulse inputs in the order p6_err takes them after a TLP error: (bit of `pulse`, correctable?, status bit)
PULSES = [(0, False, 4), (1, False, 17), (2, False, 13), (6, False, 14), (3, True, 0), (4, True, 8), (5, True, 12)]


class Tb:
    def __init__(self, dut) -> None:
        self.d = dut
        self.msgs: list[str] = []

    async def start(self) -> None:
        d = self.d
        cocotb.start_soon(Clock(d.clk, 4, unit="ns").start())
        for s in ("req_valid", "req_wr", "req_reg", "req_be", "req_wdata", "pulse", "tlp_valid", "tlp_bit", "tlp_adv",
                  "tlp_dw", "tlp_hdr", "poison_rx", "poison_cpl", "cpl_ur", "cpl_ca"):
            getattr(d, s).value = 0
        d.msg_ready.value = 1
        d.rst_n.value = d.por_n.value = 0
        await ClockCycles(d.clk, 3)
        await FallingEdge(d.clk)
        d.rst_n.value = d.por_n.value = 1
        cocotb.start_soon(self._watch())

    async def _watch(self) -> None:
        d = self.d
        while True:
            await RisingEdge(d.clk)
            if int(d.msg_valid.value) and int(d.msg_ready.value):
                self.msgs.append(CODE[int(d.msg_code.value)])

    async def access(self, off: int, wr: bool, v: int = 0, be: int = 0xF) -> int:
        d = self.d
        await FallingEdge(d.clk)
        d.req_valid.value, d.req_wr.value, d.req_reg.value = 1, int(wr), off >> 2
        d.req_wdata.value, d.req_be.value = v, be
        while True:
            await ReadOnly()
            if int(d.ack.value):
                break
            await RisingEdge(d.clk)
        r = int(d.rdata.value)
        await FallingEdge(d.clk)
        d.req_valid.value = 0
        return r

    async def rd(self, off: int) -> int:
        return await self.access(off, False)

    async def wr(self, off: int, v: int, be: int = 0xF) -> None:
        await self.access(off, True, v, be)

    async def check(self, m: Aer, what: str) -> None:
        assert await self.rd(UNC_ST) == m.unc_status, f"{what}: Uncorrectable Error Status, model {m}"
        assert await self.rd(COR_ST) == m.cor_status, f"{what}: Correctable Error Status, model {m}"
        assert await self.rd(DEVCTL) >> 16 & 0xF == m.dev_status, f"{what}: Device Status, model {m}"
        ctl = await self.rd(CTL)
        assert ctl & 0x1F == m.fep and ctl >> 13 & 0x1F == 14, f"{what}: control {ctl:08x}, model {m}"
        if m.fep_valid:
            assert ctl >> 18 & 1 and ctl >> 19 & 0x1F == len(m.header), f"{what}: control {ctl:08x}, model {m}"
            log = [await self.rd((LOG_LO + 4 * i) if i < 4 else LOG_HI + 4 * (i - 4)) for i in range(len(m.header))]
            assert log == m.header, f"{what}: header log {[hex(x) for x in log]}, model {[hex(x) for x in m.header]}"


def _bits(rng, bits, p=0.5) -> int:
    return sum(1 << b for b in bits if rng.random() < p)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def err_random(dut):
    seed = int(os.environ.get("ERR_SEED", "1"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    t = Tb(dut)
    await t.start()
    m = Aer()
    await t.check(m, "after reset")
    assert await t.rd(UNC_SEV) == SEVERITY_DEFAULT and await t.rd(COR_MASK) == COR_MASK_DEFAULT
    seen = dict(COR=0, NONFATAL=0, FATAL=0, none=0, recorded=0, full=0)
    for n in range(1500):
        if n % 5 == 0:                                  # software changes the settings
            m.unc_mask, m.unc_severity = _bits(rng, UNC_BITS, 0.3), _bits(rng, UNC_BITS)
            m.cor_mask = _bits(rng, COR_BITS, 0.3)
            en = rng.getrandbits(4) if rng.random() < 0.7 else 0xF
            m.cere, m.nere, m.fere, m.urre = (bool(en >> i & 1) for i in range(4))
            m.serr = rng.random() < 0.4
            await t.wr(UNC_MASK, m.unc_mask)
            await t.wr(UNC_SEV, m.unc_severity)
            await t.wr(COR_MASK, m.cor_mask)
            await t.wr(DEVCTL, en, 0x1)
            await t.wr(CMD, int(m.serr) << 8, 0x3)
        # a burst: one TLP error at most, and any of the other errors, in the same clock
        tlp = rng.random() < 0.6
        pulse = _bits(rng, range(7), 0.25)
        if not tlp and not pulse:
            pulse = 1 << rng.randrange(7)
        hdr = [rng.getrandbits(32) for _ in range(14)]
        bit, adv, dw = rng.choice([12, 14, 16, 18, 20]), rng.random() < 0.5, rng.randint(3, 14)
        dut.msg_ready.value = int(rng.random() < 0.7)
        t.msgs.clear()
        await FallingEdge(dut.clk)
        dut.pulse.value, dut.tlp_valid.value = pulse, int(tlp)
        dut.tlp_bit.value, dut.tlp_adv.value, dut.tlp_dw.value = bit, int(adv), dw
        dut.tlp_hdr.value = sum(h << 32 * i for i, h in enumerate(hdr))
        await FallingEdge(dut.clk)
        dut.pulse.value = dut.tlp_valid.value = 0
        dut.tlp_hdr.value = 0                          # the block must keep its own copy
        await ClockCycles(dut.clk, 10)
        dut.msg_ready.value = 1
        await ClockCycles(dut.clk, 8)
        exp = []
        seen["full"] += m.fep_valid
        if tlp:
            exp.append(m.error(bit, adv, hdr[:dw]))
            func.error(bit, exp[-1])
        for p, cor, b in PULSES:
            if pulse >> p & 1:
                exp.append(m.correctable(b) if cor else m.error(b))
                func.error(b, exp[-1], cor)
        exp = [e for e in exp if e]
        # messages of one kind may be merged, at least one of each kind is sent (§6.2.3.2)
        assert set(t.msgs) == set(exp) and len(t.msgs) <= len(exp), f"burst {n}: sent {t.msgs}, model {exp}"
        for e in exp or ["none"]:
            seen[e] += 1
        seen["recorded"] += m.fep_valid
        await t.check(m, f"burst {n}")
        if rng.random() < 0.6:                          # software clears some of the bits
            u, c, s = (rng.getrandbits(32) | rng.choice([0, 0xFFFFFFFF]) for _ in range(3))
            await t.wr(UNC_ST, u)
            await t.wr(COR_ST, c)
            await t.wr(DEVCTL, (s & 0xF) << 16, 0x4)
            m.clear(u, c, s & 0xF)
            await ClockCycles(dut.clk, 2)
            await t.check(m, f"cleared after burst {n}")
    dut._log.info("%s", seen)
    assert min(seen.values()) > 100, seen


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def err_race(dut):
    t = Tb(dut)
    await t.start()
    # an error is recorded; software clears it in the clock in which it happens again: set wins
    await FallingEdge(dut.clk)
    dut.pulse.value = 1
    await FallingEdge(dut.clk)
    dut.pulse.value = 0
    await ClockCycles(dut.clk, 4)
    await FallingEdge(dut.clk)
    dut.pulse.value = 1                                 # pending next clock, status set at the clock edge after it
    await FallingEdge(dut.clk)
    dut.pulse.value = 0
    dut.req_valid.value, dut.req_wr.value, dut.req_reg.value = 1, 1, UNC_ST >> 2
    dut.req_be.value, dut.req_wdata.value = 0xF, 1 << 4
    await ReadOnly()
    assert int(dut.ack.value) and int(dut.dut.pend_q.value) >> 1 & 1, "write and error do not meet"
    await FallingEdge(dut.clk)
    dut.req_valid.value = 0
    await ClockCycles(dut.clk, 2)
    assert await t.rd(UNC_ST) == 1 << 4, "an error in the clock of the clear is lost"
    # Status register: Master Data Parity Error needs Parity Error Response (§7.5.1.1.4)
    await t.wr(CMD, 0xF9000000)
    for name, mask in (("poison_rx", 1 << 31), ("cpl_ur", 1 << 29), ("cpl_ca", 1 << 28), ("poison_cpl", 0)):
        await FallingEdge(dut.clk)
        getattr(dut, name).value = 1
        await FallingEdge(dut.clk)
        getattr(dut, name).value = 0
        assert await t.rd(CMD) & 0xF9000000 == mask, name
        await t.wr(CMD, 0xF9000000)
    await t.wr(CMD, 1 << 6)
    await FallingEdge(dut.clk)
    dut.poison_cpl.value = 1
    await FallingEdge(dut.clk)
    dut.poison_cpl.value = 0
    assert await t.rd(CMD) & 0xF9000000 == 1 << 24
    # Signaled System Error: with a FATAL message and SERR# Enable, not with ERR_COR
    await t.wr(CMD, 0xF9000100)
    await t.wr(DEVCTL, 0x1, 0x1)
    for pulse, sse in ((1 << 4, 0), (1, 1)):
        await FallingEdge(dut.clk)
        dut.pulse.value = pulse
        await FallingEdge(dut.clk)
        dut.pulse.value = 0
        await ClockCycles(dut.clk, 6)
        assert await t.rd(CMD) >> 30 & 1 == sse, t.msgs
    assert t.msgs[-2:] == ["COR", "FATAL"], t.msgs


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def err_sticky(dut):
    t = Tb(dut)
    await t.start()
    await t.wr(UNC_MASK, 1 << 18)
    await t.wr(UNC_SEV, 1 << 20)
    await t.wr(COR_MASK, 1 << 8)
    hdr = [0x11111111 * (i + 1) for i in range(14)]
    await FallingEdge(dut.clk)
    dut.tlp_valid.value, dut.tlp_bit.value, dut.tlp_dw.value = 1, UR, 14
    dut.tlp_hdr.value = sum(h << 32 * i for i, h in enumerate(hdr))
    dut.pulse.value = 1 << 5
    await FallingEdge(dut.clk)
    dut.tlp_valid.value = dut.pulse.value = 0
    await ClockCycles(dut.clk, 5)
    m = Aer(unc_status=1 << UR, unc_mask=1 << 18, unc_severity=1 << 20, cor_status=1 << 12, cor_mask=1 << 8, fep=UR,
            header=hdr, dev_status=0b1101)
    await t.check(m, "before Hot Reset")
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    m.dev_status = 0                                    # Device Status is not sticky
    await t.check(m, "after Hot Reset")
    assert (await t.rd(UNC_MASK), await t.rd(UNC_SEV), await t.rd(COR_MASK)) == (1 << 18, 1 << 20, 1 << 8)
    dut.rst_n.value = dut.por_n.value = 0
    await ClockCycles(dut.clk, 5)
    await FallingEdge(dut.clk)
    dut.rst_n.value = dut.por_n.value = 1
    await t.check(Aer(), "after power-on")
    assert (await t.rd(UNC_MASK), await t.rd(UNC_SEV), await t.rd(COR_MASK)) == (0, SEVERITY_DEFAULT, 1 << ANFE)


def test_err():
    run_cocotb(filelist="dv/test/err/tb.f", toplevel="tb_err", test_module="dv.test.err.test_err", build_name="p6_err",
               expect_tests=3, defines={"P6_CHECKS": 1}, build_args=["--assert"],
               extra_env={"ERR_SEED": os.environ.get("SEED", "1")})
