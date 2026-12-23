"""p6_intr against a model written from §6.1.4, §7.7.1, §7.7.2 and §2.2.8.1.

intr_random    random interrupt levels, masks (per vector and Function Mask), Bus Master Enable, vectors allocated,
               Interrupt Disable, and changes between INTx, MSI and MSI-X. After every step: the messages sent (address,
               data, or Assert / Deassert_INTA) and the Pending bits
intr_busy      the transmitter is busy: a short pulse on an unmasked vector is still reported; a vector masked while its
               message waits sends nothing and becomes pending, and is dropped when its source goes away
intr_table     MSI-X Table: reset values, DWORD, QWORD and byte writes, Pending Bit Array, addresses with nothing behind
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from dv.cov import func
from dv.test.core.app_agent import K_MSG, K_MWR, hdr_unpack

# intr_regs_t, most significant field first
REGS = [("intx_dis", 1), ("bme", 1), ("msi_en", 1), ("msi_mme", 3), ("msi_addr", 64), ("msi_data", 16),
        ("msi_mask", 32), ("msix_en", 1), ("msix_fmask", 1)]


class Tb:
    def __init__(self, dut) -> None:
        self.d, self.nv = dut, int(os.environ["INTR_NV"])
        self.r = dict.fromkeys((n for n, _ in REGS), 0)
        self.sent: list = []

    async def start(self) -> None:
        d = self.d
        cocotb.start_soon(Clock(d.clk, 4, unit="ns").start())
        for s in ("irq_i", "regs_i", "reg_valid_i", "reg_wr_i", "reg_addr_i", "reg_dw_i", "reg_be_i", "reg_wdata_i",
                  "core_irq_i"):
            getattr(d, s).value = 0
        d.tx_ready_i.value = 1
        d.rst_n.value = 0
        await ClockCycles(d.clk, 3)
        await FallingEdge(d.clk)
        d.rst_n.value = 1
        cocotb.start_soon(self._watch())

    async def _watch(self) -> None:
        d = self.d
        while True:
            await RisingEdge(d.clk)
            if int(d.tx_valid_o.value) and int(d.tx_ready_i.value):
                h = hdr_unpack(int(d.tx_hdr_o.value))
                if h["kind"] == K_MWR:
                    assert h["len"] == 1 and h["first_be"] == 0xF and h["last_be"] == 0 and h["tc"] == h["attr"] == 0, h
                    self.sent.append((h["addr"], int(d.tx_data_o.value)))
                else:
                    assert h["kind"] == K_MSG and h["tlp_type"] == 0x34 and h["addr"] == 0, h
                    self.sent.append({0x20: "assert", 0x24: "deassert"}[h["tag"]])

    def regs(self, **kw) -> None:
        self.r.update(kw)
        v = 0
        for n, w in REGS:
            v = v << w | self.r[n]
        self.d.regs_i.value = v

    async def access(self, addr: int, wr: bool, data: int = 0, ndw: int = 1, be: int = 0xFF) -> int:
        d = self.d
        await FallingEdge(d.clk)
        d.reg_valid_i.value, d.reg_wr_i.value, d.reg_addr_i.value = 1, int(wr), addr
        d.reg_dw_i.value, d.reg_be_i.value, d.reg_wdata_i.value = (1 << ndw) - 1, be, data
        await ReadOnly()
        v = int(d.reg_rdata_o.value)
        await FallingEdge(d.clk)
        d.reg_valid_i.value = 0
        return v & ((1 << 32 * ndw) - 1)

    async def settle(self) -> None:
        await ClockCycles(self.d.clk, self.nv + 6)
        await FallingEdge(self.d.clk)


@cocotb.test(timeout_time=50, timeout_unit="ms")
async def intr_random(dut):
    seed = int(os.environ.get("INTR_SEED", "1"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    t = Tb(dut)
    await t.start()
    nv = t.nv
    table = [dict(addr=0, data=0, mask=1) for _ in range(nv)]
    msi = dict(addr=0, data=0, mme=0, mask=0)
    mode, irq, wire, pend = "off", 0, False, set()
    fmask, bme, dis = 0, 1, 0
    t.regs(bme=1)
    seen = dict.fromkeys(("msi", "msix", "assert", "deassert", "masked", "dropped", "bme_wait"), 0)

    def masked(v: int) -> bool:
        return bool(fmask or table[v]["mask"]) if mode == "msix" else bool(msi["mask"] >> v & 1)

    def vec(s: int) -> int:
        return s if mode == "msix" else s % (1 << msi["mme"])

    def message(v: int):
        if mode == "msix":
            return table[v]["addr"], table[v]["data"]
        n = 1 << msi["mme"]
        return msi["addr"], (msi["data"] & ~(n - 1)) | v

    for step in range(2500):
        exp: list = []
        rise = 0
        op = rng.choice(["irq", "irq", "irq", "irq", "mask", "mask", "fmask", "bme", "dis", "mode"])
        t.sent.clear()
        if op == "irq":
            new = irq ^ (rng.getrandbits(nv) & rng.getrandbits(nv)) if rng.random() < 0.8 else 0
            rise, irq = new & ~irq, new
            dut.irq_i.value = irq
        elif op == "mask" and mode == "msix":
            v = rng.randrange(nv)
            table[v]["mask"] ^= 1
            await t.access(16 * v + 12, True, table[v]["mask"])
        elif op == "mask" and mode == "msi":
            msi["mask"] ^= 1 << rng.randrange(nv)
            t.regs(msi_mask=msi["mask"])
        elif op == "fmask":
            fmask ^= 1
            t.regs(msix_fmask=fmask)
        elif op == "bme":
            bme = int(rng.random() < 0.7)
            t.regs(bme=bme)
        elif op == "dis":
            dis ^= 1
            t.regs(intx_dis=dis)
        elif op == "mode":
            if mode != "off":                           # software switches off first
                mode = "off"
                pend.clear()
                t.regs(msi_en=0, msix_en=0)
            else:
                mode = rng.choice(["msi", "msix"])
                if mode == "msi":
                    msi = dict(addr=rng.choice([rng.getrandbits(32), rng.getrandbits(64)]) & ~3, mask=msi["mask"],
                               data=rng.getrandbits(16), mme=rng.randint(0, nv.bit_length() - 1))
                    t.regs(msi_addr=msi["addr"], msi_data=msi["data"], msi_mme=msi["mme"], msi_mask=msi["mask"])
                else:
                    for v in range(nv):
                        e = table[v]
                        e.update(addr=rng.choice([rng.getrandbits(32), rng.getrandbits(64)]) & ~3,
                                 data=rng.getrandbits(32))
                        await t.access(16 * v, True, e["addr"], 2)
                        await t.access(16 * v + 8, True, e["data"] | e["mask"] << 32, 2)
                t.sent.clear()
                t.regs(**{mode + "_en": 1})
                rise = irq                              # active sources give an event when MSI / MSI-X is enabled
        # ---- the model
        if mode == "off":
            want = bool(irq) and not dis
            if want != wire:
                exp.append("assert" if want else "deassert")
                seen[exp[-1]] += 1
                wire = want
        else:
            if wire:
                exp.append("deassert")
                wire = False
            pend |= {vec(s) for s in range(nv) if rise >> s & 1}
            for v in sorted(pend):
                if masked(v):
                    seen["masked"] += 1
                    if not any(irq >> s & 1 and vec(s) == v for s in range(nv)):
                        pend.discard(v)                 # the cause is gone
                        seen["dropped"] += 1
                elif bme:
                    exp.append(message(v))
                    pend.discard(v)
                    seen[mode] += 1
                else:
                    seen["bme_wait"] += 1
        await t.settle()
        assert sorted(map(str, t.sent)) == sorted(map(str, exp)), \
            f"step {step} {op} in {mode}: sent {t.sent}, model {exp}; irq {irq:b}"
        bits = sum(1 << v for v in pend)
        assert int(dut.msi_pend_o.value) == (bits if mode == "msi" else 0), f"step {step}: MSI Pending"
        assert await t.access(0x800, False) == (bits if mode == "msix" else 0), f"step {step}: PBA"
    dut._log.info("%s", seen)
    assert min(seen.values()) > 20, seen
    for k, v in dict(msi="msi", msix="msix", masked="masked", dropped="dropped", bme_wait="waits for bme").items():
        func.hit("interrupt", v)
    func.hit("interrupt", "inta_assert")
    func.hit("interrupt", "inta_deassert")


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def intr_busy(dut):
    t = Tb(dut)
    await t.start()
    # the source inside the core: INTx, then MSI vector 0, also while source 0 is active
    dut.core_irq_i.value = 1
    await t.settle()
    assert t.sent == ["assert"], t.sent
    t.regs(bme=1, msi_en=1, msi_addr=0xFEE0_0000, msi_data=0x40, msi_mme=2)
    await t.settle()
    assert t.sent == ["assert", "deassert", (0xFEE0_0000, 0x40)], t.sent
    dut.core_irq_i.value = 0
    dut.irq_i.value = 1
    await t.settle()
    dut.core_irq_i.value = 1
    await t.settle()
    assert t.sent[3:] == [(0xFEE0_0000, 0x40)] * 2, t.sent
    dut.core_irq_i.value = dut.irq_i.value = 0
    await t.settle()
    t.sent.clear()
    dut.tx_ready_i.value = 0
    dut.irq_i.value = 0b0010                            # source 1 for one clock, unmasked: still reported
    await FallingEdge(dut.clk)
    dut.irq_i.value = 0
    await t.settle()
    assert int(dut.msi_pend_o.value) == 0b0010 and not t.sent
    dut.tx_ready_i.value = 1
    await t.settle()
    assert t.sent == [(0xFEE0_0000, 0x41)] and int(dut.msi_pend_o.value) == 0, t.sent
    # masked while its message waits: not sent, pending; sent once after unmasking
    dut.tx_ready_i.value = 0
    dut.irq_i.value = 0b0100
    await t.settle()
    t.regs(msi_mask=0b0100)
    await FallingEdge(dut.clk)
    dut.tx_ready_i.value = 1
    await t.settle()
    assert len(t.sent) == 1 and int(dut.msi_pend_o.value) == 0b0100, t.sent
    t.regs(msi_mask=0)
    await t.settle()
    assert t.sent[1:] == [(0xFEE0_0000, 0x42)], t.sent
    # a second source of the same vector: another message although the vector is active
    dut.irq_i.value = 0b0100_0100
    await t.settle()
    assert t.sent[2:] == [(0xFEE0_0000, 0x42)], t.sent


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def intr_table(dut):
    t = Tb(dut)
    await t.start()
    nv = t.nv
    for v in range(nv):
        assert [await t.access(16 * v + 4 * i, False) for i in range(4)] == [0, 0, 0, 1], f"entry {v} after reset"
    model = {4 * i: int(i % 4 == 3) for i in range(4 * nv)}
    rng = random.Random(7)
    for _ in range(400):
        ndw = rng.choice([1, 2])
        a = 4 * rng.randrange(4 * nv - ndw + 1)
        be, data = rng.choice([0xFF, 0xFF, rng.getrandbits(8)]), rng.getrandbits(64)
        await t.access(a, True, data, ndw, be)
        for d in range(ndw):
            w = {0: 0xFFFFFFFC, 12: 1}.get((a + 4 * d) % 16, 0xFFFFFFFF)
            m = sum(0xFF << 8 * b for b in range(4) if be >> 4 * d + b & 1) & w
            model[a + 4 * d] = model[a + 4 * d] & ~m | (data >> 32 * d) & m
        got = await t.access(a, False, 0, ndw)
        assert got == sum(model[a + 4 * d] << 32 * d for d in range(ndw)), f"{a:03x}h {ndw} DW: {got:x}"
    await t.access(0x800, True, 0xFFFFFFFF)              # the PBA cannot be written
    assert await t.access(0x800, False, 0, 2) == 0
    if nv < 32:
        await t.access(16 * nv, True, 0xFFFFFFFF)
        assert await t.access(16 * nv, False) == 0, "an entry behind the table"


@pytest.mark.parametrize("nv", [1, 8, 16, 32])
def test_intr(nv):
    if nv < 8:
        return run_cocotb(filelist="rtl/ctrl/intr/intr.f", toplevel="p6_intr", test_module="dv.test.intr.test_intr",
                          build_name=f"p6_intr_{nv}", testcase="intr_table", parameters={"NV": nv}, expect_tests=1,
                          defines={"P6_CHECKS": 1}, build_args=["--assert"], extra_env={"INTR_NV": str(nv)})
    run_cocotb(filelist="rtl/ctrl/intr/intr.f", toplevel="p6_intr", test_module="dv.test.intr.test_intr",
               build_name=f"p6_intr_{nv}", parameters={"NV": nv}, expect_tests=3, defines={"P6_CHECKS": 1},
               build_args=["--assert"], extra_env={"INTR_NV": str(nv), "INTR_SEED": os.environ.get("SEED", "1")})
