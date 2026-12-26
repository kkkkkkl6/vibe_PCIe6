"""Posted TLPs pass a request or completion that has to wait, any number of them, and it still goes afterwards (§2.4.1,
Table 2-42: passing is allowed, the waiting TLP must not be forgotten).

rx_overtake   a memory read waits for the application (app_np_ok_i = 0) while n Posted TLPs are delivered; then the
              application takes reads again and no further TLP comes: the read must be delivered
tx_core_turn  completions of the core get their turn between those of the application
tx_overtake   a read, or a completion, waits for credits of its type while n Posted TLPs are sent; then the credits come
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb
from dv.test.core.app_agent import K_CPL, K_MRD, K_MWR, hdr_pack, hdr_unpack
from dv.test.tl import test_tl_rx as rxt
from dv.test.tl.test_tl_tx import _Ports
from dv.vip.tl.tl import fc_class
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod

COUNTS = [1, 100, 126, 127, 128, 129, 200, 255, 256, 257, 300, 600]


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def rx_overtake(dut):
    d = rxt._Ports(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    seen: list[int] = []

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(d.app_valid.value) and int(d.app_ready.value) and int(d.app_sop.value):
                seen.append(hdr_unpack(int(d.app_hdr.value))["kind"])
    cocotb.start_soon(watch())
    bad = []
    for n in COUNTS:
        await rxt._reset(dut, d)
        d.bar0_base.value = rxt.BAR0
        await FallingEdge(dut.clk)
        d.app_ready.value = d.ic_ready.value = 1
        seen.clear()

        async def send(tlps) -> None:
            packer = flitmodel.FlitPacker()
            for t in tlps:
                packer.push(t.to_bytes())
            packer.flush()
            for area, _ in packer.flits_ready():
                d.rx_tlp.value, d.rx_tlp_valid.value = int.from_bytes(area, "little"), 1
                while not int(d.rx_tlp_ready.value):
                    await FallingEdge(dut.clk)
                await FallingEdge(dut.clk)
                d.rx_tlp_valid.value = 0
        await send([tlpmod.mem_read(rxt.BAR0, 1, requester_id=8, tag=5)])
        left = n
        while left:                                      # 4 at a time: the advertised header credits are 8
            k = min(4, left)
            await send([tlpmod.mem_write(rxt.BAR0 + 64, b"abcd", requester_id=8) for _ in range(k)])
            left -= k
            for _ in range(200):
                if seen.count(K_MWR) == n - left:
                    break
                await FallingEdge(dut.clk)
        assert seen == [K_MWR] * n, f"{n} Posted TLPs: delivered {len(seen)}"
        d.app_np_ok.value = 1
        await ClockCycles(dut.clk, 200)
        if seen[n:] != [K_MRD]:
            bad.append(n)
        d.app_np_ok.value = 0
    assert not bad, f"the read is stuck after {bad} Posted TLPs have passed it"


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def tx_overtake(dut):
    d = _Ports(dut)
    kind = os.environ["OV_KIND"]
    rng = random.Random(int(os.environ.get("OV_SEED", "1")))
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for s in ("app_valid", "app_sop", "app_eop", "app_hdr", "app_data", "ic_valid", "ic_hdr", "ic_data", "cp_valid",
              "cp_hdr", "cp_data", "fc_init", "fc_init_val", "fc_upd_valid", "fc_upd", "fc_opt_valid", "fc_opt"):
        getattr(d, s).value = 0
    d.dl_up.value = d.bme.value = d.rd_free.value = d.tx_tlp_ready.value = 1
    d.own_id.value, d.own_seg.value = 0x100, 0
    got: list[str] = []
    ext = [flitmodel.TlpExtractor()]

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(d.tx_tlp_valid.value):
                got.extend(fc_class(t) for t in ext[0].feed(int(d.tx_tlp.value).to_bytes(236, "little")))
    cocotb.start_soon(watch())

    def fc(c: int, upd: bool, hdr: int) -> int:
        return fields.pack("dllp_fc", fc_kind=(8 if upd else 0xC) + c, shared=1, vc=0, hdr_scale=int(hdr > 0), hdr_fc=hdr,
                           data_scale=0, data_fc=0)

    async def app(h: dict) -> None:
        d.app_hdr.value = hdr_pack(**h)
        d.app_valid.value = d.app_sop.value = d.app_eop.value = 1
        while True:
            await RisingEdge(dut.clk)
            if int(d.app_ready.value):                   # as it was before this edge: taken
                break
        await FallingEdge(dut.clk)
        d.app_valid.value = 0
    wait = dict(kind=K_MRD, addr=0x1000, len=1, first_be=0xF, last_be=0) if kind == "NP" else \
        dict(kind=K_CPL, req_id=8, tag=3, byte_count=4, cpl_status=1)
    c = 1 if kind == "NP" else 2
    bad = []
    for n in COUNTS:
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 3)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        ext[0] = flitmodel.TlpExtractor()
        got.clear()
        d.fc_init_val.value = sum(fc(k, False, 4 if k == c else 0) << 32 * k for k in range(3))   # the others: infinite
        d.fc_init.value = 1
        await FallingEdge(dut.clk)
        for _ in range(5):                               # four use up the block of credits, the fifth waits
            await app(wait)
        for _ in range(n):
            await app(dict(kind=K_MWR, addr=0x2000 + 4 * rng.randrange(64), len=1, first_be=0xF, last_be=0))
        await ClockCycles(dut.clk, 100)
        assert got.count(kind) == 4 and got.count("P") == n, f"{n}: {got.count(kind)} {kind}, {got.count('P')} P"
        await FallingEdge(dut.clk)
        d.fc_upd.value, d.fc_upd_valid.value = fc(c, True, 8), 1
        await FallingEdge(dut.clk)
        d.fc_upd_valid.value = 0
        await ClockCycles(dut.clk, 200)
        if got.count(kind) != 5:
            bad.append(n)
        d.fc_init.value = 0
    assert not bad, f"the {kind} TLP is stuck after {bad} Posted TLPs have passed it"


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def tx_core_turn(dut):
    """The application has completions to send all the time: a completion of the core (Configuration Read) still gets its
    turn after a few of them. Both use the Completion queue credits; software must not wait for the application."""
    d = _Ports(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for s in ("app_valid", "app_sop", "app_eop", "app_hdr", "app_data", "ic_valid", "ic_hdr", "ic_data", "cp_valid",
              "cp_hdr", "cp_data", "fc_init_val", "fc_upd_valid", "fc_upd", "fc_opt_valid", "fc_opt", "own_seg", "rst_n"):
        getattr(d, s).value = 0
    d.dl_up.value = d.bme.value = d.rd_free.value = d.tx_tlp_ready.value = d.fc_init.value = 1
    d.own_id.value = 0x100
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    tags: list[int] = []
    ext = flitmodel.TlpExtractor()

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(d.tx_tlp_valid.value):
                tags.extend(fields.unpack("tlp_cpl", t[:12])["tag"] for t in ext.feed(int(d.tx_tlp.value).to_bytes(236, "little")))
    cocotb.start_soon(watch())
    await FallingEdge(dut.clk)
    d.app_hdr.value = hdr_pack(kind=K_CPL, req_id=8, tag=3, byte_count=4, cpl_status=1)
    d.app_valid.value = d.app_sop.value = d.app_eop.value = 1        # without a pause
    for n in range(1, 6):
        await ClockCycles(dut.clk, 200)
        await FallingEdge(dut.clk)
        t0 = len(tags)
        d.ic_hdr.value, d.ic_valid.value = hdr_pack(kind=K_CPL, req_id=8, tag=100 + n, byte_count=4, cpl_status=0), 1
        await RisingEdge(dut.clk)
        assert int(d.ic_ready.value)
        await FallingEdge(dut.clk)
        d.ic_valid.value = 0
        await ClockCycles(dut.clk, 200)
        assert 100 + n in tags[t0:t0 + 60], f"core completion {n} not among the next 60 TLPs ({len(tags) - t0} sent)"


def test_tx_core_turn():
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_tx", test_module="dv.test.tl.test_tl_overtake",
               build_name="p6_tl_tx", testcase="tx_core_turn", expect_tests=1, defines={"P6_CHECKS": 1},
               build_args=["--assert"])


def test_rx_overtake():
    a = rxt.ADV
    params = {"P_HDR": a["P"][0], "P_DATA": a["P"][1], "NP_HDR": a["NP"][0], "NP_DATA": a["NP"][1], "CPL_HDR": a["CPL"][0],
              "CPL_DATA": a["CPL"][1], "BAR0_BITS": rxt.BAR0_BITS, "BAR2_BITS": rxt.BAR2_BITS}
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_rx", test_module="dv.test.tl.test_tl_overtake",
               parameters=params, build_name="p6_tl_rx", testcase="rx_overtake", expect_tests=1, defines={"P6_CHECKS": 1},
               build_args=["--assert"])


@pytest.mark.parametrize("kind", ["NP", "CPL"])
def test_tx_overtake(kind):
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_tx", test_module="dv.test.tl.test_tl_overtake",
               build_name="p6_tl_tx", testcase="tx_overtake", expect_tests=1, defines={"P6_CHECKS": 1},
               build_args=["--assert"], extra_env={"OV_KIND": kind, "OV_SEED": os.environ.get("SEED", "1")})
