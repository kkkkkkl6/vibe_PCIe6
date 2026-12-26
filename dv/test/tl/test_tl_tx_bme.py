"""Bus Master Enable is cleared at every beat of a write of the application (p6_tl_tx, §7.5.1.1.3).

Bus Master Enable = 0 stops new Memory Requests, but not completions. A write that has begun must be taken to its end
(docs/INTEGRATION_GUIDE.md: app_tx_ready stays 0 for a new request): the application cannot send its completions in the
middle of it. After that: a completion goes, a new write and a read wait until the bit is set again.
"""

from __future__ import annotations

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb
from dv.test.core.app_agent import K_CPL, K_MRD, K_MWR, hdr_pack
from dv.test.tl.test_tl_tx import _Ports
from dv.vip.tl.tl import fc_class
from refmodel import flit as flitmodel

BEATS = 5


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def bme_cleared(dut):
    d = _Ports(dut)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for s in ("app_valid", "app_sop", "app_eop", "app_hdr", "app_data", "ic_valid", "ic_hdr", "ic_data", "cp_valid",
              "cp_hdr", "cp_data", "fc_init_val", "fc_upd_valid", "fc_upd", "fc_opt_valid", "fc_opt", "own_seg", "rst_n"):
        getattr(d, s).value = 0
    d.dl_up.value = d.rd_free.value = d.tx_tlp_ready.value = d.fc_init.value = 1      # credits: all infinite
    d.own_id.value = 0x100
    d.bme.value = 1
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    got: list[bytes] = []
    ext = flitmodel.TlpExtractor()

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(d.tx_tlp_valid.value):
                got.extend(ext.feed(int(d.tx_tlp.value).to_bytes(236, "little")))
    cocotb.start_soon(watch())

    async def beat(h: dict, sop: int, eop: int, limit: int = 50) -> bool:
        await FallingEdge(dut.clk)
        d.app_hdr.value = hdr_pack(**h)
        d.app_valid.value, d.app_sop.value, d.app_eop.value = 1, sop, eop
        ok = False
        for _ in range(limit):
            await RisingEdge(dut.clk)
            if int(d.app_ready.value):
                ok = True
                break
        await FallingEdge(dut.clk)
        d.app_valid.value = 0
        return ok
    wr = dict(kind=K_MWR, addr=0x2000, len=16 * BEATS, first_be=0xF, last_be=0xF)
    rd = dict(kind=K_MRD, addr=0x1000, len=1, first_be=0xF, last_be=0)
    bad = []
    for at in range(1, BEATS + 1):                       # cleared after this many beats
        got.clear()
        for b in range(BEATS):
            if b == at:
                d.bme.value = 0
            if not await beat(wr, int(b == 0), int(b == BEATS - 1)):
                bad.append((at, b))                      # stuck: go on with the bit set, to see the other cases
                d.bme.value = 1
                assert await beat(wr, int(b == 0), int(b == BEATS - 1))
        await FallingEdge(dut.clk)
        d.bme.value = 0
        assert not await beat(wr, 1, 1), "a new write was taken with Bus Master Enable = 0"
        assert not await beat(rd, 1, 1), "a read was taken with Bus Master Enable = 0"
        assert await beat(dict(kind=K_CPL, req_id=8, tag=3, byte_count=4, cpl_status=1), 1, 1), "no completion"
        await ClockCycles(dut.clk, 100)
        assert [fc_class(t) for t in got] == ["P", "CPL"] and len(got[0]) == 12 + 64 * BEATS, [t[:12].hex() for t in got]
        d.bme.value = 1
    assert not bad, f"a write that had begun is not taken any more: (beats before the bit was cleared, beat) {bad}"


def test_tl_tx_bme():
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_tx", test_module="dv.test.tl.test_tl_tx_bme",
               build_name="p6_tl_tx", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])
