"""p6_tl_cpl_track against a model written from §2.3.2, §2.8 and Tables 2-40 / 2-41.

track_random   random reads (8-, 10-, 14-bit Tags, all byte enables, 1 to 1024 DW), completions split at random; most
               are right, others have one wrong field, no outstanding request, or too much data. The answer to every
               completion, the free entries and Transactions Pending are compared every time
track_race     completions in the very clock in which the timer looks at their overdue request: the completion wins, no timeout
track_timeout  requests time out 40 to 50 ms (FAST_SIM: / 100) after they were sent, at each PCLK rate; not before they
               are sent, not when completed in time, not while Completion Timeout Disable is set
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly
from cocotb.utils import get_sim_time

from dv.common.runner import run_cocotb
from dv.test.core.app_agent import K_CPL, K_CPLD, K_MRD, hdr_pack
from dv.vip.tl.completer import read_span

OWN = 0x0100
INPUTS = ("rate_i", "disable_i", "req_i", "req_take_i", "sent_i", "sent_tag_i", "cpl_valid_i", "cpl_i")


async def _start(dut, rate: int = 0) -> None:
    cocotb.start_soon(Clock(dut.clk, {0: 16, 4: 2, 5: 1}[rate], unit="ns").start())
    for s in INPUTS:
        getattr(dut, s).value = 0
    dut.rate_i.value = rate
    dut.own_id_i.value = OWN
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1


async def _take(dut, h: dict) -> None:
    dut.req_i.value = hdr_pack(kind=K_MRD, **h)
    dut.req_take_i.value = 1
    await FallingEdge(dut.clk)
    dut.req_take_i.value = 0


async def _sent(dut, tag: int) -> None:
    dut.sent_i.value, dut.sent_tag_i.value = 1, tag
    await FallingEdge(dut.clk)
    dut.sent_i.value = 0


async def _cpl(dut, h: dict) -> int:
    dut.cpl_i.value = hdr_pack(**h)
    dut.cpl_valid_i.value = 1
    await ReadOnly()
    ok = int(dut.cpl_ok_o.value)
    await FallingEdge(dut.clk)
    dut.cpl_valid_i.value = 0
    return ok


@cocotb.test(timeout_time=60, timeout_unit="ms")
async def track_random(dut):
    seed = int(os.environ.get("TRK_SEED", "1"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    await _start(dut)
    dut.disable_i.value = 1
    out: dict[int, dict] = {}                       # Tag[7:0] -> request
    seen = dict.fromkeys(("done", "part", "error", "tag", "req_id", "tc", "attr", "byte_count", "lower_addr", "kind",
                          "too_long", "none", "not_sent", "full", "ido", "err_data"), 0)
    for _ in range(6000):
        op = rng.random()
        if op < 0.35:
            tag = rng.choice([rng.randrange(256), rng.randrange(256, 1024), rng.randrange(1024, 1 << 14)])
            n = rng.choice([1, 1, 2, 3, 16, 128, rng.randint(1, 1024), 1024])
            fbe = rng.randrange(16) if n == 1 else rng.choice([0xF, 0xE, 0xC, 0x8])
            lbe = 0 if n == 1 else rng.choice([0xF, 0x7, 0x3, 0x1])
            h = dict(tag=tag, tc=rng.randrange(8), attr=rng.randrange(8), len=n & 0x3FF, first_be=fbe, last_be=lbe,
                     addr=rng.randrange(0, 1 << 40, 4))
            dut.req_i.value = hdr_pack(kind=K_MRD, **h)
            await ReadOnly()
            free = int(dut.req_free_o.value)
            assert free == (tag & 0xFF not in out), f"entry of Tag {tag:#x}: free {free}"
            await FallingEdge(dut.clk)
            if not free:
                seen["full"] += 1
                continue
            await _take(dut, h)
            first, total = read_span(h["addr"], n, fbe, lbe)
            out[tag & 0xFF] = dict(h, la=first & 0x7F, rem=total, sent=False)
        elif op < 0.6:
            wait = [r for r in out.values() if not r["sent"]]
            if wait:
                r = rng.choice(wait)
                await _sent(dut, r["tag"])
                r["sent"] = True
        elif out:
            r = rng.choice(list(out.values()))
            c = dict(kind=K_CPLD, tag=r["tag"], req_id=OWN, tc=r["tc"], attr=r["attr"], cpl_status=0,
                     byte_count=r["rem"], lower_addr=r["la"], cpl_id=rng.getrandbits(16))
            whole = ((r["la"] & 3) + r["rem"] + 3) // 4
            n = whole if rng.random() < 0.5 else rng.randint(1, whole)
            c["len"], good, why = n & 0x3FF, r["sent"], "done" if n == whole else "part"
            if not r["sent"]:
                why = "not_sent"
            x = rng.random()
            if x < 0.1:                             # UR, RRS, CA or Reserved: ends the request
                c.update(kind=K_CPL, cpl_status=rng.choice([1, 2, 4, 7]), len=rng.choice([0, 1]))   # no data: Length is Reserved
                why = "error" if good else why
            elif x < 0.45:
                why, good = rng.choice(["tag", "req_id", "tc", "attr", "byte_count", "lower_addr", "kind", "too_long",
                                        "none", "ido", "err_data"]), False
                if why == "tag":
                    c["tag"] ^= 1 << rng.randint(8, 13)
                elif why == "req_id":
                    c["req_id"] ^= 1 << rng.randrange(16)
                elif why == "tc":
                    c["tc"] ^= rng.randint(1, 7)
                elif why == "attr":
                    c["attr"] ^= rng.randint(1, 3)
                elif why == "ido":                  # Attr[2] must not be checked (§2.3.2)
                    c["attr"] ^= 4
                    good = r["sent"]
                elif why == "byte_count":
                    c["byte_count"] = r["rem"] % 4096 + 1
                elif why == "lower_addr":
                    c["lower_addr"] ^= 1 << rng.randrange(7)
                elif why == "kind":                 # Successful Completion without data
                    c.update(kind=K_CPL, len=0)
                elif why == "err_data":             # only a Successful Completion can have data (§2.2.9.1)
                    c["cpl_status"] = rng.choice([1, 2, 4, 7])
                elif why == "too_long":
                    if whole >= 1024:
                        continue
                    c["len"] = n = whole + 1
                else:
                    free = [t for t in range(256) if t not in out]
                    if not free:
                        continue
                    c["tag"] = rng.choice(free)
            ok = await _cpl(dut, c)
            assert ok == int(good), f"{why}: answer {ok}, completion {c}, request {r}"
            seen[why] += 1
            if good:
                got = 4 * n - (r["la"] & 3)
                if c["cpl_status"] or got >= r["rem"]:
                    del out[r["tag"] & 0xFF]
                else:
                    r["rem"] -= got
                    r["la"] = (r["la"] + got) & 0x7F
        assert int(dut.pending_o.value) == int(bool(out)) and int(dut.tmo_o.value) == 0
        if rng.random() < 0.02:                     # drain, so that Transactions Pending also goes to 0
            for r in list(out.values()):
                if not r["sent"]:
                    await _sent(dut, r["tag"])
                assert await _cpl(dut, dict(kind=K_CPL, tag=r["tag"], req_id=OWN, tc=r["tc"], attr=r["attr"],
                                            cpl_status=1))
            out.clear()
            assert int(dut.pending_o.value) == 0
    dut._log.info("%s", seen)
    assert min(seen.values()) >= 20, seen


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def track_timeout(dut):
    rate = int(os.environ["TRK_RATE"])
    await _start(dut, rate)
    events: list[tuple[float, int]] = []

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(dut.tmo_o.value):
                events.append((get_sim_time("us"), int(dut.tmo_tag_o.value)))
    cocotb.start_soon(watch())

    async def wait_us(us: float) -> None:
        await ClockCycles(dut.clk, int(us * 1000) // {0: 16, 4: 2, 5: 1}[rate])
        await FallingEdge(dut.clk)
    h = dict(tc=0, attr=0, len=1, first_be=0xF, last_be=0, addr=0x1000)
    c = dict(kind=K_CPLD, tc=0, attr=0, len=1, req_id=OWN, byte_count=4, lower_addr=0, cpl_status=0)
    # Tag 0x2105 waits 600 us before it is sent; 7 is completed in time; 9 is sent 100 us later; 11 partly completed
    for tag in (0x2105, 7, 9, 11):
        await _take(dut, dict(h, tag=tag, len=2 if tag == 11 else 1, last_be=0xF if tag == 11 else 0))
    await _sent(dut, 7)
    await _sent(dut, 11)
    t7 = get_sim_time("us")
    await wait_us(100)
    await _sent(dut, 9)
    t9 = get_sim_time("us")
    assert await _cpl(dut, dict(c, tag=11, byte_count=8))
    await wait_us(290)
    assert not events and await _cpl(dut, dict(c, tag=7)), events
    await wait_us(210)
    await _sent(dut, 0x2105)
    t5 = get_sim_time("us")
    assert [e[1] for e in events] == [11, 9], events
    assert 400 <= events[0][0] - t7 <= 500 and 400 <= events[1][0] - t9 <= 500, (t7, t9, events)
    assert not await _cpl(dut, dict(c, tag=9)), "a completion after the timeout is unexpected"
    # disabled for longer than the limit: nothing; enabled again: the time starts again
    dut.disable_i.value = 1
    await wait_us(900)
    assert len(events) == 2 and int(dut.pending_o.value)
    dut.disable_i.value = 0
    t0 = get_sim_time("us")
    await wait_us(520)
    assert len(events) == 3 and events[2][1] == 0x2105 and 400 <= events[2][0] - t0 <= 500, (t5, t0, events)
    assert int(dut.pending_o.value) == 0


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def track_race(dut):
    await _start(dut)
    rng = random.Random(int(os.environ.get("TRK_SEED", "1")))
    h = dict(tc=0, attr=0, len=1, first_be=0xF, last_be=0, addr=0x1000)
    for tag in range(256):
        await _take(dut, dict(h, tag=tag))
        await _sent(dut, tag)
    late = set(rng.sample(range(256), 128))              # these are completed at the last moment, the others never
    timeouts, won = [], 0
    for _ in range(40_000):
        scan = int(dut.scan_q.value)                     # the entry whose time is checked in this clock
        overdue = (int(dut.now_q.value) - (int(dut.stamp_q.value) >> 6 * scan & 63)) % 64 >= 44
        hit = overdue and scan in late
        dut.cpl_valid_i.value = int(hit)
        dut.cpl_i.value = hdr_pack(kind=K_CPLD, tag=scan, tc=0, attr=0, len=1, req_id=OWN, byte_count=4, lower_addr=0,
                                   cpl_status=0)
        await ReadOnly()
        if hit:
            assert int(dut.cpl_ok_o.value), f"Tag {scan}"
            late.discard(scan)
            won += 1
        await FallingEdge(dut.clk)
        if int(dut.tmo_o.value):
            timeouts.append(int(dut.tmo_tag_o.value))
        if not int(dut.pending_o.value):
            break
    dut.cpl_valid_i.value = 0
    await FallingEdge(dut.clk)
    assert won == 128 and len(set(timeouts)) == len(timeouts) == 128, (won, len(timeouts))
    assert not int(dut.pending_o.value)


def _run(**env):
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_cpl_track", test_module="dv.test.tl.test_tl_cpl_track",
               build_name="p6_tl_cpl_track", parameters={"FAST_SIM": 1}, defines={"P6_CHECKS": 1},
               build_args=["--assert"], expect_tests=1, **env)


def test_track_random():
    _run(testcase="track_random", extra_env={"TRK_SEED": os.environ.get("SEED", "1")})


def test_track_race():
    _run(testcase="track_race", extra_env={"TRK_SEED": os.environ.get("SEED", "1")})


@pytest.mark.parametrize("rate", [0, 4, 5])
def test_track_timeout(rate):
    _run(testcase="track_timeout", extra_env={"TRK_RATE": str(rate)})
