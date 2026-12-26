"""p6_flit_log against a model written from §7.7.8 (Tables 7-92 to 7-103).

Flits are made and damaged with refmodel.flit_fec, whose decoder gives the FEC result the RTL block would see.
log_random   Flit Error Log: entries, offsets, errors in the five flits after, More Entries, a full log, software reading
counter      Flit Error Counter: events, trigger, saturation, and the exact leak period at each rate and width
leak_new_rate  the counter stays on over a change of the link rate: the leak rate is that of the new rate at once (Table 7-95),
             with a new period from the change on (err_arch.md §8)
fber         FBER counters: flits, invalid flits, corrected bits per physical Lane with Lane reversal and granularity
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

from dv.common.runner import run_cocotb
from refmodel import flit_fec

WENC = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4}


def pack(fields: list[tuple[int, int]]) -> int:
    v = 0
    for x, w in fields:
        v = v << w | (x & ((1 << w) - 1))
    return v


def chk(valid=0, good=1, reserved=0, single=(0, 0, 0), idx=(0, 0, 0), sc=(0, 0, 0), sp=(0, 0, 0)) -> int:
    """flit_chk_t; groups 2, 1, 0 from the most significant end."""
    r = [(valid, 1), (good, 1), (reserved, 1)] + [(single[g], 1) for g in (2, 1, 0)]
    for a, w in ((idx, 7), (sc, 8), (sp, 8)):
        r += [(a[g], w) for g in (2, 1, 0)]
    return pack(r)


def ctl(cnt_en=0, events=0, trigger=0, fber_en=0, fber_clr=0, gran=0, pop=0, int_clr=0) -> int:
    return pack([(cnt_en, 1), (events, 2), (trigger, 8), (fber_en, 1), (fber_clr, 1), (gran, 2), (pop, 1), (int_clr, 1)])


class Tb:
    def __init__(self, dut) -> None:
        self.d, self.nl = dut, int(os.environ["LOG_NL"])
        self.rng = random.Random(int(os.environ.get("LOG_SEED", "1")))

    async def start(self, rate=5, width=None, reverse=False) -> None:
        d = self.d
        width = width or self.nl
        self.width, self.log = width, {p: (width - 1 - p if reverse else p) for p in range(width)}
        d.chk_i.value, d.frame_err_i.value, d.ctl_i.value = 0, 0, ctl()
        d.rate_i.value, d.width_i.value = rate, width
        d.lane_on_i.value = (1 << width) - 1
        d.lane_logical_i.value = sum(v << 4 * p for p, v in self.log.items())
        d.por_n.value = 0
        await ClockCycles(d.clk, 2)
        await FallingEdge(d.clk)
        d.por_n.value = 1

    def flit(self, kind: str) -> tuple[int, dict]:
        """A flit as the FEC decoder reports it. kind: ok, fix (1 to 3 bytes corrected), bad, crc, reserved."""
        rng = self.rng
        good = flit_fec.encode(rng.randbytes(250))
        f, xor = bytearray(good), {}
        if kind == "fix":
            for g in rng.sample(range(3), rng.randint(1, 3)):
                pos = rng.choice([3 * rng.randrange(83) + g, flit_fec.CHECK_POS[g], flit_fec.PARITY_POS[g]])
                xor[pos] = rng.randrange(1, 256)
        elif kind == "bad":
            g = rng.randrange(3)
            for j in rng.sample(range(83), 2):
                xor[3 * j + g] = rng.randrange(1, 256)
        for p, x in xor.items():
            f[p] ^= x
        _, res = flit_fec.decode(bytes(f))
        ok = kind in ("ok", "fix", "reserved")
        v = chk(1, ok, kind == "reserved", [int(r.single_error) for r in res],
                [r.error_index if r.single_error else 0 for r in res], [r.synd_check for r in res],
                [r.synd_parity for r in res])
        return v, dict(xor=xor, sc=[r.synd_check for r in res], sp=[r.synd_parity for r in res], kind=kind)

    async def put(self, v: int, control: int | None = None) -> None:
        self.d.chk_i.value = v
        if control is not None:
            self.d.ctl_i.value = control
        await FallingEdge(self.d.clk)
        self.d.chk_i.value = 0

    def sts(self) -> dict:
        v = int(self.d.sts_o.value)
        lanes = [v >> 16 * i & 0xFFFF for i in range(16)]
        v >>= 256
        return dict(lane=lanes, invalid=v & 0xFFFF, flits=v >> 16 & 0xFFFFFFFF, cnt=v >> 48 & 0xFF, int=v >> 56 & 1,
                    width=v >> 57 & 7, log2=v >> 60 & 0xFFFFFFFF, log1=v >> 92 & 0xFFFFFFFF)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def log_random(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    t = Tb(dut)
    await t.start()
    rng, q, last, n = t.rng, [], None, 0
    seen = dict(full=0, more=0, after=0, far=0, near=0, reserved=0, crc=0)
    for _ in range(4000):
        kind = rng.choices(["ok", "fix", "bad", "crc", "reserved"], rng.choice([[30, 1, 1, 1, 1], [2, 1, 1, 1, 1]]))[0]
        v, f = t.flit(kind)
        pop = bool(q) and rng.random() < 0.1
        await t.put(v, ctl(pop=int(pop)))
        dut.ctl_i.value = 0
        n += 1
        err = kind != "ok"
        for e in q:
            if n - e["n"] <= 5 and err:
                e["after"] |= 1 << (n - e["n"] - 1)
                seen["after"] += 1
        full = len(q) == 4
        if pop:
            q.pop(0)
        if err and full:
            seen["full"] += 1
        elif err:
            off = 0 if last is None else min(n - last, 15)
            seen["far"] += off == 15
            seen["near"] += off == 1
            q.append(dict(n=n, after=0, off=off, unc=int(kind in ("bad", "crc")), res=int(kind == "reserved"), **f))
            last = n
        if kind in seen:
            seen[kind] += 1
        s = t.sts()
        if not q:
            assert s["log1"] == s["log2"] == 0, s
            continue
        e = q[0]
        seen["more"] += len(q) > 1
        want1 = 1 | WENC[t.width] << 1 | e["off"] << 4 | e["after"] << 8 | int(len(q) > 1) << 13 | e["res"] << 14 | \
            e["unc"] << 15 | e["sp"][0] << 16 | e["sc"][0] << 24
        want2 = e["sp"][1] | e["sc"][1] << 8 | e["sp"][2] << 16 | e["sc"][2] << 24
        assert (s["log1"], s["log2"]) == (want1, want2), f"flit {n}: {s['log1']:08x} {s['log2']:08x}, " \
            f"expected {want1:08x} {want2:08x}: {e}"
    dut._log.info("%s", seen)
    assert min(seen.values()) > 20, seen


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def counter(dut):
    cocotb.start_soon(Clock(dut.clk, 1, unit="ns").start())
    t = Tb(dut)
    await t.start()
    # events
    for ev, kinds, fe in ((0, {"fix", "bad", "crc"}, 1), (1, {"fix"}, 0), (2, {"bad", "crc"}, 0), (3, {"fix", "bad", "crc"}, 1)):
        c = ctl(cnt_en=1, events=ev)
        dut.ctl_i.value = 0
        await FallingEdge(dut.clk)
        dut.ctl_i.value = c
        await ClockCycles(dut.clk, 2)
        await FallingEdge(dut.clk)
        assert t.sts()["cnt"] == 0 and t.sts()["width"] == WENC[t.width]
        exp = 0
        for _ in range(60):
            kind = t.rng.choice(["ok", "fix", "bad", "crc"])
            exp += kind in kinds
            await t.put(t.flit(kind)[0])
        dut.frame_err_i.value = 1
        await FallingEdge(dut.clk)
        dut.frame_err_i.value = 0
        await FallingEdge(dut.clk)
        assert t.sts()["cnt"] == exp + fe, (ev, t.sts()["cnt"], exp, fe)
    # trigger: the event when the counter exceeds the value; software clears it; saturation at 255
    dut.ctl_i.value = 0
    await FallingEdge(dut.clk)
    dut.ctl_i.value = ctl(cnt_en=1, trigger=10)
    await ClockCycles(dut.clk, 2)
    await FallingEdge(dut.clk)
    bad = t.flit("bad")[0]
    for k in range(300):
        await t.put(bad)
        await FallingEdge(dut.clk)
        assert t.sts()["cnt"] == min(k + 1, 255)
        if k in (8, 9, 10):
            await FallingEdge(dut.clk)
            assert t.sts()["int"] == int(k == 10), (k, t.sts())
    dut.ctl_i.value = ctl(cnt_en=0, trigger=10, int_clr=1)
    await FallingEdge(dut.clk)
    assert t.sts()["int"] == 0
    # leak at 64 GT/s: -1 every 10^6 / (2 x width) UI of 1/32 ns = 15625 / width ns
    for w in sorted({1, t.nl}):
        await t.start(width=w)
        dut.ctl_i.value = ctl(cnt_en=1)
        await ClockCycles(dut.clk, 2)
        await FallingEdge(dut.clk)
        for _ in range(3):
            await t.put(bad)
        times = []
        for c in range(3 * 15625 // w + 20):
            await FallingEdge(dut.clk)
            if len(times) < 3 and t.sts()["cnt"] == 2 - len(times):
                times.append(c)
        assert len(times) == 3 and all(abs((b - a) - 15625 / w) <= 5 for a, b in zip(times, times[1:])), (w, times)
    # 2.5 and 32 GT/s: 10^12 / width UI is minutes; the constants, in clocks of 16 and 2 ns
    for rate, base in ((0, 10**12 * 4 // 10 // 16), (4, 10**12 // 32 // 2)):
        dut.rate_i.value = rate
        await FallingEdge(dut.clk)
        assert int(dut.base.value) == base


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def leak_new_rate(dut):
    cocotb.start_soon(Clock(dut.clk, 1, unit="ns").start())
    t = Tb(dut)
    period = 15625 / t.nl                                          # 64 GT/s, clocks of 1 ns
    bad = t.flit("bad")[0]
    for slow in (0, 4):                                            # 2.5 and 32 GT/s: no leak in the time of this test
        await t.start(rate=slow)
        dut.ctl_i.value = ctl(cnt_en=1)
        for k in range(2):                                         # to 64 GT/s twice, the second time in mid-period
            await ClockCycles(dut.clk, int(3.4 * period))          # more than one period of 64 GT/s
            await FallingEdge(dut.clk)
            n0 = t.sts()["cnt"]
            for _ in range(20):
                await t.put(bad)
            assert t.sts()["cnt"] == n0 + 20, "leak at the slow rate"
            dut.rate_i.value = 5
            last, times = n0 + 20, []
            for c in range(1, int(3.5 * period)):
                await FallingEdge(dut.clk)
                now = t.sts()["cnt"]
                assert now in (last, last - 1), (slow, c, last, now)
                if now != last:
                    times.append(c)
                last = now
            gaps = [b - a for a, b in zip([0, *times], times)]
            assert len(times) == 3 and all(abs(g - period) <= 5 for g in gaps), (slow, k, times)
            dut.rate_i.value = slow                                # in the middle of a period: no event from the change
            await FallingEdge(dut.clk)
            await FallingEdge(dut.clk)
            assert t.sts()["cnt"] == last


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def fber(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    t = Tb(dut)
    for rev in (False, True):
        for width in sorted({1, t.nl}):
            for gran, mask in ((0, 0xFF), (1, 0x55), (2, 0xAA), (3, 0)):
                await t.start(width=width, reverse=rev)
                dut.ctl_i.value = ctl(fber_en=1, gran=gran)
                await ClockCycles(dut.clk, 2)
                await FallingEdge(dut.clk)
                lanes, inv, n = [0] * 16, 0, 60
                phys = {v: k for k, v in t.log.items()}
                for _ in range(n):
                    kind = t.rng.choice(["ok", "fix", "fix", "bad", "crc"])
                    v, f = t.flit(kind)
                    await t.put(v)
                    inv += kind in ("bad", "crc")
                    if kind == "fix":
                        for pos, x in f["xor"].items():
                            lanes[phys[pos % width]] += (x & mask).bit_count()
                await FallingEdge(dut.clk)
                s = t.sts()
                assert (s["lane"], s["invalid"], s["flits"]) == (lanes, inv, n), (width, rev, gran, s, lanes, inv)
        dut.ctl_i.value = ctl(fber_en=1, fber_clr=1)
        await FallingEdge(dut.clk)
        dut.ctl_i.value = ctl()
        await FallingEdge(dut.clk)
        s = t.sts()
        assert s["lane"] == [0] * 16 and s["flits"] == s["invalid"] == 0
        await t.put(t.flit("bad")[0])
        await FallingEdge(dut.clk)
        assert t.sts()["flits"] == 0, "counted while FBER Measurement Enable is 0"


@pytest.mark.parametrize("nl", [1, 4, 16])
def test_flit_log(nl):
    run_cocotb(filelist="rtl/ctrl/err/err.f", toplevel="p6_flit_log", test_module="dv.test.err.test_flit_log",
               build_name=f"p6_flit_log_{nl}", parameters={"NL": nl}, expect_tests=4, defines={"P6_CHECKS": 1},
               build_args=["--assert"], extra_env={"LOG_NL": str(nl), "LOG_SEED": os.environ.get("SEED", "1")})
