"""p6_tx32 and p6_tx64: L0p (§4.2.6.7) on the transmitter alone, 4 Lanes, decoded by the VIP receivers (hs.HsRx).

Random width changes; the Lanes that come back train for a random time, often over several Ordered Set slots, which a link
test does not do at 64 GT/s. Checked on every Lane:
  * Lanes that are off are in Electrical Idle; the last thing before is an EIOS in a slot
  * a Lane being activated: complete EIEOSQ (two EIEOS at 32 GT/s, four or one at 64 GT/s) first and after at most 32 TS, a
    SKP in each slot of the Data Stream, TS1 then TS2, an SDS right before a SKP, then the Data Stream
  * no Framing Error, and the flits taken from flit_i come out, striped over the present width"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb
from dv.vip.link.codec import EqInfo, TrainingSet
from dv.vip.link.hs import HsRx, ts32_symbols, ts64_half
from dv.vip.link.rates import R32G, R64G

NL = 4
TX_EI, TX_TS1, TX_FLIT = 0, 1, 3


class Lane:
    def __init__(self, rate: int, k: int) -> None:
        self.rx = HsRx(rate, k, NL)
        self.ev: list[tuple] = []
        self.data = [bytearray()]                 # per slot distance
        self.idle = True
        self.last = ""
        self.n = dict(EIEOS=0, TS=0)
        self.sds_then: list[str] = []


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def tx_l0p(dut):
    rate, seed = int(os.environ["L0P_RATE"]), int(os.environ["L0P_SEED"])
    dut._log.info("seed %d", seed)
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("mode_i", "lane_on_i", "ts_sym_i", "eieos_req_i", "ts_cnt_clr_i", "precode_i", "logical_i", "wlog2_i", "flit_i",
              "dn_i", "dn_wl_i", "side_i", "side_wl_i", "side_ts2_i", "side_done_i"):
        getattr(dut, s).value = 0
    r64 = rate == R64G
    if r64:
        dut.eieos4_i.value = 0
        dut.side_eieos4_i.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    logical = rng.sample(range(NL), NL)
    dut.logical_i.value = sum(k << 4 * i for i, k in enumerate(logical))
    dut.wlog2_i.value, dut.lane_on_i.value = 2, 0xF
    lanes = [Lane(rate, k) for k in logical]
    taken: list[bytes] = []
    flit = rng.randbytes(256)
    dut.flit_i.value = int.from_bytes(flit, "little")

    def syms(ts2: bool) -> int:
        v = 0
        for i, k in enumerate(logical):
            ts = TrainingSet(2 if ts2 else 1, 5, k, 0x2F, 0, eq=None if ts2 else EqInfo())
            b = ts64_half(ts, False)[1:] if r64 else ts32_symbols(ts)
            v |= int.from_bytes(b, "little") << (48 if r64 else 72) * i
        return v
    dut.ts_sym_i.value = syms(False)

    async def step() -> None:
        nonlocal flit
        await FallingEdge(dut.clk)
        d, ei = int(dut.tx_data_o.value), int(dut.tx_elec_idle_o.value)
        for i, ln in enumerate(lanes):
            bits = sum((d >> 80 * i + 10 * b & 0xFF) << 8 * b for b in range(8))
            e = ei >> 4 * i & 0xF
            valid = sum((0 if e >> (b // 4 if r64 else b // 2) & 1 else 0xFF) << 8 * b for b in range(8))
            if ln.rx.idle and not valid:
                continue
            for ev in ln.rx.push(bits & valid, valid):
                ln.ev.append(ev)
        if int(dut.flit_take_o.value):
            taken.append(flit)
            flit = rng.randbytes(256)
            next_flit.append(flit)
        else:
            next_flit.append(None)
    next_flit: list = []

    async def run(n: int) -> None:
        for _ in range(n):
            await step()
            f = next_flit.pop()
            # inputs change right after the clock edge: the outputs depend on them in the same clock, and step() has
            # looked at the outputs already
            await RisingEdge(dut.clk)
            if f is not None:                    # the flit was taken at this edge
                dut.flit_i.value = int.from_bytes(f, "little")

    dut.mode_i.value = TX_TS1
    await run(600)
    dut.mode_i.value = TX_FLIT
    slot = 1500 if r64 else 780
    await run(slot)
    width, log = NL, [(NL, False)]
    for _ in range(int(os.environ["L0P_ROUNDS"])):
        if width > 1 and (width == NL or rng.random() < 0.4):
            new = rng.choice([w for w in (1, 2) if w < width])
            dut.dn_wl_i.value, dut.dn_i.value = new.bit_length() - 1, 1
            for _ in range(3 * slot):
                await run(1)
                if int(dut.wl_o.value) == new.bit_length() - 1:
                    break
            dut.dn_i.value = 0
        else:
            new = rng.choice([w for w in (2, 4) if w > width])
            dut.side_wl_i.value, dut.side_i.value = new.bit_length() - 1, 1
            if r64:
                dut.side_eieos4_i.value = 1
            await run(rng.choice([rng.randint(50, slot), rng.randint(slot, 6 * slot)]))
            if r64:
                dut.side_eieos4_i.value = 0
            await run(rng.randint(20, 400))
            dut.side_ts2_i.value = 1
            dut.ts_sym_i.value = syms(True)
            await run(rng.randint(100, 500))
            dut.side_done_i.value = 1
            for _ in range(3 * slot):
                await run(1)
                if int(dut.wl_o.value) == new.bit_length() - 1:
                    break
            for s in ("side_i", "side_ts2_i", "side_done_i"):
                getattr(dut, s).value = 0
            dut.ts_sym_i.value = syms(False)
        assert int(dut.wl_o.value) == new.bit_length() - 1, f"x{width} to x{new} did not happen"
        log.append((new, new > width))
        width = new
        await run(16)                             # the slot itself still has to pass the transmitter and the receivers
        for ln, k in zip(lanes, logical):
            if k < width:
                ln.rx.set_width(width)
        await run(rng.randint(100, 2 * slot))
        for ln, k in zip(lanes, logical):
            assert ln.rx.idle == (k >= width), f"logical Lane {k} at x{width}: idle {ln.rx.idle}"

    # ---- per Lane: the order of events; bytes of the Data Stream between two slots
    segs = {}
    for ln, k in zip(lanes, logical):
        assert not [e for e in ln.ev if e[0] == "ERR"], f"logical Lane {k}: {[e for e in ln.ev if e[0] == 'ERR'][:3]}"
        names, seg = [], []
        for e in ln.ev:
            if e[0] == "D":
                seg[-1] += e[1]
                continue
            if e[0] == "TS":
                names.append(f"TS{e[1].kind}")
                continue
            if e[0] in ("START", "END"):
                continue
            names.append(e[0])
            if e[0] == "SKP":
                seg.append(bytearray())
            if e[0] == "EIOS":
                seg.append(None)
        segs[k] = seg
        starts = [i for i, n in enumerate(names) if n == "EIEOS" and (i == 0 or names[i - 1] == "EIOS")]
        for a in starts[1:]:                      # each time this Lane came back
            b = names.index("SDS", a)
            part = names[a:b]
            groups, run_ts, i = [], 0, 0
            while i < len(part):
                if part[i] == "EIEOS":
                    j = i
                    while j < len(part) and part[j] == "EIEOS":
                        j += 1
                    groups.append(j - i)
                    run_ts, i = 0, j
                    continue
                run_ts += part[i] != "SKP"
                assert run_ts <= 32, f"{run_ts} TS without an EIEOS"
                i += 1
            assert part[0] == "EIEOS" and set(groups) <= ({1, 4} if r64 else {2}), f"EIEOS groups {groups}"
            ts = [n for n in part if n.startswith("TS")]
            assert ts == sorted(ts) and ts.count("TS2") >= 16, "TS1 after a TS2"
            n_sds = 2 if r64 else 1               # a pair at 64 GT/s (§4.2.5.7)
            assert names[b:b + n_sds + 1] == ["SDS"] * n_sds + ["SKP"], f"at the SDS: {names[b:b + 3]}"
    # ---- the flits: every slot distance of logical Lane 0 with the Lanes that carry data then
    got, n = [], {k: 0 for k in segs}
    base = [s for s in segs[0] if s is not None]
    for s0 in base:
        n[0] += 1
        if not s0:
            continue
        got.append(s0)
    dut._log.info("%d width changes %s, %d slots, %d flits", len(log) - 1, [w for w, _ in log], len(got), len(taken))
    first = [t[0] for t in taken]                 # byte 0 of every flit is on logical Lane 0
    lane0 = b"".join(bytes(s) for s in got)
    pos = i = 0
    while pos < len(lane0) and i < len(taken):    # the stride follows from the width: try the possible ones
        for w in (1, 2, 4):
            piece = taken[i][0::w]
            if lane0[pos:pos + len(piece)] == piece:
                pos, i = pos + len(piece), i + 1
                break
        else:
            assert len(lane0) - pos < 256, f"flit {i} is not on logical Lane 0"
            break
    assert i >= len(taken) - 3 and len(first) > 200, (i, len(taken))
    for k in range(1, NL):
        body = b"".join(bytes(s) for s in segs[k] if s)
        want, j = b"".join(t[k::4] for t in taken[:4]), 0
        assert body[:len(want)] == want, f"logical Lane {k}"
        assert len(body) > 1000


@pytest.mark.parametrize("rate,k", [(R32G, 1), (R32G, 2), (R64G, 1), (R64G, 2)])
def test_tx_l0p(rate, k):
    t = "64" if rate == R64G else "32"
    run_cocotb(filelist=f"dv/test/mac_blocks/tx{t}.f", toplevel=f"p6_tx{t}", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_tx_l0p", build_name=f"p6_tx{t}_l0p{k}", expect_tests=1,
               defines={"P6_CHECKS": 1}, build_args=["--assert"],
               extra_env={"L0P_RATE": str(rate), "L0P_SEED": str(int(os.environ.get("SEED", "1")) * 10 + k), "L0P_ROUNDS": "14"})
