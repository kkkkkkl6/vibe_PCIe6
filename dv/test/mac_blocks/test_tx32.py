"""Block test of the 32 GT/s transmitter (p6_tx32 with p6_scrambler).

The PIPE words are recorded and joined into one serial bit stream per Lane between Electrical Idle
periods. That stream is decoded by the reference receiver (refmodel/nrz32.py LaneRx), Block by Block.
The clock in which a Block starts follows from its bit position, so the inputs that apply to it (mode,
TS symbols) are known without looking inside the design. Checked:
  * Sync Headers and Block boundaries through the gearbox, all Lanes send the same kinds of Blocks
  * TS1 / TS2: symbols 1-9 as asked for at the start of the TS, TS1 parity bit, identifiers; symbols
    14 and 15 recomputed from the bits on the wire: DC Balance symbols beyond 31 / 15 and only then
    (§4.2.5.1)
  * EIEOS always in pairs (EIEOSQ, §4.2.5.3), before the first TS after eieos_req and after at most 32
    TS; ts_cnt_clr restarts that count
  * SKP outside a Data Stream: Standard, 370-375 Blocks apart (§4.2.8.4); every SKP byte for byte: the
    receiver's own LFSR, Data Parity from the received data, No Command margin fields (Tables 4-52, 4-53)
  * Data Stream: one SDS, a Control SKP, then flits over the logical Lanes equal to the flits taken; an
    Ordered Set after exactly the Table 4-21 number of flits, Standard and Control SKP in turn; the
    stream ends at that slot with an EIEOSQ and a Standard SKP (§4.2.3.4.5)
  * Electrical Idle only after an EIOS (also when the Lane mask is cleared together with the mode), at a slot when a Data Stream runs; TxElecIdle[k] covers symbols
    2k and 2k+1 and rises from the most significant bit down (PIPE Table 6-5, 8.20); idle Lanes stay idle
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

from dv.common.runner import run_cocotb
from refmodel import nrz32
from refmodel.nrz32 import C

NL = 4
TX_EI, TX_TS1, TX_TS2, TX_FLIT = 0, 1, 2, 3
# Table 4-21, common clock, 128b/130b, typed from the spec
OS_FLITS = {16: 374, 8: 187, 4: 93, 2: 46, 1: 23}


def ones_minus_zeros(raw: bytes) -> int:
    return sum(2 * bin(x).count("1") - 8 for x in raw)


class Segment:
    """The words of one Lane between two Electrical Idle periods."""

    def __init__(self, cyc: int):
        self.cyc0 = cyc
        self.bits: list[int] = []


def decode(seg: Segment, lane: int, precode: bool) -> list[tuple[int, str, bytes, bytes, dict]]:
    """[(start clock, kind, symbols, raw payload, receiver state)] of every Block."""
    rx = nrz32.LaneRx(lane, precode)
    out, pos = [], 0
    while len(seg.bits) - pos >= 130:
        st = dict(par=rx.parity, lfsr=rx.lfsr.state)
        kind, sym, used = rx.block(seg.bits[pos:pos + 194])
        out.append((seg.cyc0 + pos // 64, kind, sym, nrz32.bits_to_bytes(seg.bits[pos + 2:pos + 130]), st))
        pos += used
    rest = seg.bits[pos:]
    assert len(rest) < 16 and not any(rest), f"{len(rest)} bits after the last Block: {rest}"
    return out


def check_lane(blocks, phys: int, inp, width: int, stats: dict) -> list[bytes]:
    """All rules for one Lane; returns its share of each flit."""
    dc = 0
    since_eieos = 0            # TS since the last EIEOS
    since_skp = 0              # Blocks since the last SKP, outside a Data Stream
    stream, nblk, ctl = False, 0, True
    prev = ["idle", "idle"]
    flits: list[bytes] = []
    part = b""
    flit_blk = 16 // width
    last_eieos_cyc = -1
    i = 0
    while i < len(blocks):
        cyc, kind, sym, raw, st = blocks[i]
        ctx = f"lane {phys} clock {cyc} Block {i} ({kind} after {prev})"
        mode, ts_sym, _ = inp[cyc]
        if stream and nblk == OS_FLITS[width] * flit_blk:
            assert kind in ("skp", "skpc", "eieos", "eios"), f"{ctx}: not an Ordered Set in the slot"
        elif stream:
            assert kind == "data", f"{ctx}: Ordered Set after {nblk} Blocks of the Data Stream"
        else:
            assert kind != "data", f"{ctx}: data outside a Data Stream"
        if kind == "data":
            part += sym
            nblk += 1
            if len(part) == 256 // width:
                flits.append(part)
                part = b""
        elif kind in ("ts1", "ts2"):
            assert mode == (TX_TS2 if kind == "ts2" else TX_TS1), f"{ctx}: mode {mode}"
            want = bytearray(ts_sym[phys])
            if kind == "ts1":
                want[8] = want[8] & 0x7F | nrz32.ts1_parity(bytes(want[5:9])) << 7
            assert sym[1:10] == bytes(want), f"{ctx}: symbols 1-9 {sym[1:10].hex()}, asked for {want.hex()}"
            ident = 0x45 if kind == "ts2" else 0x4A
            assert sym[10:14] == bytes([ident] * 4) and nrz32.ts_valid(sym), f"{ctx}: {sym.hex()}"
            at11 = dc + ones_minus_zeros(raw[:12])
            both, one = abs(at11) > 31, abs(at11) > 15
            assert raw[14] == (0x20 if at11 > 0 else 0xDF) if both else sym[14] == ident, f"{ctx}: symbol 14, balance {at11}"
            assert raw[15] == (0x08 if at11 > 0 else 0xF7) if one else sym[15] == ident, f"{ctx}: symbol 15, balance {at11}"
            stats["dc14"] += both
            stats["dc15"] += one
            dc = at11 + ones_minus_zeros(raw[12:])
            since_eieos += 1
            assert since_eieos <= 32, f"{ctx}: {since_eieos} TS without an EIEOS"
            # an EIEOSQ asked for since the last one must come before this TS
            assert not any(inp[c][2] for c in range(last_eieos_cyc + 1, cyc)), f"{ctx}: TS before the EIEOSQ"
        elif kind == "eieos":
            assert blocks[i + 1][1] == "eieos", f"{ctx}: one EIEOS alone"
            if prev[1] == "data":
                dc = 0
                stats["ends"] += 1
                stream = False
                assert blocks[i + 2][1] == "skp", f"{ctx}: {blocks[i + 2][1]} after the EIEOSQ that ends the stream"
            else:
                stats["eieosq"] += 1
                if since_eieos == 32:
                    stats["full32"] += 1
            since_eieos = 0
            last_eieos_cyc = cyc
            since_skp += 1
            i += 1
        elif kind == "sds":
            assert mode == TX_FLIT and blocks[i + 1][1] == "skpc", f"{ctx}: SDS then {blocks[i + 1][1]}"
            stats["sds"] += 1
        elif kind in ("skp", "skpc"):
            want = (nrz32.skp_control(st["par"]) if kind == "skpc" else
                    nrz32.skp_standard(st["lfsr"], prev[1] == "data", st["par"]))
            assert sym == want, f"{ctx}: {sym.hex()}, expected {want.hex()}"
            if stream:
                assert (kind == "skpc") != ctl, f"{ctx}: Standard and Control SKP must alternate"
                stats["slots"] += 1
            elif prev[1] == "sds":
                stream = True
            else:
                assert kind == "skp", f"{ctx}: Control SKP outside a Data Stream"
                if prev != ["data", "eieos"]:
                    assert 370 <= since_skp <= 375, f"{ctx}: SKP {since_skp} Blocks after the last one"
                    stats["skps"] += 1
            ctl = kind == "skpc"
            nblk = 0
            since_skp = -1
        elif kind == "eios":
            assert raw == nrz32.eios() and i == len(blocks) - 1, f"{ctx}: Blocks after the EIOS"
            assert mode == TX_EI
            stats["eios_slot"] += stream
        else:
            raise AssertionError(f"{ctx}: {raw.hex()}")
        if not stream:
            since_skp += 1
            assert since_skp <= 375, f"{ctx}: {since_skp} Blocks without a SKP"
        prev = [prev[1], kind]
        i += 1
    assert prev[1] == "eios", f"lane {phys}: Electrical Idle after {prev[1]}, no EIOS"
    assert part == b""
    return flits


@cocotb.test()
async def tx32(dut):
    cfg = json.loads(os.environ["TX32_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    lanes, width = cfg["lanes"], len(cfg["lanes"])
    order = list(range(width))
    rng.shuffle(order)
    logical = {p: order[i] for i, p in enumerate(lanes)}
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.mode_i.value = TX_EI
    dut.eieos_req_i.value = 0
    dut.ts_cnt_clr_i.value = 0
    dut.precode_i.value = 0
    dut.lane_on_i.value = sum(1 << p for p in lanes)
    dut.logical_i.value = sum(logical.get(p, 0) << (4 * p) for p in range(NL))
    dut.wlog2_i.value = {1: 0, 2: 1, 4: 2}[width]
    dut.flit_i.value = 0
    dut.ts_sym_i.value = 0
    await FallingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    slot = 2 * (OS_FLITS[width] * 16 // width + 1) + 4      # words between Ordered Set slots, about
    plan = []
    for pre in cfg["precode"]:
        plan += [(TX_EI, 20, pre, False), (TX_TS1, 1900, pre, True), (TX_TS2, 300 + rng.randrange(40), pre, False),
                 (TX_TS1, 100, pre, True), (TX_FLIT, 4 * slot + rng.randrange(slot), pre, False),
                 (TX_TS1, slot + 900, pre, True), (TX_EI, 30, pre, False),
                 (TX_TS1, 90, pre, True), (TX_FLIT, slot + rng.randrange(slot), pre, False), (TX_EI, slot + 30, pre, False)]
    inp: dict[int, tuple] = {}
    taken: list[bytes] = []
    segs: dict[int, list[Segment]] = {p: [] for p in lanes}
    seg_pre: list[bool] = []
    active = {p: False for p in lanes}
    partial = {}
    ts_sym = [rng.randbytes(9) for _ in range(NL)]
    flit = rng.randbytes(256)
    cyc, clr_cyc = 0, []
    for mode, cycles, pre, req in plan:
        for k in range(cycles):
            r = req and k == 0
            if rng.random() < 0.02:
                ts_sym = [rng.randbytes(9) for _ in range(NL)]
            elif rng.random() < 0.01:                    # strong bias, so that the balance runs away
                ts_sym = [bytes([rng.choice((0x00, 0xFF))] * 9) for _ in range(NL)]
            dut.mode_i.value = mode
            # the LTSSM clears the Lane mask together with the mode on the way to Detect
            dut.lane_on_i.value = 0 if mode == TX_EI else sum(1 << p for p in lanes)
            dut.precode_i.value = (1 << NL) - 1 if pre else 0
            dut.eieos_req_i.value = int(r)
            dut.ts_sym_i.value = sum(int.from_bytes(ts_sym[p], "little") << (72 * p) for p in range(NL))
            dut.flit_i.value = int.from_bytes(flit, "little")
            await Timer(100, unit="ps")
            inp[cyc] = (mode, list(ts_sym), r)
            if int(dut.flit_take_o.value):
                taken.append(flit)
                flit = rng.randbytes(256)
            assert int(dut.tx_data_valid_o.value) == 1
            data, ei = int(dut.tx_data_o.value), int(dut.tx_elec_idle_o.value)
            for p in range(NL):
                e = (ei >> (4 * p)) & 15
                w = (data >> (80 * p)) & ((1 << 80) - 1)
                if p not in lanes:
                    assert e == 15 and w == 0, f"clock {cyc}: lane {p} outside the Link is not idle"
                    continue
                assert e in (0, 8, 12, 14, 15), f"clock {cyc}: TxElecIdle {e:04b}"
                if e == 15:
                    active[p] = partial[p] = False
                    continue
                assert not partial.pop(p, False), f"clock {cyc}: Electrical Idle left after a partly idle word"
                if not active[p]:
                    assert e == 0, f"clock {cyc}: Electrical Idle left for some symbols only"
                    active[p] = True
                    segs[p].append(Segment(cyc))
                    if p == lanes[0]:
                        seg_pre.append(bool(pre))
                n = 4 - bin(e).count("1")
                for s in range(2 * n):
                    b = (w >> (10 * s)) & 0x3FF
                    assert b < 256
                    segs[p][-1].bits += [(b >> j) & 1 for j in range(8)]
                partial[p] = n < 4
                if n < 4:
                    active[p] = False
            cyc += 1
            await FallingEdge(dut.clk)
    # ---- decode and check
    stats = dict.fromkeys(("dc14", "dc15", "ends", "eieosq", "full32", "sds", "slots", "skps", "eios_slot"), 0)
    got: list[bytes] = []
    n_seg = 2 * len(cfg["precode"])
    assert all(len(segs[p]) == n_seg for p in lanes) and len(seg_pre) == n_seg
    for s in range(n_seg):
        dec = {p: decode(segs[p][s], logical[p], seg_pre[s]) for p in lanes}
        kinds = [[(b[0], b[1]) for b in dec[p]] for p in lanes]
        assert all(k == kinds[0] for k in kinds), "Lanes send different Blocks"
        parts = {logical[p]: check_lane(dec[p], p, inp, width, stats) for p in lanes}
        for f in range(len(parts[0])):
            got.append(bytes(parts[k % width][f][k // width] for k in range(256)))
    assert got == taken, f"{len(got)} flits on the wire, {len(taken)} taken"
    dut._log.info("%d flits, %s", len(got), stats)
    assert all(v > 0 for v in stats.values()), stats


@cocotb.test()
async def tx32_cnt_clr(dut):
    """ts_cnt_clr_i restarts the count of 32 TS (also in the clock where the gearbox holds a full word). After the 32nd
    TS the EIEOSQ is due ("after every 32", §4.2.5.3): a restart does not take it away."""
    rng = random.Random(json.loads(os.environ["TX32_CFG"])["seed"])
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.mode_i.value = TX_EI
    for s in ("eieos_req_i", "ts_cnt_clr_i", "precode_i", "logical_i", "flit_i", "ts_sym_i", "wlog2_i"):
        getattr(dut, s).value = 0
    dut.lane_on_i.value = 1
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    dut.mode_i.value = TX_TS1
    n = held = late = 0
    gap = rng.randrange(3, 20)
    for cyc in range(3000):
        full = int(dut.fill_q.value) == 64
        clr = gap <= 0 or (full and rng.random() < 0.2) or (n == 32 and rng.random() < 0.5)
        gap = rng.randrange(1, 140) if clr else gap - 1
        dut.ts_cnt_clr_i.value = int(clr)
        await Timer(100, unit="ps")
        ts, ei = int(dut.ts_sent_o.value), int(dut.eieos_sent_o.value)
        if clr and n < 32:
            n = 0
            held += full
        else:
            late += clr
        if ei:
            assert n == 32, f"clock {cyc}: EIEOSQ after {n} TS since the count was restarted"
            n = 0
        n += ts
        assert n <= 32
        await FallingEdge(dut.clk)
    assert held > 0, "no restart in a clock where the gearbox holds a full word"
    assert late > 0, "no restart between the 32nd TS and the EIEOSQ"


@cocotb.test()
async def tx32_eios_commits(dut):
    """The mode leaves TX_EI again while the EIOS is sent: Electrical Idle still follows (§4.2.5.3), for
    at least TTX-IDLE-MIN = 20 ns = 10 clocks (Table 8-7), whatever the gearbox held."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.mode_i.value = TX_EI
    for s in ("eieos_req_i", "ts_cnt_clr_i", "precode_i", "logical_i", "flit_i", "ts_sym_i", "wlog2_i"):
        getattr(dut, s).value = 0
    dut.lane_on_i.value = 1
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    entries, fills = 0, set()
    for n in range(80):
        dut.mode_i.value = TX_TS1
        for _ in range(30 + n):
            await FallingEdge(dut.clk)
        assert int(dut.idle_o.value) == 0
        dut.mode_i.value = TX_EI
        for _ in range(3):                    # long enough to cover the start of a unit
            await FallingEdge(dut.clk)
        dut.mode_i.value = TX_TS1
        idle, lens = 0, []
        for _ in range(20):
            await Timer(100, unit="ps")
            if int(dut.tx_elec_idle_o.value) & 15 == 15:
                idle += 1
            elif idle:
                lens.append(idle)
                idle = 0
            fills.add(int(dut.fill_q.value))
            await FallingEdge(dut.clk)
        # at most 4 clocks for the TS, EIOS and flush that come first, then 10 or 11 idle clocks
        assert len(lens) == 1 and 10 <= lens[0] <= 11, f"run {n}: Electrical Idle periods {lens}"
        entries += 1
    assert entries == 80 and len(fills) > 20, fills


CASES = {
    "x4": dict(lanes=[0, 1, 2, 3], precode=[0, 1]),
    "x2": dict(lanes=[1, 2], precode=[1]),
    "x1": dict(lanes=[3], precode=[0]),
}


@pytest.mark.parametrize("name", list(CASES))
def test_tx32(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "5")) * 100 + len(CASES[name]["lanes"]))
    run_cocotb(filelist="dv/test/mac_blocks/tx32.f", toplevel="p6_tx32", test_module="dv.test.mac_blocks.test_tx32",
               expect_tests=3, extra_env={"TX32_CFG": json.dumps(c)})
