"""Block test of the 64 GT/s receive Lane (p6_rx64_lane with p6_pam4_dec and p6_scrambler).

The stimulus is built with the reference transmitter (refmodel/pam4.py LaneTx) and shifted by a
random number of UIs, so Block alignment must find the EIEOS at any 2-bit offset. The expected
events come from decoding the same levels with the reference receiver (LaneRx), unit by unit.
Checked, in order:
  * alignment from an exact EIEOS (§4.2.3.1.6), and realignment to an EIEOS at a new offset in
    Recovery.RcvrLock (shift_ok_i)
  * TS1 / TS2 / TS0: kind and symbols 1-6 of the valid half (TS0 on odd bits); a TS with one half
    corrupted is still reported from the other half; precoding on
  * EIEOS, SDS and SKP events; SKP Ordered Sets of 24, 32, 40, 48 and 56 bytes (§4.2.8.3); Ordered
    Sets with up to 3 wrong bytes in an 8-byte chunk still recognized (5 of 8, §4.2.3.1.5)
  * Data Stream: SDS + SKP start it; every data word decoded; an Ordered Set slot after exactly
    os_flits flits; an EIEOS in a slot ends the stream; data in a slot is a Framing Error that ends it;
    so is a SKP that ends at its longest without SKP_END (§4.2.3.2); outside a Data Stream it is not
  * TS ignored after recover_i until the next EIEOS
  * in Recovery.RcvrLock (shift_ok_i) no Data Stream starts: the partner may still finish an L0p width change on this Lane,
    and its stream then has the slots of another width. SKP and EIEOS in it are found, and the TS after the EIEOS are right
  * the deskew marker on the first word after an EIEOS or a group of EIEOS, SKP not counted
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
from refmodel import pam4
from refmodel.pam4 import C
from refmodel.scrambler import Lfsr128b


def skp_bytes(nchunks: int, tx: pam4.LaneTx) -> bytes:
    """A SKP Ordered Set with nchunks SKP chunks (1..5): 8 * (nchunks + 2) bytes (§4.2.8.3)."""
    pl = pam4.lfsr_payload(tx.parity, tx.lfsr.state).to_bytes(8, "little")
    return C.SKP_1B.to_bytes(4, "big") * (2 * nchunks) + C.SKP_END_1B.to_bytes(4, "big") * 2 + pl


class Stim:
    """Builds the Lane's levels and the expected receiver events at the same time."""

    def __init__(self, rng: random.Random, lane: int, precode: bool, os_flits: int, flit_words: int):
        self.rng = rng
        self.tx = pam4.LaneTx(lane, precode)
        self.rx = pam4.LaneRx(lane, precode)
        self.exp: list[tuple] = []
        self.os_flits, self.flit_words = os_flits, flit_words
        self.marks: list[tuple[int, str]] = []    # (level index, action) for the driver
        self.mk = False                           # the last unit (SKP not counted) is an EIEOS

    def mark(self):
        if self.mk:
            self.exp.append(("marker",))
        self.mk = False

    def _take(self, n0: int) -> list[int]:
        return self.tx.levels[n0:]

    def corrupt(self, n0: int, nbytes: int, chunk_bytes: int = 8):
        """Change nbytes random bytes in the first chunk of the unit that starts at level n0."""
        for k in self.rng.sample(range(chunk_bytes), nbytes):
            for j in range(4):
                self.tx.levels[n0 + 4 * k + j] = self.rng.randrange(4)

    def eieos(self):
        n0 = len(self.tx.levels)
        self.tx.send_eieos()
        self.rx.hold(self._take(n0))
        self.rx.reseed()
        self.exp.append(("eieos",))
        self.mk = True

    def ts(self, kind: str, bad_half: int | None = None, ignored: bool = False):
        self.mark()
        if kind == "ts0":
            half = pam4.ts_half("ts0", ts_id=C.TS0_ID, ec=self.rng.randrange(4), eq1=self.rng.randrange(16),
                                eq4=self.rng.randrange(16), eq5=self.rng.randrange(4))
        else:
            half = pam4.ts_half("ts_1b1b", ts_id=C.TS1_ID_1B if kind == "ts1" else C.TS2_ID_1B,
                                sym1=self.rng.randrange(256), sym2=self.rng.randrange(256),
                                sym3=self.rng.randrange(256), sym4=self.rng.randrange(256),
                                link_speeds=0b10111, training_ctrl=self.rng.choice((0, 1)))
        n0 = len(self.tx.levels)
        self.tx.send_ts(half, ts0=kind == "ts0")
        if bad_half is not None:     # break the parity of one half (one wrong data symbol)
            k = 8 * bad_half + 3
            for j in range(4):
                self.tx.levels[n0 + 4 * k + j] ^= 1
        sym, ts0, dcf = self.rx.ts(self._take(n0))
        ok = [pam4.ts_half_valid(sym, h, dcf[h]) for h in (0, 1)]
        if any(ok) and not ignored:
            h = 0 if ok[0] else 1
            mask = 0xAA if ts0 else 0xFF
            body = bytes(x & mask for x in sym[8 * h + 1:8 * h + 7])
            self.exp.append(("ts", {"ts1": 1, "ts2": 2, "ts0": 3}[kind], body))

    def skp(self, nchunks: int = 3, errors: int = 0, no_end: bool = False, framing: bool = False):
        n0 = len(self.tx.levels)
        for x in skp_bytes(nchunks, self.tx):
            self.tx._sym(x, pam4.Kind.RAW_HOLD)
        self.tx.parity = 0
        if errors:
            self.corrupt(n0, errors)
        if no_end:                                   # 4 of the 8 bytes of SKP_END wrong
            for k in self.rng.sample(range(8), 4):
                self.tx.levels[n0 + 4 * (8 * nchunks + k)] ^= 1
        self.rx.hold(self._take(n0))
        if framing:
            self.exp.append(("framing",))
        self.exp.append(("skp",))

    def sds(self):
        self.mark()
        n0 = len(self.tx.levels)
        self.tx.send_sds()
        self.rx.os_raw(self._take(n0))
        self.exp.append(("sds",))
        self.exp.append(("sds",))

    def flits(self, n: int):
        for _ in range(n):
            n0 = len(self.tx.levels)
            data = self.rng.randbytes(8 * self.flit_words)
            self.tx.send_data(data)
            got = self.rx.data(self._take(n0))
            assert got == data
            for w in range(self.flit_words):
                self.exp.append(("data", data[8 * w:8 * w + 8]))

    def late_flits(self, n: int):
        """Flits that the Receiver must not take: nothing is expected."""
        n0 = len(self.tx.levels)
        self.tx.send_data(self.rng.randbytes(8 * self.flit_words * n))
        self.rx.data(self._take(n0))

    def data_in_slot(self):
        """Data where the Ordered Set slot is: a Framing Error, the stream ends (§4.2.3.2)."""
        n0 = len(self.tx.levels)
        self.tx.send_data(bytes(16))
        self.rx.data(self._take(n0))
        self.exp.append(("framing",))


def build(cfg) -> tuple[list[int], list[tuple], list[tuple[int, str]], int]:
    rng = random.Random(cfg["seed"])
    st = Stim(rng, cfg["lane"], cfg["precode"], cfg["os_flits"], cfg["flit_words"])
    lead = [rng.randrange(4) for _ in range(64 * 3 + rng.randrange(32))]   # unaligned noise
    st.eieos()
    for k in range(40):
        st.ts("ts1", bad_half=(k % 2) if k % 7 == 3 else None)
        if k % 16 == 5:
            st.skp(nchunks=1 + k % 5)
        if k % 32 == 31:
            st.eieos()
    for n in (1, 2, 3, 4, 5):
        st.skp(nchunks=n, errors=n % 4)          # 24..56 bytes, up to 3 wrong bytes in the first chunk
        st.ts("ts1")                             # decoded right only if the SKP was parsed right
    st.skp(nchunks=5, no_end=True)               # outside a Data Stream: it ends at 56 bytes, no error
    st.ts("ts1")
    for k in range(4):                           # an EIEOSQ of four (§4.2.5.3), one marker after it
        st.eieos()
    for k in range(20):
        st.ts("ts0")
    st.eieos()
    for k in range(10):
        st.ts("ts2", bad_half=1 if k == 4 else None)
    st.sds()
    st.skp()
    st.flits(st.os_flits)
    st.skp(nchunks=2)                            # Ordered Set slot: SKP, the stream goes on
    st.flits(st.os_flits)
    n_end = len(st.tx.levels)
    st.eieos()                                   # slot: EIEOS ends the stream
    st.corrupt(n_end, 2)                         # ... with 2 wrong bytes in its first half
    st.skp()
    for k in range(5):
        st.ts("ts1")
    # a second Data Stream that ends with data in the slot (Framing Error)
    st.sds()
    st.skp()
    st.flits(st.os_flits)
    st.data_in_slot()
    # back in Recovery: TS are ignored until the next EIEOS (recover_i)
    st.marks.append((len(st.tx.levels), "recover"))
    for k in range(3):
        st.ts("ts1", ignored=True)
    st.eieos()
    for k in range(4):
        st.ts("ts1")
    st.marks.append((len(st.tx.levels), "rcvrcfg"))
    # Recovery again; the partner has not seen it yet and starts its stream on this Lane (L0p), for fewer words than a slot of
    # slot_words_i, with a SKP on the way
    st.marks.append((len(st.tx.levels), "recover"))
    st.ts("ts1", ignored=True)
    st.ts("ts1", ignored=True)
    st.sds()
    st.skp()
    st.late_flits(5)
    st.skp(nchunks=4)
    st.late_flits(3)
    st.eieos()
    for k in range(4):
        st.ts("ts1")
    st.marks.append((len(st.tx.levels), "rcvrcfg"))
    for k in range(2):
        st.ts("ts2")
    # a third one: the longest and the shortest SKP in a slot go on, one without SKP_END is a Framing Error
    st.sds()
    st.skp()
    for n in (5, 1):
        st.flits(st.os_flits)
        st.skp(nchunks=n)
    st.flits(st.os_flits)
    st.skp(nchunks=5, no_end=True, framing=True)
    for k in range(2):
        st.ts("ts1")
    # realignment: a few extra UIs arrive (the Lane slips), then an EIEOS at the new offset (shift_ok_i);
    # the words around the slip are garbage, only the TS after it are compared exactly
    slip = 1 + rng.randrange(31)
    st.marks.append((len(st.tx.levels), "slip"))
    st.exp.append(("slip",))
    st.eieos()
    st.exp.pop()                                   # this EIEOS is found by the exact search
    for k in range(6):
        st.ts("ts2")
    levels = lead + st.tx.levels
    marks = [(i + len(lead), a) for i, a in st.marks]
    for i, a in marks:
        if a == "slip":
            levels[i:i] = [rng.randrange(4) for _ in range(slip)]
    return levels, st.exp, marks, slip


@cocotb.test()
async def rx64(dut):
    cfg = json.loads(os.environ["RX64_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    levels, exp, marks, slip = build(cfg)
    while len(levels) % 32:
        levels.append(0)
    words = [sum(levels[32 * w + u] << (2 * u) for u in range(32)) for w in range(len(levels) // 32)]
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.valid_i.value = 0
    dut.word_i.value = 0
    dut.idle_i.value = 0
    dut.precode_i.value = int(cfg["precode"])
    dut.seed_i.value = Lfsr128b(cfg["lane"]).seed
    dut.slot_words_i.value = cfg["os_flits"] * cfg["flit_words"]
    dut.shift_ok_i.value = 0
    dut.recover_i.value = 0
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    got: list[tuple[int, tuple]] = []
    recover_at = [i // 32 for i, a in marks if a == "recover"]
    for w, x in enumerate(words + [0] * 4):
        dut.valid_i.value = 1
        dut.word_i.value = x
        # recover_i: the LTSSM enters Recovery when the second stream ends (a few words later)
        dut.recover_i.value = int(any(w == r + 2 for r in recover_at))
        for i, a in marks:                                  # shift_ok_i: Recovery.RcvrLock
            if w == i // 32 + (3 if a == "recover" else 0):
                dut.shift_ok_i.value = int(a != "rcvrcfg")
        await Timer(100, unit="ps")
        if int(dut.out_valid_o.value) and int(dut.out_marker_o.value):
            got.append((w, ("marker",)))
        if int(dut.ts_valid_o.value):
            t = int(dut.ts_o.value)
            got.append((w, ("ts", t >> 48, (t & ((1 << 48) - 1)).to_bytes(6, "little"))))
        for name in ("eieos", "sds", "skp"):
            if int(getattr(dut, f"{name}_o").value):
                got.append((w, (name,)))
        if int(dut.framing_err_o.value):
            got.append((w, ("framing",)))
        if int(dut.out_valid_o.value):
            o = int(dut.out_o.value)
            syms = [(o >> (10 * k)) & 0x3FF for k in range(8)]
            if not any(s >> 8 & 1 for s in syms):        # sym_t.k = 0: Data Stream word
                got.append((w, ("data", bytes(s & 0xFF for s in syms))))
        await FallingEdge(dut.clk)
    # the first expected event is the EIEOS that sets the alignment: the DUT finds it by its exact
    # pattern and does not report it as a parsed EIEOS
    exp = exp[1:]
    k = exp.index(("slip",))
    exp_after = [e for e in exp[k + 1:] if e[0] == "ts"]
    exp = exp[:k]
    slip_w = [i // 32 for i, a in marks if a == "slip"][0]
    got_after = [e for w, e in got if w > slip_w + 3 and e[0] == "ts"]   # a TS ends 2 words after its words
    got = [e for w, e in got if w <= slip_w + 3]
    assert got_after == exp_after, f"after the slip: {len(got_after)} TS, expected {len(exp_after)}: {got_after[:3]}"
    mism = next((i for i in range(min(len(got), len(exp))) if got[i] != exp[i]), None)
    assert got == exp, (f"{len(got)} events, {len(exp)} expected; first difference at {mism}: "
                        f"got {got[mism - 2:mism + 3] if mism is not None else got[len(exp):len(exp) + 3]} "
                        f"expected {exp[mism - 2:mism + 3] if mism is not None else exp[len(got):len(got) + 3]}")
    assert len(exp_after) >= 4
    kinds = {k[0] for k in exp}
    assert {"ts", "eieos", "sds", "skp", "data", "framing", "marker"} <= kinds
    dut._log.info("%d events checked (slip %d UIs)", len(exp), slip)


CASES = {
    "x4_precode": dict(lane=3, precode=True, os_flits=187, flit_words=8),
    "x1_noprecode": dict(lane=0, precode=False, os_flits=46, flit_words=32),
    "x16_precode": dict(lane=6, precode=True, os_flits=748, flit_words=2),
}


@pytest.mark.parametrize("name", list(CASES))
def test_rx64(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "9")) * 100 + len(name))
    run_cocotb(filelist="dv/test/mac_blocks/rx64.f", toplevel="p6_rx64_lane", test_module="dv.test.mac_blocks.test_rx64",
               testcase="rx64", expect_tests=1, extra_env={"RX64_CFG": json.dumps(c)})
