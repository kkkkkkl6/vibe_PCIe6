"""Block test of the 32 GT/s receive Lane (p6_rx32_lane with p6_scrambler).

The bit stream comes from the reference transmitter (refmodel/nrz32.py LaneTx), after a random number
of noise bits, so Block alignment must find the EIEOS at any bit offset. Words arrive with random gaps.
The expected events are written down while the stream is built. Checked, in order and nothing extra:
  * alignment on an exact EIEOS (§4.2.2.2.1); after a slip of 2 to 63 bits, realignment to an EIEOS that is
    not on the Block grid; Unaligned after an undefined Sync Header, a SKP without an end and Electrical
    Idle (nothing is reported until the next EIEOS)
  * TS1 / TS2: symbols 1-9; a TS1 with wrong parity and a TS with a wrong identifier in symbols 10-13 are
    dropped; precoding on and off
  * EIEOS, EIOS, SDS and SKP events; Standard and Control SKP of 8, 12, 16, 20 and 24 symbols (§4.2.8.2)
  * Data Stream: SDS + Control SKP start it (SDS + Standard SKP do not); every data byte; an Ordered Set
    slot after exactly os_flits flits; EIEOS or EIOS in a slot ends it; Framing Errors (§4.2.2.3.4): data in a
    slot, an Ordered Set outside a slot, an undefined Sync Header, an unknown Ordered Set in a slot
  * TS ignored after recover_i until the next EIEOS
  * aligned_o low in Electrical Idle; stream_o low right after an EIEOS, an EIOS or a Framing Error
  * an EIOS whose end is cut off is reported all the same (§4.2.5.3: symbols 0-3)
  * deskew outputs: nothing for a SKP, the marker only on the first Block after an EIEOS or a pair, its stamp the
    arrival time of that Block in symbol times: a constant plus at most 3 words (gaps while it is in the bit buffer)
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
from refmodel.scrambler import Lfsr128b


class Stim:
    """The Lane's bits and the expected receiver events, built together."""

    def __init__(self, cfg):
        self.rng = random.Random(cfg["seed"])
        self.tx = nrz32.LaneTx(cfg["lane"], cfg["precode"])
        self.os_flits, self.flit_blks = cfg["os_flits"], cfg["flit_blks"]
        self.tx.bits = [self.rng.randrange(2) for _ in range(300 + cfg["offset"])]
        self.exp: list[tuple] = []
        self.marks: list[tuple[int, str]] = []
        self.mk = False                # the last Block (SKP not counted) is an EIEOS
        self.found = False             # the receiver is aligned

    @property
    def pos(self) -> int:
        return len(self.tx.bits)

    def flip(self, start: int, bit: int):
        self.tx.bits[start + bit] ^= 1

    def eieos(self):
        """Not aligned: found by the search, which reports the EIEOS but not its deskew word."""
        self.tx.send_eieos()
        self.exp.append(("eieos",))
        self.mk = self.found = True

    def mark(self):
        """A Block other than EIEOS and SKP starts here."""
        if self.mk and self.found:
            self.exp.append(("marker", self.pos))
        self.mk = False

    def eieosq(self):
        self.eieos()
        self.eieos()

    def ts(self, ts2=False, error=None, seen=True):
        body = nrz32.ts(ts2, self.rng.randbytes(9))
        self.mark()
        p = self.pos
        if error == "ident":
            body = body[:11] + bytes([body[11] ^ 0x10]) + body[12:]
        self.tx.send_ts(body)
        if error == "parity":          # TS1 only (Table 4-25; a TS2 has no parity bit)
            # Precoding turns one wrong bit into two (Figure 4-20): the last bit of symbol 5 is hit, so
            # that only one of them is in symbols 6-9, which the parity covers.
            self.flip(p, 2 + 8 * 5 + 7 if self.tx.precode else 2 + 8 * 6 + self.rng.randrange(32))
        if error == "sync":
            self.flip(p, 1)
            self.found = False
        if seen and self.found and error is None:
            self.exp.append(("ts", int(ts2), body[1:10]))

    def skp(self, control=False, n=3):
        self.tx.send_skp(control, n)
        self.exp.append(("skp",))

    def sds(self):
        self.mark()
        self.tx.send_sds()
        self.exp.append(("sds",))

    def data(self, blocks: int):
        for _ in range(blocks):
            d = self.rng.randbytes(16)
            self.tx.send_data(d)
            self.exp += [("data", d[:8]), ("data", d[8:])]

    def start_stream(self):
        self.sds()
        self.skp(True)

    def slot_run(self):
        self.data(self.os_flits * self.flit_blks)


def build(cfg) -> Stim:
    st = Stim(cfg)
    rng = st.rng
    # training: TS1 / TS2, errors, SKPs of every length
    st.eieosq()
    for k in range(40):
        st.ts(k % 5 == 2, error={8: "parity", 12: "ident", 21: "parity"}.get(k))
        if k % 6 == 5:
            st.skp(False, 1 + k // 6 % 5)
    st.eieosq()
    for n in (1, 2, 3, 4, 5):
        st.skp(n % 2 == 0, n)
        st.ts()
    # SDS then a Standard SKP is no Data Stream: TS go on being reported
    st.sds()
    st.skp(False)
    st.ts(True)
    # a Data Stream over three slots, ended by an EIEOSQ
    st.start_stream()
    for k in range(3):
        st.slot_run()
        if k < 2:
            st.skp(k == 1, 2 + k)
    st.eieosq()
    st.skp()
    for _ in range(3):
        st.ts()
    # data in the slot: Framing Error; then TS are ignored after recover_i until an EIEOS
    st.start_stream()
    st.slot_run()
    st.tx.send_data(rng.randbytes(16))
    st.exp.append(("framing",))
    st.marks.append((st.pos, "recover"))
    for _ in range(3):
        st.ts(seen=False)
    st.eieosq()
    st.ts()
    # an Ordered Set outside a slot
    st.start_stream()
    st.data(st.os_flits * st.flit_blks - 1)
    st.exp.append(("framing",))
    st.ts()
    # an undefined Sync Header in the stream: Framing Error and Unaligned
    st.start_stream()
    st.data(5)
    p = st.pos
    st.tx.send_data(rng.randbytes(16))
    st.flip(p, 0)
    st.exp.append(("framing",))
    st.found = False
    for _ in range(3):
        st.ts()
    st.eieosq()
    # an unknown Ordered Set in a slot
    st.start_stream()
    st.slot_run()
    st.tx._raw(bytes([0x55] * 16))
    st.exp.append(("framing",))
    st.ts()
    # a SKP without an end, outside and inside a Data Stream
    for inside in (False, True):
        if inside:
            st.start_stream()
            st.slot_run()
            st.exp.append(("framing",))
        st.tx._raw(bytes([C.SKP_32G] * 24), adv=False)
        st.found = False
        st.ts()
        st.eieosq()
        st.ts()
    # undefined Sync Header outside a stream
    st.ts(error="sync")
    st.ts()
    st.eieosq()
    st.ts()
    # slips with a defined Sync Header at the old grid: only the search can find the new one
    for slip in (2, 3, 9, 10, 31, 32, 33, 62, 63):
        st.tx.bits += [1, 0] + [1] * (slip - 2)
        st.found = False
        st.eieosq()
        for _ in range(3):
            st.ts()
    # an EIOS ends a Data Stream at its slot; Electrical Idle; a new start at another offset
    st.start_stream()
    st.slot_run()
    st.tx.send_eios()
    st.exp.append(("eios",))
    st.tx.bits += [0] * (-st.pos % 64)
    st.marks.append((st.pos, "idle"))
    st.tx.bits += [0] * (64 * 6)
    st.marks.append((st.pos, "active"))
    st.found = st.mk = False
    st.tx.bits += [rng.randrange(2) for _ in range(rng.randrange(64))]
    st.eieos()                          # the second EIEOS of the pair is lost: one alone is enough
    for _ in range(4):
        st.ts(True)
    st.eieosq()
    st.ts()
    return st


@cocotb.test()
async def rx32(dut):
    cfg = json.loads(os.environ["RX32_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    st = build(cfg)
    rng = random.Random(cfg["seed"] + 1)
    bits = st.tx.bits + [0] * (-st.pos % 64)
    words = [sum(b << k for k, b in enumerate(bits[i:i + 64])) for i in range(0, len(bits), 64)]
    at: dict[int, list[str]] = {}
    for p, a in st.marks:
        at.setdefault(p // 64, []).append(a)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.valid_i.value = 0
    dut.word_i.value = 0
    dut.idle_i.value = 0
    dut.precode_i.value = int(cfg["precode"])
    dut.seed_i.value = Lfsr128b(cfg["lane"]).seed
    dut.slot_blks_i.value = cfg["os_flits"] * cfg["flit_blks"]
    dut.recover_i.value = 0
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    got: list[tuple] = []
    arrival: list[int] = []        # clock of each word
    clock = 0
    w = idle = 0
    recover = drain = False
    was_idle = ended = False       # state of the clock before: Electrical Idle / an event that ends a stream
    tail = 12
    while w < len(words) or tail:
        send = w < len(words) and rng.random() >= cfg["gap"]
        if w >= len(words):
            tail -= 1
        if send:
            for a in at.get(w, ()):
                if a == "recover":
                    recover = True
                elif a == "idle" and not drain:   # the Block logic finishes before the idle detector sees it
                    drain, send = True, False
                    wait = 6
                elif a == "active":
                    idle = 0
            if drain:
                send = False
                wait -= 1
                if wait == 0:
                    drain, idle = False, 1
                    at[w].remove("idle")
        dut.valid_i.value = int(send)
        dut.word_i.value = words[w] if send else rng.getrandbits(64)
        dut.idle_i.value = idle
        dut.recover_i.value = int(recover)
        recover = False
        await Timer(100, unit="ps")
        if was_idle:
            assert not int(dut.aligned_o.value), "still aligned in Electrical Idle"
        if ended:
            assert not int(dut.stream_o.value), "Data Stream not ended by an EIEOS, EIOS or Framing Error"
        was_idle = bool(idle)
        ended = any(int(getattr(dut, s).value) for s in ("eieos_o", "eios_o", "framing_err_o"))
        if int(dut.framing_err_o.value):
            got.append(("framing",))
        if int(dut.out_valid_o.value) and int(dut.out_marker_o.value):
            got.append(("marker", int(dut.out_stamp_o.value)))
        for name in ("eieos", "eios", "sds", "skp"):
            if int(getattr(dut, f"{name}_o").value):
                got.append((name,))
        if int(dut.skp_o.value):
            assert not int(dut.out_valid_o.value), "a SKP goes to the deskew logic"
        if int(dut.ts_valid_o.value):
            t = int(dut.ts_o.value)
            got.append(("ts", t >> 72, (t & ((1 << 72) - 1)).to_bytes(9, "little")))
        if int(dut.out_valid_o.value):
            o = int(dut.out_o.value)
            syms = [(o >> (10 * k)) & 0x3FF for k in range(8)]
            assert len({s >> 8 for s in syms}) == 1 and not syms[0] >> 9
            if not syms[0] >> 8:
                got.append(("data", bytes(s & 0xFF for s in syms)))
        await FallingEdge(dut.clk)
        if send:
            arrival.append(clock)
        clock += 1
        w += send
    late = []
    for i, (g, e) in enumerate(zip(got, st.exp)):
        if g[0] == e[0] == "marker":
            late.append((g[1] - 8 * arrival[e[1] // 64] - e[1] % 64 // 8) % 2048)
            got[i] = e
    base = min(late, key=lambda x: max((y - x) % 2048 for y in late))
    assert max((x - base) % 2048 for x in late) <= (24 if cfg["gap"] else 0), late
    mism = next((i for i in range(min(len(got), len(st.exp))) if got[i] != st.exp[i]), None)
    k = min(len(got), len(st.exp)) if mism is None else mism
    assert got == st.exp, (f"{len(got)} events, {len(st.exp)} expected; first difference at {k}: "
                           f"got {got[max(0, k - 2):k + 3]} expected {st.exp[max(0, k - 2):k + 3]}")
    assert {e[0] for e in got} == {"ts", "eieos", "eios", "sds", "skp", "data", "framing", "marker"}
    dut._log.info("%d events checked", len(got))


@cocotb.test()
async def eios_cut(dut):
    """An EIOS without its last 4 symbols (p6_rx_skp_drop), then nothing: one eios_o, at every bit position."""
    rng = random.Random(int(os.environ.get("SEED", "9")))
    Clock(dut.clk, 2, unit="ns").start()
    for n in ("valid_i", "word_i", "idle_i", "precode_i", "recover_i", "rst_n"):
        getattr(dut, n).value = 0
    dut.seed_i.value = Lfsr128b(0).seed
    dut.slot_blks_i.value = 23 * 16
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    for offset in range(64):
        tx = nrz32.LaneTx(0, False)
        tx.bits = [rng.randrange(2) for _ in range(offset)]
        tx.send_eieos()
        tx.send_eieos()
        tx.send_ts(nrz32.ts(False, bytes(9)))
        tx.send_eios()
        del tx.bits[-32:]
        bits = tx.bits + [rng.randrange(2) for _ in range(-len(tx.bits) % 64)]
        seen = 0
        for w in range(len(bits) // 64 + 4):
            dut.idle_i.value = 0
            dut.valid_i.value = int(64 * w < len(bits))
            dut.word_i.value = sum(b << k for k, b in enumerate(bits[64 * w:64 * w + 64]))
            await Timer(100, unit="ps")
            seen += int(dut.eios_o.value)
            await FallingEdge(dut.clk)
        assert seen == 1, f"offset {offset}: {seen} EIOS"
        dut.valid_i.value, dut.idle_i.value = 0, 1
        await FallingEdge(dut.clk)
    # an EIOS right behind the EIEOS, Electrical Idle right behind it; the last Block before that Idle was an EIOS too
    for offset in range(64):
        for whole in (True, False):
            tx = nrz32.LaneTx(0, False)
            tx.bits = [rng.randrange(2) for _ in range(offset)]
            tx.send_eieos()
            tx.send_eios()
            if whole:
                tx.bits += [0] * 64                                      # both halves are taken before Electrical Idle
            else:
                del tx.bits[-32:]
            bits = tx.bits + [0] * (-len(tx.bits) % 64)
            seen = 0
            for w in range(len(bits) // 64 + 4):
                dut.valid_i.value = int(64 * w < len(bits))
                dut.idle_i.value = int(64 * w >= len(bits))
                dut.word_i.value = sum(b << k for k, b in enumerate(bits[64 * w:64 * w + 64]))
                await Timer(100, unit="ps")
                seen += int(dut.eios_o.value)
                await FallingEdge(dut.clk)
            assert seen == 1, f"offset {offset}, whole {whole}: {seen} EIOS"


CASES = {
    "x16": dict(lane=6, precode=True, os_flits=374, flit_blks=1, gap=0.0),
    "x4_gaps": dict(lane=3, precode=True, os_flits=93, flit_blks=4, gap=0.1),
    "x1": dict(lane=0, precode=False, os_flits=23, flit_blks=16, gap=0.02),
}


@pytest.mark.parametrize("offset", [0, 1, 37, 63])
@pytest.mark.parametrize("name", list(CASES))
def test_rx32(name, offset):
    c = dict(CASES[name], offset=offset, seed=int(os.environ.get("SEED", "9")) * 1000 + offset * 10 + len(name))
    run_cocotb(filelist="dv/test/mac_blocks/rx32.f", toplevel="p6_rx32_lane", test_module="dv.test.mac_blocks.test_rx32",
               testcase=r"\.rx32$", expect_tests=1, build_name=f"p6_rx32_lane_{name}", extra_env={"RX32_CFG": json.dumps(c)})


def test_rx32_eios_cut():
    run_cocotb(filelist="dv/test/mac_blocks/rx32.f", toplevel="p6_rx32_lane", test_module="dv.test.mac_blocks.test_rx32",
               testcase="eios_cut", expect_tests=1, build_name="p6_rx32_lane_eios")
