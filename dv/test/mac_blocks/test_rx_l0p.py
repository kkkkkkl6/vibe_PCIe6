"""L0p width changes (§4.2.6.7) through the whole receive path at 32 and 64 GT/s, x4 (tb_rx_l0p: p6_rx_lane with the SKP
drop and the elastic buffer, p6_rx_hs), from a partner up to 600 ppm faster or slower.

The streams come from the reference transmitters, with Lane skew up to 5 ns (Table 8-11) and random Lane order:
  smaller  in an Ordered Set slot the Lanes that go send an EIOS where the others send the SKP, then Electrical Idle
  larger   Lanes that come back send EIEOSQ and TS1 while the Data Stream goes on, a SKP in each slot, an SDS right before the
           SKP of the last slot, and carry the Data Stream after it. Their receivers start at any time (no RxValid before)
Checked: every flit, byte for byte and in order, none cut; the width; one EIOS for each Lane that goes; no Framing Error, no
L0p error, deskew never lost.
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
from dv.test.mac_blocks.test_rx_hs import OS_FLITS, Lane
from dv.test.mac_blocks.test_rx_ppm import spread

NL = 4


class Link:
    """The Lanes' streams, built slot by slot. idle: spans of Electrical Idle, in UI."""

    def __init__(self, rate: int, rng: random.Random):
        self.rate, self.rng, self.width = rate, rng, NL
        self.lanes = [Lane(rate, n, False, rng) for n in range(NL)]
        top = 20 if rate == 32 else 40
        self.skew = [rng.randrange(top + 1) * self.lanes[0].sym for _ in range(NL)]
        self.idle: list[list[tuple[int, int]]] = [[] for _ in range(NL)]
        self.eios = [0] * NL
        self.sent: list[bytes] = []
        self.changes: list[tuple[int, str, int]] = []                 # UI, "dn" or "up", new width (log2)
        for ln, s in zip(self.lanes, self.skew):
            ln.noise(40)
            ln.out += [rng.randrange(2) for _ in range(s)]
        self.blocks = 0                                               # sent by the Lanes that come back
        for _ in range(3):
            self.each(range(NL), Lane.eieosq)
            for k in range(32):
                self.each(range(NL), lambda ln, k=k: ln.ts(k))
        self.each(range(NL), Lane.sds)
        self.each(range(NL), Lane.skp)

    def each(self, ns, f) -> None:
        for n in ns:
            f(self.lanes[n])

    def now(self) -> int:
        return len(self.lanes[0].out) - self.skew[0]

    def fill_idle(self, ns) -> None:
        for n in ns:
            ln = self.lanes[n]
            p, q = len(ln.out), self.now() + self.skew[n]
            assert q >= p
            ln.out += [self.rng.randrange(2) for _ in range(q - p)]
            if self.idle[n] and self.idle[n][-1][1] == p:
                self.idle[n][-1] = (self.idle[n][-1][0], q)
            else:
                self.idle[n].append((p, q))

    def flits(self) -> None:
        w = self.width
        for _ in range(OS_FLITS[self.rate][w]):
            f = self.rng.randbytes(256)
            self.sent.append(f)
            for n in range(w):
                self.lanes[n].tx.send_data(f[n::w])

    def interval(self, back=(), last=False) -> None:
        """The Data Stream up to the next slot; the Lanes `back` train meanwhile."""
        self.flits()
        for n in back:
            ln = self.lanes[n]
            end = self.now() + self.skew[n]
            blk, sds = (130, 1) if self.rate == 32 else (64, 2)       # UI of a Block; Blocks of LaneTx.send_sds
            k = 0
            while len(ln.out) < end:
                left = (end - len(ln.out)) // blk
                if last and left == sds:
                    ln.sds()
                elif k % 32 == 0 and left > 4:
                    ln.eieosq()
                    ln.ts(k)
                    k += 1
                else:
                    ln.ts(k)
                    k += 1
            assert len(ln.out) == end

    def slot(self, control: bool, back=(), go=()) -> None:
        for n in go:
            self.lanes[n].tx.send_eios()
            self.eios[n] += 1
        self.each([n for n in range(self.width) if n not in go] + list(back), lambda ln: ln.skp(control))

    def build(self, rounds: int) -> None:
        control = False
        for _ in range(rounds):
            if self.width > 1 and (self.width == NL or self.rng.random() < 0.4):
                new = self.rng.choice([w for w in (1, 2) if w < self.width])
                self.interval()
                go = range(new, self.width)
                self.changes.append((self.now(), "dn", new.bit_length() - 1))
                self.slot(control, go=go)
                control = not control
                self.width = new
            else:
                new = self.rng.choice([w for w in (2, 4) if w > self.width])
                back = range(self.width, new)
                for _ in range(self.rng.randint(0, 2)):               # stay narrow for some time
                    self.interval()
                    self.slot(control)
                    control = not control
                self.fill_idle(range(self.width, NL))
                self.changes.append((self.now(), "up", new.bit_length() - 1))
                n = self.rng.randint(1, 3)                            # slots up to the change
                for k in range(n):
                    self.interval(back, k == n - 1)
                    self.slot(control or k == n - 1, back)            # the first SKP of the wider Link is a Control SKP
                    control = not control
                self.width = new
        self.interval()
        for n in range(self.width):
            self.lanes[n].tx.send_eios()
            self.eios[n] += 1
        self.each(range(self.width), lambda ln: ln.out.extend([1] * 32 * ln.sym))
        self.fill_idle(range(self.width, NL))


@cocotb.test()
async def rx_l0p(dut):
    cfg = json.loads(os.environ["RX_L0P_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    rate = cfg["rate"]
    link = Link(rate, rng)
    link.build(cfg["rounds"])
    w = 1 if rate == 32 else 2
    n = 64 // w
    phys = rng.sample(range(NL), NL)                                  # phys[logical Lane]
    total = max(len(ln.out) for ln in link.lanes) // n + 1
    words, idle = [], []
    for k, ln in enumerate(link.lanes):
        s = ln.out + [1] * (-len(ln.out) % n)
        words.append([spread(sum(x << w * j for j, x in enumerate(s[i:i + n]))) for i in range(0, len(s), n)])
        quiet = set()
        for a, z in link.idle[k]:                                     # whole words; the receiver needs some time after it
            quiet |= set(range(-(-a // n), z // n + rng.randrange(40)))
        quiet |= set(range(len(words[-1]), total + 60))
        idle.append(quiet)

    dut.rst_n.value = 0
    dut.rx_data.value, dut.rx_idle.value = 0, (1 << NL) - 1
    dut.r64_i.value, dut.wlog2_i.value = int(rate == 64), 2
    dut.logical_i.value = sum(k << 4 * p for k, p in enumerate(phys))
    dut.dn_ok_i.value = dut.up_ok_i.value = dut.dn_wl_i.value = dut.up_wl_i.value = 0
    Clock(dut.clk, 10_000, unit="ps").start()
    Clock(dut.rx_clk, 10_000 - cfg["ppm"] // 100, unit="ps").start()
    await Timer(100, unit="ns")
    dut.rst_n.value = 1
    got: list[bytes] = []
    ev = dict(l0p_err=0, misalign=0, cut=0, framing=0)
    eios = [0] * NL

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(dut.flit_valid_o.value):
                got.append(int(dut.flit_o.value).to_bytes(256, "little"))
            ev["l0p_err"] += int(dut.l0p_err_o.value)
            ev["misalign"] += int(dut.misalign_o.value)
            ev["cut"] += int(dut.cut_o.value)
            ev["framing"] += int(dut.framing_err_o.value) != 0
            e = int(dut.eios_o.value)
            for k in range(NL):
                eios[k] += e >> phys[k] & 1

    cocotb.start_soon(watch())
    todo, width = list(link.changes), []
    asked = None
    for i in range(total + 60):
        await FallingEdge(dut.rx_clk)
        data = sum(words[k][i] << 80 * phys[k] for k in range(NL) if i < len(words[k]))
        dut.rx_data.value, dut.rx_idle.value = data, sum(1 << phys[k] for k in range(NL) if i in idle[k])
        # the LTSSM side (p6_l0p): the new width is agreed some time before the slot, and stays until it has come
        if asked is None and todo and i >= todo[0][0] // n - 60:
            _, what, wl = todo.pop(0)
            asked = what, wl
            getattr(dut, what + "_wl_i").value = wl
            getattr(dut, what + "_ok_i").value = 1
        elif asked and int(dut.wl_o.value) == asked[1]:
            getattr(dut, asked[0] + "_ok_i").value = 0
            width.append(asked[1])
            asked = None
    assert width == [c[2] for c in link.changes], (width, link.changes)
    if got != link.sent:
        i = next((i for i, (a, b) in enumerate(zip(got, link.sent)) if a != b), min(len(got), len(link.sent)))
        raise AssertionError(f"{len(got)} flits out, {len(link.sent)} sent; first difference at {i}; {ev}, {link.changes}")
    assert not any(ev.values()), ev
    assert eios == link.eios, (eios, link.eios)
    dut._log.info("%d flits, widths (log2) %s, EIOS %s", len(got), width, eios)
    assert len(width) == cfg["rounds"]


@pytest.mark.parametrize("ppm", [-600, 0, 600])
@pytest.mark.parametrize("rate", [32, 64])
def test_rx_l0p(rate, ppm):
    c = dict(rate=rate, ppm=ppm, rounds=10, seed=int(os.environ.get("SEED", "4")) * 1000 + rate + ppm)
    run_cocotb("dv/test/mac_blocks/rx_l0p.f", "tb_rx_l0p", "dv.test.mac_blocks.test_rx_l0p", expect_tests=1,
               extra_env={"RX_L0P_CFG": json.dumps(c)})
