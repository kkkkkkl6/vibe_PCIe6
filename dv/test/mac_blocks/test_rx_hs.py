"""Block test of the Link's receive path at 32 and 64 GT/s (p6_rx_hs: Lane receivers, deskew, flits).

Each Lane's stream comes from the reference transmitters (refmodel/nrz32.py, refmodel/pam4.py), with its
own noise in front, its own precoding setting and its own skew, up to 5 ns (LRX-SKEW, Table 8-11: 20
symbol times at 32 GT/s, 40 at 64 GT/s; one Lane with none and one with all of it). Lanes are connected
in a random order; x1 to x4 on a 4-Lane and x8, x16 on a 16-Lane receiver. Checked:
  * every flit byte for byte and in order over several Ordered Set slots (Table 4-21), nothing extra;
    IDLE Flits flagged; no flit cut
  * TS reach the right Lane output (the Lane number in the TS), exactly as many as the reference receiver
    accepts (at 64 GT/s a TS with a DC Balance symbol in both halves cannot be checked and is dropped,
    §4.2.5.1)
  * the skew of one Lane changes between two Data Streams: misalign_o, then aligned again on the next
    EIEOS, and the second stream is right
  * one Lane loses its stream in the middle of a flit (undefined Sync Header at 32 GT/s): the flit is
    dropped and reported (cut_o), no flit after it comes out, Framing Error on that Lane only
  * EIOS on every configured Lane
  * one Lane misses the first EIEOS of the first group (as when its Receiver locks late): deskew is right
    from this group on, no misalign_o before the first flit
With own_clocks the words come as behind the elastic buffers of recovered clocks. The first word of each Lane comes up to
30 clocks after the others (the arrival time, not the number of words, tells the skew), and now and then there is a clock
without a word (partner 0.5 % slower), at another time on each Lane. The skew is up to 88 symbol times, and a gap adds one
word: p6_rx_hs allows 96. In a clock without a word, word_i shows
  own_clocks = 1   the next word already, as the elastic buffer does
  own_clocks = 2   anything: the receivers may look at it only with valid_i. More gaps, to meet every kind of word
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer

from dv.common.runner import run_cocotb
from dv.vip.link.flitlink import IDLE_FLIT
from refmodel import nrz32, pam4

# Table 4-21, common clock
OS_FLITS = {32: {16: 374, 8: 187, 4: 93, 2: 46, 1: 23}, 64: {16: 748, 8: 374, 4: 187, 2: 93, 1: 46}}


class Lane:
    """One Lane's stream. Units: bits at 32 GT/s, levels at 64 GT/s; a symbol is 8 bits or 4 levels."""

    def __init__(self, rate, num, precode, rng):
        self.rate, self.num, self.rng = rate, num, rng
        self.tx = nrz32.LaneTx(num, precode) if rate == 32 else pam4.LaneTx(num, precode)
        self.out = self.tx.bits if rate == 32 else self.tx.levels
        self.sym = 8 if rate == 32 else 4
        self.n_ts = 0                    # TS the reference receiver accepts
        self.ref = pam4.LaneRx(num, precode) if rate == 64 else None

    def noise(self, symbols):
        self.out += [self.rng.randrange(2 if self.rate == 32 else 4) for _ in range(symbols * self.sym)]

    def eieosq(self, n=None):
        for _ in range(n or (2 if self.rate == 32 else 1)):
            n0 = len(self.out)
            self.tx.send_eieos()
            if self.ref:
                self.ref.hold(self.out[n0:])
                self.ref.reseed()

    def ts(self, k):
        if self.rate == 32:
            self.tx.send_ts(nrz32.ts(False, bytes([7, self.num]) + bytes([k & 0xFF]) + self.rng.randbytes(6)))
            self.n_ts += 1
        else:
            n0 = len(self.out)
            self.tx.send_ts(pam4.ts_half("ts_1b1b", ts_id=pam4.C.TS1_ID_1B, sym1=7, sym2=self.num, sym3=k & 0xFF,
                                         sym4=self.rng.randrange(256), link_speeds=0b10111, training_ctrl=0))
            sym, _, dcf = self.ref.ts(self.out[n0:])
            self.n_ts += any(pam4.ts_half_valid(sym, h, dcf[h]) for h in (0, 1))

    def skp(self, control=True):
        n0 = len(self.out)
        if self.rate == 32:
            self.tx.send_skp(control)
        else:
            self.tx.send_skp()
            self.ref.hold(self.out[n0:])

    def sds(self):
        n0 = len(self.out)
        self.tx.send_sds()
        if self.ref:
            self.ref.os_raw(self.out[n0:])

    def words(self):
        n = 64 if self.rate == 32 else 32
        w = 1 if self.rate == 32 else 2
        s = self.out + [0] * (-len(self.out) % n)
        return [sum(x << (w * k) for k, x in enumerate(s[i:i + n])) for i in range(0, len(s), n)]


@cocotb.test()
async def rx_hs(dut):
    cfg = json.loads(os.environ["RX_HS_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    rate, width, NL = cfg["rate"], cfg["width"], cfg["nl"]
    phys = rng.sample(range(NL), width)                    # phys[logical Lane]
    lanes = [Lane(rate, n, rng.random() < 0.5, rng) for n in range(width)]
    top = 20 if rate == 32 else 40
    if cfg.get("own_clocks", 0):                            # with the word that a gap adds: the 96 of p6_rx_hs
        top = 88
    skew = [rng.randrange(top + 1) for _ in range(width)]
    if width > 1:
        skew[0], skew[1] = 0, top
        rng.shuffle(skew)
    own = int(cfg.get("own_clocks", 0) > 0)
    lead = 40 + rng.randrange(8) + 8 * 30 * own
    for ln, s in zip(lanes, skew):
        ln.noise(lead + s)
    sent: list[bytes] = []
    idle = 0

    def all_(f):
        for ln in lanes:
            f(ln)

    def train(first=None):
        for j in range(3):
            all_(lambda ln: ln.eieosq(first if j == 0 else None))
            for k in range(32):
                all_(lambda ln: ln.ts(k))

    rcvrcfg, rcvrlock = [], []                             # words from which on shift_ok_i is 0 / 1

    def now(d):                                            # on the Lane without skew, which is the first one
        return min(len(ln.out) for ln in lanes) // (64 if rate == 32 else 32) + d

    def start():
        rcvrcfg.append(now(-12))
        all_(Lane.sds)
        all_(Lane.skp)

    def flits(n, keep=True):
        nonlocal idle
        for _ in range(n):
            f = IDLE_FLIT if rng.random() < 0.3 else rng.randbytes(256)
            for ln in lanes:
                ln.tx.send_data(f[ln.num::width])
            if keep:
                sent.append(f)
                idle += f == IDLE_FLIT

    n_os = OS_FLITS[rate][width]
    late = lanes[rng.randrange(width)]                     # hit in its first EIEOS (32 GT/s: 2, 64 GT/s: 4)
    p = len(late.out)
    train(first=2 if rate == 32 else 4)
    late.out[p + 20] ^= 1
    start()
    for k in range(3):
        flits(n_os)
        if k < 2:
            all_(lambda ln: ln.skp(k % 2 == 1))
    all_(Lane.eieosq)                                      # ends the first stream
    rcvrlock.append(now(0))
    all_(lambda ln: ln.skp(False))
    slip_lane = None
    if width > 1:                                          # one Lane with no skew falls back by half of it
        slip_lane = skew.index(0)
        lanes[slip_lane].noise(top // 2)
    train()
    start()
    flits(n_os)
    n_break = None
    if rate == 32:                                         # one Lane: undefined Sync Header inside a flit
        all_(lambda ln: ln.skp(False))
        flits(5)
        bad = rng.randrange(width)
        p = len(lanes[bad].out)
        flits(1, keep=False)
        blk = rng.randrange(1, 16 // width) if width < 16 else 0   # x16: a flit is one Block, nothing to cut
        lanes[bad].out[p + 130 * blk] = lanes[bad].out[p + 130 * blk + 1]
        n_break = len(sent)
        flits(10, keep=False)
        rcvrlock.append(now(0))
        train()
        start()
        flits(n_os)
    all_(lambda ln: ln.tx.send_eios())
    for ln in lanes:                                       # not random: bytes that look like a TS0 pass its parity in 1 of 16
        ln.out += [1] * (8 * 8 * ln.sym)

    words = [ln.words() for ln in lanes]
    total = max(len(w) for w in words)
    start_at = [rng.randrange(31) * own for _ in words]                # the words before it are lost
    period = 47 if cfg.get("own_clocks", 0) == 2 else 200
    gap_at = [rng.randrange(period) for _ in words]
    at = [0] * width                                                   # next word of each Lane
    if own:
        total += total // (period - 10)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.rst_n.value = 0
    dut.rate64_i.value = int(rate == 64)
    for s in ("valid_i", "word_i", "recover_i", "clear_i"):
        getattr(dut, s).value = 0
    mask = sum(1 << p for p in phys)
    dut.idle_i.value = ((1 << NL) - 1) & ~mask
    dut.precode_i.value = sum(1 << phys[n] for n in range(width) if lanes[n].tx.precode)
    dut.mask_i.value = mask
    dut.logical_i.value = sum(n << (4 * phys[n]) for n in range(width))
    dut.wlog2_i.value = width.bit_length() - 1
    dut.shift_ok_i.value = 1
    dut.idle_tail_i.value = int.from_bytes(IDLE_FLIT[242:], "little")
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1

    got: list[bytes] = []
    ev = dict(idle=0, bad=0, cut=0, mis=0)
    early_mis = []
    framing, eios, ts_n = [0] * NL, [0] * NL, [0] * NL

    async def watch():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.flit_valid_o.value):
                if not got:
                    early_mis.append(ev["mis"])
                got.append(int(dut.flit_o.value).to_bytes(256, "little"))
            for k, s in (("idle", "idle_flit_o"), ("bad", "bad_flit_o"), ("cut", "cut_o"), ("mis", "misalign_o")):
                ev[k] += int(getattr(dut, s).value)

    cocotb.start_soon(watch())
    for w in range(total + 40):
        v = x = 0
        for n in range(width):
            if own and w % period == gap_at[n]:
                nxt = words[n][at[n]] if at[n] < len(words[n]) else 0
                x |= (nxt if cfg["own_clocks"] == 1 else rng.getrandbits(64)) << (64 * phys[n])
                continue
            if at[n] < len(words[n]):
                v |= int(w >= start_at[n]) << phys[n]
                x |= words[n][at[n]] << (64 * phys[n])
            at[n] += 1
        dut.valid_i.value, dut.word_i.value = v, x
        sent_w = max(at)
        if sent_w in rcvrlock or sent_w in rcvrcfg:        # Recovery.RcvrLock: no Data Stream starts there
            dut.shift_ok_i.value = int(sent_w in rcvrlock)
        await Timer(100, unit="ps")
        tv, fe, ei = int(dut.ts_valid_o.value), int(dut.framing_err_o.value), int(dut.eios_o.value)
        assert not tv & ~mask, "TS on a Lane that is not used"
        for n in range(width):
            p = phys[n]
            framing[n] += fe >> p & 1
            eios[n] += ei >> p & 1
            if tv >> p & 1:
                if rate == 32:
                    sym = (int(dut.ts32_o.value) >> (73 * p)) & ((1 << 72) - 1)
                else:
                    sym = (int(dut.ts64_o.value) >> (50 * p)) & ((1 << 48) - 1)
                assert sym & 0xFF == 7 and sym >> 8 & 0xFF == n, f"Lane {n}: TS symbols {sym:x}"
                ts_n[n] += 1
        await FallingEdge(dut.clk)

    if got != sent:
        i = next((i for i, (a, b) in enumerate(zip(got, sent)) if a != b), min(len(got), len(sent)))
        raise AssertionError(f"{len(got)} flits out, {len(sent)} sent; first difference at {i}, skew {skew}, {ev}")
    assert int(dut.deskew_ok_o.value) == 1
    assert early_mis == [0], "deskew was wrong at first"
    assert ev["idle"] == idle and ev["bad"] == len(sent) - idle, f"{ev}, {idle} IDLE Flits sent"
    exp_ts = [ln.n_ts for ln in lanes] + [0] * (NL - width)
    assert ts_n == exp_ts and min(exp_ts[:width]) > 100, f"TS received per Lane: {ts_n}, expected {exp_ts}"
    assert eios == [1] * width + [0] * (NL - width), f"EIOS {eios}"
    if width > 1:
        assert ev["mis"] >= 1, "the skew change was not noticed"
    if n_break is None:
        assert ev["cut"] == 0 and framing == [0] * NL, f"{ev}, Framing Errors {framing}"
    else:
        assert ev["cut"] == (width < 16), f"{ev['cut']} flits cut"
        assert framing[bad] >= 1, f"Framing Errors {framing}, Lane {bad} was broken"
    dut._log.info("%d flits checked, skew %s, %s", len(got), skew, ev)


@pytest.mark.parametrize("width, own_clocks", [*((w, k) for k in (0, 1) for w in (16, 8, 4, 2, 1)), (16, 2), (4, 2)])
@pytest.mark.parametrize("rate", [32, 64])
def test_rx_hs(rate, width, own_clocks):
    nl = 16 if width > 4 else 4
    c = dict(rate=rate, width=width, nl=nl, own_clocks=own_clocks, seed=int(os.environ.get("SEED", "9")) * 1000 + rate * 10 + width)
    run_cocotb(filelist="dv/test/mac_blocks/rx_hs.f", toplevel="p6_rx_hs", parameters={"NL": nl},
               test_module="dv.test.mac_blocks.test_rx_hs", testcase="rx_hs", expect_tests=1,
               build_name=f"p6_rx_hs_{nl}", extra_env={"RX_HS_CFG": json.dumps(c)})
