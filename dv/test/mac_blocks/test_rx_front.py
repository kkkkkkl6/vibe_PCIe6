"""Block tests of the MAC receive front end, every output every cycle against a Python model:

  p6_rx_align     comma lock on raw bits (§4.2.1.1): random 8b/10b streams at a random bit offset,
                  Electrical Idle words, unlock requests, polarity changes, lost bits; and TS1 streams after a
                  false comma at each of the 10 bit positions (RTL and the VIP's LaneRx)
  p6_rx_lane      arrival stamps (two lanes, tb_rx_lane2.sv): the same TS1 stream starts at a different
                  random bit position on each lane; for every TS, the difference of the two stamps
                  must equal the difference of the real arrival times in symbol times (the deskew
                  logic relies on this, §4.2.5.12)
                  rx_lane_skp: in L0 one wrong bit makes a SKP out of the data symbol right behind a SKP Ordered Set
                  of 1 to 5 SKP: one wrong symbol, the others keep their place (§4.2.1.1.3)
  p6_rx_ts_parse  TS1 / TS2 recognition (§4.2.5.1, Tables 4-25/4-26) and inverted identifiers
                  (§4.2.5.5): random mixes of good, inverted, damaged TSs and other words

The models are written from the spec and the block's documented behavior (docs/design/mac_arch.md),
not from the RTL."""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from dv.common.runner import run_cocotb
from dv.vip.link.codec import COM, EIOS, ENC, K, PAD, SKP, TS1_ID, TS2_ID
from dv.vip.link.lane import LaneRx, LaneTx

COMMAS = (0b1111100, 0b0000011)  # bits a..g of K28.5 with RD- / RD+ (bit 0 = a)
M80 = (1 << 80) - 1


# =============================================================================== p6_rx_align
class AlignModel:
    def __init__(self):
        self.prev, self.locked, self.off = 0, False, 0
        self.stray = None   # bit position (mod 10) of a comma that is not at a symbol boundary

    def clock(self, valid, idle, bits, invert, unlock):
        """One PCLK; returns (valid_o, code_o) for the next cycle."""
        out = (0, None)
        old_locked = self.locked
        if unlock:
            self.locked = False
        if unlock or not old_locked:
            self.stray = None
        if valid:
            cur = (~bits & M80) if invert else bits
            cat = (cur << 80) | self.prev
            self.prev = cur
            if idle:
                self.locked = False
            elif old_locked and not unlock:
                pos = [(k - self.off) % 10 for k in range(80) if (cat >> k) & 0x7F in COMMAS]
                if 0 in pos:
                    self.stray = None
                elif pos and pos[0] == self.stray:      # the second in a row: the lock was wrong
                    self.locked = False
                    return out
                elif pos:
                    self.stray = pos[0]
                out = (1, (cat >> self.off) & M80)
            elif not unlock:            # no new lock in the clock of the request: locked_o shows the loss (DE-3)
                for k in range(80):
                    if (cat >> k) & 0x7F in COMMAS:
                        self.locked, self.off = True, k
                        out = (1, (cat >> k) & M80)
                        break
        return out


def _bitstream(rng: random.Random, nwords: int) -> list[int]:
    """80-bit words of a random 8b/10b symbol stream with COMs, shifted by a random bit offset."""
    tx = LaneTx()
    bits, nb = rng.getrandbits(rng.randrange(1, 80)), 0
    nb = bits.bit_length()
    words = []
    while len(words) < nwords:
        sym = COM if rng.random() < 0.1 else rng.choice([rng.randrange(256), rng.randrange(256), SKP, PAD])
        bits |= tx.encode(sym) << nb
        nb += 10
        if nb > 20 and rng.random() < 0.002:   # some bits are lost: every symbol after it is at a new position
            n = rng.randrange(1, 10)
            bits, nb = bits >> n, nb - n
        while nb >= 80:
            words.append(bits & M80)
            bits >>= 80
            nb -= 80
    return words


@cocotb.test()
async def rx_align_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("valid_i", "idle_i", "bits_i", "invert_i", "unlock_i"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    m = AlignModel()
    words = _bitstream(rng, 4000)
    exp = (0, None)
    compared = 0
    for w in words:
        await FallingEdge(dut.clk)
        # the outputs now show the result of the previous clock
        assert int(dut.valid_o.value) == exp[0], f"valid_o after word {compared}"
        if exp[0]:
            assert int(dut.code_o.value) == exp[1], f"code_o after word {compared}"
        assert int(dut.locked_o.value) == int(m.locked)
        valid = int(rng.random() < 0.8)
        idle = int(rng.random() < 0.03)
        inv = int(rng.random() < 0.02) if m.locked else int(dut.invert_i.value)
        unlock = int(rng.random() < 0.02)
        word = rng.getrandbits(80) if rng.random() < 0.02 else w   # some garbage words
        dut.valid_i.value, dut.idle_i.value, dut.bits_i.value = valid, idle, word
        dut.invert_i.value, dut.unlock_i.value = inv, unlock
        exp = m.clock(valid, idle, word, inv, unlock)
        compared += 1
    assert compared == len(words)


@cocotb.test()
async def rx_align_eios(dut):
    """EIOS (Table 4-31) after a TS1 stream at every bit position, both disparities: found when the COM and at least two
    of the three IDL are right (§4.2.5.3), also when it ends in a word that is partly idle. Never in other symbols."""
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("valid_i", "idle_i", "bits_i", "invert_i", "unlock_i"):
        getattr(dut, s).value = 0
    found = {0: 0, 1: 0, 2: 0}
    for k in range(240):
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        tx, pos, inv = LaneTx(), k % 80, rng.random() < 0.5
        bits, nb = 0, pos
        for sym in [COM, PAD, PAD, 0, 2, 0] + [TS1_ID] * 10 + [rng.randrange(256) for _ in range(rng.randint(20, 41))]:
            bits |= tx.encode(sym) << nb
            nb += 10
        os_ = [tx.encode(s) for s in EIOS]
        bad = k // 80
        for i in rng.sample([1, 2, 3], bad):
            os_[i] ^= 1 << rng.randrange(10)
        for c in os_:
            bits |= c << nb
            nb += 10
        words = [bits >> 80 * i & M80 for i in range(-(-nb // 80))]
        n = 0
        for i, w in enumerate(words + [0, 0]):
            dut.valid_i.value, dut.bits_i.value = 1, (w ^ M80) if inv else w
            dut.invert_i.value, dut.idle_i.value = int(inv), int(i >= len(words))
            await FallingEdge(dut.clk)
            n += int(dut.eios_o.value)
            assert not int(dut.eios_o.value) or i >= len(words) - 2, "EIOS found too early"
        dut.valid_i.value = 0
        await FallingEdge(dut.clk)
        n += int(dut.eios_o.value)
        assert n == (bad < 2), f"bit position {pos}, {bad} bad IDL: EIOS found {n} times"
        found[bad] += n
    assert found == {0: 80, 1: 80, 2: 0}


def _false_lock_words(pos: int, invert: bool, link: int, ctrl: int, n_ts: int = 12) -> list[int]:
    """One false comma `pos` bits before a symbol boundary of the TS1 stream that follows."""
    tx = LaneTx()
    bits, nb = 0, 0
    for sym in (COM, TS1_ID, TS1_ID):                        # valid symbols, then `pos` more alternating bits
        bits |= tx.encode(sym) << nb
        nb += 10
    bits |= (0b0101010101 & ((1 << pos) - 1)) << nb
    nb += pos
    ident = TS1_ID
    for _ in range(n_ts):
        for sym in [COM, link, PAD, 0, 0x2F, ctrl] + [ident] * 10:
            code = tx.encode(sym)
            bits |= (code ^ 0x3FF if invert else code) << nb
            nb += 10
    return [(bits >> (80 * i)) & M80 for i in range(nb // 80)]


@cocotb.test()
async def rx_align_false_lock(dut):
    """After a false comma the lock must move to the real symbol boundary, whatever the bit position."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    silent = 0
    for invert in (False, True):
        for link, ctrl in ((PAD, 0x80), (PAD, 0), (1, 0)):
            for pos in range(10):
                for s in ("valid_i", "idle_i", "bits_i", "invert_i", "unlock_i"):
                    getattr(dut, s).value = 0
                dut.rst_n.value = 0
                await ClockCycles(dut.clk, 2)
                dut.rst_n.value = 1
                words = _false_lock_words(pos, invert, link, ctrl)
                got = []
                for w in words:
                    await FallingEdge(dut.clk)
                    if int(dut.valid_o.value):
                        got.append(int(dut.code_o.value))
                    dut.valid_i.value, dut.bits_i.value = 1, w
                tail = got[-8:]
                coms = [j for w in tail for j in range(8) if (w >> (10 * j)) & 0x7F in COMMAS]
                assert len(tail) == 8 and len(coms) == 4, f"no lock: position {pos}, inverted {invert}: {coms}"
                # the VIP receiver has to do the same
                rx = LaneRx()
                syms = [s for w in words for s in rx.push(w, M80, 80)]
                assert syms[-64:].count(COM) == 4, f"VIP, no lock: position {pos}, inverted {invert}"
                silent += rx.code_errors == 0 and pos != 0
    assert silent, "no case where the wrong position decodes without a code error"


# =============================================================================== p6_rx_ts_parse
INV = {TS1_ID: 0xB5, TS2_ID: 0xBA}  # D21.5 / D26.5: what an inverted lane decodes (§4.2.5.5)


def sym_val(s: int, err: int = 0) -> int:
    """sym_t = {err, k, d}: bit 9 err, bit 8 k, bits 7:0 data."""
    return (err << 9) | (s & 0x1FF)


def pack_word(syms: list[int]) -> int:
    return sum(s << (10 * i) for i, s in enumerate(syms))


def ts_words(rng: random.Random, kind: int, link, lane, inverted=False) -> tuple[list[int], list[int], dict]:
    ident = TS1_ID if kind == 1 else TS2_ID
    if inverted:
        ident = INV[ident]
    rate, ctrl, nfts, s6 = rng.randrange(256), rng.randrange(256), rng.randrange(256), ident
    if not inverted and rng.random() < 0.4:              # EQ TS1 / EQ TS2: bit 7 of symbol 6 is 1
        s6 = 0x80 | rng.randrange(128)
    w0 = [COM, PAD if link is None else link, PAD if lane is None else lane, nfts, rate, ctrl, s6, ident]
    w1 = [ident] * 8
    info = dict(ts2=int(kind == 2), link_pad=int(link is None), link=(PAD if link is None else link) & 0xFF,
                lane_pad=int(lane is None), lane=(PAD if lane is None else lane) & 0xFF, rate=rate, ctrl=ctrl, s6=s6)
    return [sym_val(s) for s in w0], [sym_val(s) for s in w1], info


def ts_value(i: dict) -> int:
    """ts_t packed: {ts0, eq_ts, req[4], eq[32], ts2, link_pad, link[7:0], lane_pad, lane[7:0], rate_id, ctrl}, with
    eq = {ec[2], rst_cnt, use_pre, preset[4], c[21], reject, precode, ext}. EQ TS1 / TS2 (Tables 4-25, 4-26):
    Transmitter Preset in symbol 6 bits 6:3, Transmitter Precode Request in bit 0."""
    s6 = i["s6"]
    eq = (1 << 71 | (s6 >> 3 & 15) << 59 | (s6 & 1) << 36) if s6 >> 7 else 0
    return eq | (i["ts2"] << 34) | (i["link_pad"] << 33) | (i["link"] << 25) | (i["lane_pad"] << 24) | \
           (i["lane"] << 16) | (i["rate"] << 8) | i["ctrl"]


@cocotb.test()
async def ts_parse_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.valid_i.value = 0
    dut.syms_i.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    # build a stream of (word, expected ts0, expected event after the next word)
    stream: list[tuple[int, int, tuple | None]] = []
    n_ts = n_pol = 0
    for _ in range(1500):
        r = rng.random()
        if r < 0.5:
            kind = rng.choice([1, 2])
            w0, w1, info = ts_words(rng, kind, rng.choice([None, rng.randrange(256)]),
                                    rng.choice([None, rng.randrange(256)]))
            bad = rng.random() < 0.2
            if bad:  # damage one symbol of the second word: not a TS
                k = rng.randrange(8)
                w1[k] = rng.choice([sym_val(rng.randrange(256)), sym_val(TS1_ID, err=1), sym_val(K | 0xBC)])
                bad = w1[k] != sym_val(w0[7] & 0xFF)
            stream.append((pack_word(w0), 1, None))
            stream.append((pack_word(w1), 0, None if bad else ("ts", ts_value(info))))
            n_ts += not bad
        elif r < 0.6:
            w0, w1, info = ts_words(rng, rng.choice([1, 2]), None, None, inverted=True)
            stream.append((pack_word(w0), 0, None))
            stream.append((pack_word(w1), 0, ("pol",)))
            n_pol += 1
        else:
            w = [sym_val(rng.randrange(256)) for _ in range(8)]
            stream.append((pack_word(w), 0, None))
    m = TsModel()
    seen_ts = seen_pol = 0
    for word, _, _ in stream:
        await FallingEdge(dut.clk)
        dut.valid_i.value = 1
        dut.syms_i.value = word
        ts0, ev = m.word([(word >> (10 * i)) & 0x3FF for i in range(8)])
        await Timer(1, unit="ps")
        assert int(dut.ts0_o.value) == ts0, "ts0_o"
        await RisingEdge(dut.clk)
        await Timer(1, unit="ps")
        got_ts, got_pol = int(dut.ts_valid_o.value), int(dut.pol_o.value)
        if ev and ev[0] == "ts":
            assert got_ts == 1 and got_pol == 0 and int(dut.ts_o.value) == ev[1], "TS not reported or fields wrong"
            seen_ts += 1
        elif ev:
            assert got_pol == 1 and got_ts == 0, "inverted TS not reported"
            seen_pol += 1
        else:
            assert got_ts == 0 and got_pol == 0, "event without a TS"
    assert seen_ts >= n_ts and seen_pol >= n_pol > 0
    dut._log.info("compared %d words: %d TSs, %d inverted", len(stream), seen_ts, seen_pol)


class TsModel:
    """TS1/TS2 recognition from the spec: word 0 = COM, Link (PAD or D), Lane (PAD or D), N_FTS,
    rate ID, Training Control, symbol 6 (D), identifier; word 1 = 8 identifiers. An inverted lane
    shows D21.5 / D26.5 as identifiers (§4.2.5.5); for those only COM and identifiers count."""

    def __init__(self):
        self.pend = None   # (identifier, inverted, fields) of a pending first word

    @staticmethod
    def _d(s):
        return not s & 0x300            # no K, no error

    def word(self, w):
        ev = None
        if self.pend is not None:
            ident, inv, info = self.pend
            if all(self._d(s) and s & 0xFF == ident for s in w):
                ev = ("pol",) if inv else ("ts", ts_value(info))
        com = w[0] == (K | 0xBC)
        num_ok = lambda s: self._d(s) or s == PAD          # noqa: E731
        hdr = com and num_ok(w[1]) and num_ok(w[2]) and all(self._d(s) for s in w[3:8])
        ident = w[7] & 0xFF
        norm = ident in (TS1_ID, TS2_ID)
        inv = ident in (0xB5, 0xBA)
        ts0 = int(hdr and norm)
        self.pend = None
        if (hdr and norm) or (com and self._d(w[7]) and inv):
            info = dict(ts2=int(ident == TS2_ID), link_pad=w[1] >> 8 & 1, link=w[1] & 0xFF,
                        lane_pad=w[2] >> 8 & 1, lane=w[2] & 0xFF, rate=w[4] & 0xFF, ctrl=w[5] & 0xFF, s6=w[6] & 0xFF)
            self.pend = (ident, inv and not norm, info)
        return ts0, ev


TS1_SYMS = [COM, PAD, PAD, 0x00, 0x02, 0x00] + [TS1_ID] * 10      # §4.2.5.1, Table 4-25
D10_2 = 0x4A


def _lane_words(start_bit: int, n_ts: int, gaps: list[int]) -> list[int]:
    """80-bit words: start_bit bits of 0101 filler (cannot hold a comma), then D10.2 symbols up to
    the first TS, then TS1s with gaps[t] D10.2 symbols before TS t. Bit 0 is first on the wire."""
    tx = LaneTx()
    bits = sum(1 << i for i in range(0, start_bit, 2))
    nb = start_bit
    for t in range(n_ts):
        for sym in [D10_2] * gaps[t] + TS1_SYMS:
            bits |= tx.encode(sym) << nb
            nb += 10
    bits |= sum(tx.encode(D10_2) << (nb + 10 * i) for i in range(64))  # > the largest start offset
    nb += 640
    return [(bits >> (80 * w)) & M80 for w in range(nb // 80)]


@cocotb.test()
async def rx_lane_stamps(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    cocotb.start_soon(Clock(dut.rx_clk, 4, unit="ns").start())     # 80 bits every 2 PCLKs
    checked = 0
    for trial in range(40):
        dut.rst_n.value = 0
        dut.rx_data0.value = 0
        dut.rx_data1.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        n_ts = 12
        gaps = [rng.randint(0, 6) for _ in range(n_ts)]
        start = [rng.randrange(0, 400), rng.randrange(0, 400)]
        w = [_lane_words(start[l], n_ts, gaps) for l in range(2)]
        n = min(len(w[0]), len(w[1]))
        got = [[], []]

        async def collect():
            while True:
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                v, mk, st = int(dut.valid_o.value), int(dut.marker_o.value), int(dut.stamp_o.value)
                for l in range(2):
                    if v >> l & 1 and mk >> l & 1:
                        got[l].append((st >> (7 * l)) & 0x7F)

        mon = cocotb.start_soon(collect())
        await RisingEdge(dut.rx_clk)
        for i in range(n):
            await FallingEdge(dut.rx_clk)
            dut.rx_data0.value, dut.rx_data1.value = w[0][i], w[1][i]
        await ClockCycles(dut.clk, 40)
        mon.cancel()
        # the first TS may be missed while a lane is still locking; match TSs from the end
        k = min(len(got[0]), len(got[1]))
        assert k >= n_ts - 2, f"trial {trial}: only {got} TS words"
        # TS t starts at bit start[l] + 10 * (symbols before it); the symbol count is the same on
        # both lanes, so the stamps must differ by floor(start0/10) - floor(start1/10)
        want = (start[0] // 10 - start[1] // 10) & 0x7F
        for a, b in zip(got[0][-k:], got[1][-k:]):
            assert (a - b) & 0x7F == want, \
                f"trial {trial}: starts {start} bits, stamps {a} / {b}: difference {(a - b) & 0x7F}, want {want}"
            checked += 1
    dut._log.info("checked %d TS stamp pairs", checked)


@cocotb.test()
async def rx_lane_skp(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    cocotb.start_soon(Clock(dut.rx_clk, 4, unit="ns").start())
    skp_codes = {ENC[(SKP, rd)][0] for rd in (-1, 1)}
    hits = 0
    for trial in range(60):
        dut.rst_n.value = 0
        dut.rx_data0.value = dut.rx_data1.value = dut.stream_i.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        tx = LaneTx()
        start = rng.randrange(0, 80)
        codes = [tx.encode(s) for s in TS1_SYMS * 10]
        n_train = len(codes)
        want = []                                       # the data symbols of each word, None: the damaged one
        for _ in range(4):
            codes += [tx.encode(s) for s in [COM] + [SKP] * rng.randint(1, 5)]
            data = [0x1C] + [rng.randrange(256) for _ in range(63)]
            for i, s in enumerate(data):
                c = tx.encode(s)
                if i == 0:
                    flip = [1 << b for b in range(10) if c ^ 1 << b in skp_codes]
                    if flip:                            # only with one of the two disparities
                        c ^= flip[0]
                        data[0] = None
                        hits += 1
                codes.append(c)
            want += [data[i:i + 8] for i in range(0, 64, 8)]
        codes += [tx.encode(D10_2) for _ in range(64)]
        bits = sum(1 << i for i in range(0, start, 2)) + sum(c << (start + 10 * k) for k, c in enumerate(codes))
        n = (start + 10 * len(codes)) // 80
        got, skps = [], [0]

        async def collect():
            while True:
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                if int(dut.valid_o.value) & 1:
                    v = int(dut.word_o.value) & M80
                    skps[0] += int(dut.skp_o.value) & 1
                    if skps[0]:
                        got.append([(v >> (10 * i)) & 0x3FF for i in range(8)])

        mon = cocotb.start_soon(collect())
        for w in range(n):
            await FallingEdge(dut.rx_clk)
            dut.rx_data0.value = (bits >> (80 * w)) & M80
            dut.stream_i.value = int(80 * w > start + 10 * (n_train - 16))      # before the first SKP comes out
        await ClockCycles(dut.clk, 20)
        mon.cancel()
        assert skps[0] == 4, f"trial {trial}: {skps[0]} SKP Ordered Sets seen"
        assert len(got) >= len(want)
        for k, (g, e) in enumerate(zip(got, want)):
            assert all(b is None or a == b for a, b in zip(g, e)), f"trial {trial}, word {k}: {g}, sent {e}"
    dut._log.info("%d damaged symbols", hits)
    assert hits > 40, hits


def test_rx_lane_skp():
    run_cocotb(filelist="dv/test/mac_blocks/rx_lane2.f", toplevel="tb_rx_lane2",
               test_module="dv.test.mac_blocks.test_rx_front", testcase="rx_lane_skp", expect_tests=1)


def test_rx_lane_stamps():
    run_cocotb(filelist="dv/test/mac_blocks/rx_lane2.f", toplevel="tb_rx_lane2",
               test_module="dv.test.mac_blocks.test_rx_front", testcase="rx_lane_stamps", expect_tests=1)


def test_rx_align():
    run_cocotb(filelist="dv/test/mac_blocks/rx_align.f", toplevel="p6_rx_align",
               test_module="dv.test.mac_blocks.test_rx_front", testcase="rx_align_.*", expect_tests=3)


def test_ts_parse():
    run_cocotb(filelist="dv/test/mac_blocks/ts_parse.f", toplevel="p6_rx_ts_parse",
               test_module="dv.test.mac_blocks.test_rx_front", testcase="ts_parse_random", expect_tests=1)
