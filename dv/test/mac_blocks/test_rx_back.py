"""Block tests of the MAC receive back end:

  p6_rx_deskew  lane-to-lane deskew (§4.2.5.12). Each lane carries the same numbered words with its
                own skew of 0..5 symbol times (LRX-SKEW, Table 8-11: 20 ns at 2.5 GT/s) and stamps
                each word with the symbol time its last symbol arrived. Every output must hold the
                same word number on all configured lanes, going up by exactly one. A skew change
                must be detected (misalign_o) and re-aligned; partial lane masks; lanes that come up
                one or more TSs late; a lane that stops.
  p6_rx_data    descrambling and flit assembly (§4.2.1.3, §4.2.3, §4.2.7.3.6). Words are built the
                way a transmitter sends them (TS, removed SKP, flits striped over the logical lanes,
                scrambled), at x1/x2/x4 with a random lane order. Every flit must come out byte for
                byte, IDLE Flits flagged, a flit cut by an Ordered Set reported; Non-Flit Idle data.
                rx_data_pair: x1 in L0 at 2.5 GT/s, two damaged symbols side by side look like an Ordered Set, at every
                word of a flit: never fewer events (flit_valid_o, lost_o) than flits, and always a lost_o.
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from dv.common.runner import run_cocotb
from dv.vip.link.codec import COM, K, LFSR_SEED, PAD, SKP, TS1_ID, lfsr_table
from dv.vip.link.flitlink import IDLE_FLIT

NL = 4


def word_val(syms: list[int]) -> int:
    return sum((s & 0x3FF) << (10 * i) for i, s in enumerate(syms))


def lanes_val(words: list[int]) -> int:
    return sum(w << (80 * l) for l, w in enumerate(words))


# =============================================================================== p6_rx_deskew
def src_word(t: int, lane: int, marker: bool) -> list[int]:
    """Source word t on a lane: COM first if it is the first word of a TS, then the word number."""
    head = [COM] if marker else [t & 0xFF]
    return head + [t >> 8 & 0xFF, t & 0xFF, lane, 0x11, 0x22, 0x33, 0x44]


@cocotb.test()
async def deskew_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("clear_i", "mask_i", "valid_i", "word_i", "stamp_i", "skp_i", "marker_i", "stream_i"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1

    outputs, misaligns = [], [0]

    async def watch():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            misaligns[0] += int(dut.misalign_o.value)
            if int(dut.valid_o.value):
                v = int(dut.word_o.value)
                outputs.append([(v >> (80 * l)) & ((1 << 80) - 1) for l in range(NL)])

    cocotb.start_soon(watch())
    shift_lane = rng.randrange(NL)
    phases = [
        # (mask, skew per lane in symbol times, words to send, stop lane, lane whose skew changes
        #  halfway, first word each lane delivers: a lane may come up late and miss the first TSs)
        (0b1111, [0, 0, 0, 0], 400, None, shift_lane, [0] * NL),   # skew change mid-stream: re-align
        (0b1111, [rng.randint(0, 5) for _ in range(NL)], 400, None, None, [0] * NL),
        (0b0101, [rng.randint(0, 5) for _ in range(NL)], 300, None, None, [0] * NL),
        # lane 1 comes up one TS late with no skew, lane 0 has the most skew: heads 11 symbol times apart
        (0b1111, [5, 0] + [rng.randint(0, 5) for _ in range(NL - 2)], 300, None, None,
         [0, 2] + [rng.choice((0, 2, 4)) for _ in range(NL - 2)]),
        # fixed worst case: lanes 1 and 3 come up one TS late with no skew, lanes 0 and 2 have
        # 5 symbol times: the first heads are exactly 11 symbol times apart (different TSs)
        (0b1111, [5, 0, 5, 0], 300, None, None, [0, 2, 0, 2]),
        (0b1111, [0, 5, 0, 5], 200, 2, None, [0] * NL),           # lane 2 stops halfway: FIFOs fill, start over
    ]
    total_checked = 0
    for pi, (mask, skew, nwords, stop, slip, first) in enumerate(phases):
        await FallingEdge(dut.clk)
        dut.mask_i.value = mask
        dut.clear_i.value = 1                         # Configuration.Complete entry
        await FallingEdge(dut.clk)
        dut.clear_i.value = 0
        outputs.clear()
        start_mis = misaligns[0]
        false_marks = 0
        # word t's last symbol arrives on lane l at symbol time 8t + 7 + skew; the lane delivers it in
        # the first word slot after that, on even cycles. The slipping lane's skew goes from 0 to 5
        # symbol times halfway (still within LRX-SKEW): it delivers one word twice
        for c in range(2 * (nwords + 3)):
            await FallingEdge(dut.clk)
            valid = words = stamps = markers = 0
            # Data Stream (phase 1, second half): a flit that looks like a TS on one lane must not end the alignment
            stream = pi == 1 and c // 2 > nwords // 2 + 8
            dut.stream_i.value = int(stream)
            for l in range(NL):
                sk = 5 if l == slip and c // 2 >= nwords // 2 else skew[l]
                t = c // 2 - int(sk > 0)
                if c % 2 == 0 and first[l] <= t < nwords and not (stop == l and t > nwords // 2):
                    marker = (t // 2) % 8 < 6 and t % 2 == 0       # TS pairs, then data words
                    if stream and l == 1 and not marker and rng.random() < 0.2:
                        marker, false_marks = True, false_marks + 1
                    valid |= 1 << l
                    words |= word_val(src_word(t, l, marker)) << (80 * l)
                    stamps |= ((8 * t + 7 + sk) & 0x7F) << (7 * l)
                    markers |= int(marker) << l
            dut.valid_i.value, dut.word_i.value, dut.stamp_i.value = valid, words, stamps
            dut.marker_i.value, dut.skp_i.value = markers, 0
        await FallingEdge(dut.clk)
        dut.valid_i.value = 0
        await ClockCycles(dut.clk, 20)
        # --- checks
        lanes = [l for l in range(NL) if mask >> l & 1]
        if slip is not None:
            assert misaligns[0] > start_mis, "skew change not detected"
        if pi == 1:
            assert false_marks > 10 and misaligns[0] == start_mis, "alignment lost by a false marker"
        if stop is not None:
            assert misaligns[0] > start_mis, "stopped lane: FIFO full not reported"
            continue
        seq = []
        for o in outputs:
            nums = {((o[l] >> 10) & 0xFF) << 8 | ((o[l] >> 20) & 0xFF) for l in lanes}
            ids = [(o[l] >> 30) & 0xFF for l in lanes]
            assert ids == lanes, f"phase {pi}: lane data swapped {ids}"
            seq.append(nums)
        # every output must be in step and consecutive; with a slip, those after the re-alignment
        tail = seq[-(nwords // 2):] if slip is not None else seq
        assert len(tail) > nwords // 3, f"phase {pi}: only {len(tail)} outputs" 
        assert all(len(s) == 1 for s in tail), f"phase {pi}: lanes out of step: {tail[:5]}"
        nums = [next(iter(s)) for s in tail]
        assert all(b == a + 1 for a, b in zip(nums, nums[1:])), f"phase {pi}: words lost or repeated"
        assert nums[-1] == nwords - 1, f"phase {pi}: last word {nums[-1]} out, sent {nwords}"
        total_checked += len(tail)

    dut._log.info("checked %d aligned outputs", total_checked)
    assert total_checked > 400


# =============================================================================== p6_rx_data
class TxModel:
    """Builds deskewed lane words the way a transmitter sends them (one LFSR for the Link)."""

    def __init__(self, width: int, logical: list[int]):
        self.w, self.logical = width, logical
        self.tab = lfsr_table()
        self.lfsr = LFSR_SEED

    def _adv(self):
        ks, self.lfsr = self.tab[self.lfsr]
        return ks

    def ts(self) -> list[tuple[list[list[int]], int]]:
        """A TS1: two words; COM resets the LFSR, the other 15 symbols advance it."""
        self.lfsr = LFSR_SEED
        for _ in range(15):
            self._adv()
        w0 = [COM, 1, PAD, 0, 0x2F, 0, TS1_ID, TS1_ID]
        return [([w0] * NL, 0), ([[TS1_ID] * 8] * NL, 0)]

    def skp(self):
        """A removed SKP Ordered Set: COM resets, SKPs do not advance; the next word is flagged."""
        self.lfsr = LFSR_SEED

    def data_words(self, flit: bytes, nwords: int | None = None) -> list[tuple[list[list[int]], int]]:
        """Flit bytes striped: symbol b of word j on logical lane l = flit byte (8j + b) * width + l."""
        out = []
        words = 32 // self.w
        for j in range(words if nwords is None else nwords):
            ks = [self._adv() for _ in range(8)]
            lane_syms = [[0] * 8 for _ in range(NL)]
            for p in range(NL):
                lg = self.logical[p]
                if lg < self.w:
                    lane_syms[p] = [flit[(8 * j + b) * self.w + lg] ^ ks[b] for b in range(8)]
            out.append((lane_syms, 0))
        return out


@cocotb.test()
async def rx_data_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("valid_i", "word_i", "skp_i", "plain_i", "mask_i", "logical_i", "wlog2_i", "flit_mode_i"):
        getattr(dut, s).value = 0
    dut.idle_tail_i.value = int.from_bytes(IDLE_FLIT[242:], "little")
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1

    got, ev = [], dict(idle=0, bad=0, cut=0, idle_word=0, data_err=0)

    async def watch():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.flit_valid_o.value):
                got.append(int(dut.flit_o.value).to_bytes(256, "little"))
            ev["idle"] += int(dut.idle_flit_o.value)
            ev["bad"] += int(dut.bad_flit_o.value)
            ev["cut"] += int(dut.cut_o.value)
            ev["idle_word"] += int(dut.idle_word_o.value)
            ev["data_err"] += int(dut.data_err_o.value)

    cocotb.start_soon(watch())
    checked = 0
    for wlog2 in (2, 1, 0):
        width = 1 << wlog2
        phys = list(range(NL))
        rng.shuffle(phys)
        logical = [NL - 1] * NL
        for lg in range(width):
            logical[phys[lg]] = lg
        mask = sum(1 << phys[lg] for lg in range(width))
        await FallingEdge(dut.clk)
        dut.mask_i.value, dut.wlog2_i.value, dut.flit_mode_i.value = mask, wlog2, 1
        dut.logical_i.value = sum(lg << (4 * p) for p, lg in enumerate(logical))
        tx = TxModel(width, logical)
        sent, n_idle, n_cut = [], 0, 0
        words: list[tuple[list[list[int]], int]] = []
        words += tx.ts() + tx.ts()
        for _ in range(60):
            r = rng.random()
            if r < 0.15:
                tx.skp()
                skp_next = 1
            else:
                skp_next = 0
            if rng.random() < 0.05:                 # an Ordered Set cuts a flit short
                part = tx.data_words(rng.randbytes(256), rng.randrange(1, 32 // width)) if width < 16 else []
                if part:
                    n_cut += 1
                    words += part
                    words += tx.ts()
                    continue
            f = IDLE_FLIT if rng.random() < 0.3 else rng.randbytes(256)
            n_idle += f == IDLE_FLIT
            fw = tx.data_words(f)
            fw[0] = (fw[0][0], skp_next)
            words += fw
            sent.append(f)
            if rng.random() < 0.1:
                words += tx.ts()
        got.clear()
        start = dict(ev)
        for syms, skp in words:
            await FallingEdge(dut.clk)
            dut.valid_i.value = 1
            dut.word_i.value = lanes_val([word_val(s) for s in syms])
            dut.skp_i.value = skp
            await FallingEdge(dut.clk)
            dut.valid_i.value = 0
        await ClockCycles(dut.clk, 6)
        assert got == sent, f"x{width}: {len(got)} flits out, {len(sent)} sent; first difference at " \
                            f"{next((i for i, (a, b) in enumerate(zip(got, sent)) if a != b), min(len(got), len(sent)))}"
        assert ev["idle"] - start["idle"] == n_idle and ev["bad"] - start["bad"] == len(sent) - n_idle
        assert ev["cut"] - start["cut"] == n_cut, f"x{width}: {ev['cut'] - start['cut']} cuts reported, {n_cut} made"
        checked += len(sent)
    # Non-Flit Mode: Idle data (00h scrambled) and non-zero data
    tx = TxModel(4, [0, 1, 2, 3])
    await FallingEdge(dut.clk)
    dut.mask_i.value, dut.wlog2_i.value, dut.flit_mode_i.value = 0xF, 2, 0
    dut.logical_i.value = 0x3210
    start = dict(ev)
    n_zero = n_bad = 0
    for syms, skp in tx.ts():
        await FallingEdge(dut.clk)
        dut.valid_i.value, dut.word_i.value, dut.skp_i.value = 1, lanes_val([word_val(s) for s in syms]), 0
        await FallingEdge(dut.clk)
        dut.valid_i.value = 0
    for _ in range(100):
        zero = rng.random() < 0.8
        n_zero += zero
        n_bad += not zero
        payload = bytes(256) if zero else bytes(rng.randrange(1, 256) for _ in range(256))
        (syms, _), = tx.data_words(payload, 1)
        await FallingEdge(dut.clk)
        dut.valid_i.value, dut.word_i.value = 1, lanes_val([word_val(s) for s in syms])
        await FallingEdge(dut.clk)
        dut.valid_i.value = 0
    await ClockCycles(dut.clk, 4)
    assert ev["idle_word"] - start["idle_word"] == n_zero and ev["data_err"] - start["data_err"] == n_bad
    dut._log.info("checked %d flits and %d Non-Flit words", checked, n_zero + n_bad)


@cocotb.test()
async def rx_data_pair(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("valid_i", "word_i", "skp_i", "plain_i", "logical_i", "wlog2_i"):
        getattr(dut, s).value = 0
    dut.idle_tail_i.value = int.from_bytes(IDLE_FLIT[242:], "little")
    dut.mask_i.value = dut.flit_mode_i.value = dut.stream_i.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    tx = TxModel(1, [0] + [NL - 1] * (NL - 1))
    ev = dict(flit=0, lost=0)

    async def send(words):
        for syms, skp in words:
            await FallingEdge(dut.clk)
            dut.valid_i.value, dut.word_i.value, dut.skp_i.value = 1, word_val(syms[0]), skp
            await FallingEdge(dut.clk)
            dut.valid_i.value = 0

    async def watch():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            both = int(dut.flit_valid_o.value), int(dut.lost_o.value)
            assert both != (1, 1), "flit_valid_o and lost_o in one clock: only one is counted"
            ev["flit"] += both[0]
            ev["lost"] += both[1]

    cocotb.start_soon(watch())
    n = 3                                        # flits between two SKP Ordered Sets
    for second in (PAD, K | 0x7C, COM):          # K28.3: IDL
        for at in range(1, 32):
            words = []
            tx.skp()
            for _ in range(n):
                words += tx.data_words(rng.randbytes(256))
            words[0] = (words[0][0], 1)
            words[at][0][0][:2] = [COM, second]
            start = dict(ev)
            await send(words)
            tx.skp()                             # the next SKP Ordered Set ends what is left of a flit
            (last,) = tx.data_words(bytes(256), 1)
            await send([(last[0], 1)])
            await ClockCycles(dut.clk, 3)
            flits, lost = ev["flit"] - start["flit"], ev["lost"] - start["lost"]
            # the word after this Ordered Set is the first of a flit that is not complete: cut by the next round
            lost -= start.get("open", 0)
            assert flits + lost >= n and lost >= 1, \
                f"COM and {second:x} in word {at}: {n} flits sent, {flits} given out and {lost} reported lost"
            ev["open"] = 1


def test_deskew():
    run_cocotb(filelist="dv/test/mac_blocks/deskew.f", toplevel="p6_rx_deskew", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_rx_back", testcase="deskew_random", expect_tests=1)


def test_rx_data():
    run_cocotb(filelist="dv/test/mac_blocks/rx_data.f", toplevel="p6_rx_data", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_rx_back", testcase="rx_data_random", expect_tests=1)


def test_rx_data_pair():
    run_cocotb(filelist="dv/test/mac_blocks/rx_data.f", toplevel="p6_rx_data", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_rx_back", testcase="rx_data_pair", expect_tests=1)
