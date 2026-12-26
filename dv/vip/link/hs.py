"""32 and 64 GT/s logical PHY of the VIP link partner (128b/130b and 1b/1b, Flit Mode).

One word = 64 line bits per lane: 64 UI at 32 GT/s (2 ns), 32 PAM4 UI of 2 bits each at 64 GT/s (1 ns).
Coding is done by the reference lanes (refmodel/nrz32.py, refmodel/pam4.py); this file adds what a port
does around them:

HsRx   one lane: Block alignment on an exact EIEOS (§4.2.2.2.1, §4.2.3.1.6), Ordered Sets, TS1 / TS2, Data
       Stream with its Ordered Set slots (Table 4-21, §4.2.3.4.5)
HsTx   all lanes: EIEOSQ, TS, SKP, SDS, flits, EIOS and Electrical Idle in the order the spec asks for
       (§4.2.5.3, §4.2.5.7, §4.2.8.4)

Events of HsRx.push(): ("TS", TrainingSet), ("EIEOS",), ("EIOS",), ("SKP",), ("START",) Data Stream starts,
("D", bytes) its data in order, ("END",) it ended at a slot, ("ERR", reason).
"""

from __future__ import annotations

from refmodel import nrz32, pam4
from refmodel.nrz32 import C

from . import fast128
from .codec import (EqInfo, TrainingSet, eq_symbols32, eq_symbols64, eq_ts_symbol, parse_eq32, parse_eq64,
                    parse_eq_ts_symbol, parse_ts0, ts0_symbols)
from .rates import R32G, R64G

WORD_BITS = 64
OS_FLITS = {R32G: {16: 374, 8: 187, 4: 93, 2: 46, 1: 23},
            R64G: {16: 748, 8: 374, 4: 187, 2: 93, 1: 46}}      # Table 4-21, common clock
SLOT_BYTES = {r: {w: n * 256 // w for w, n in t.items()} for r, t in OS_FLITS.items()}     # of each lane
SKP_BLOCKS = {R32G: 372, R64G: 746}        # 370-375 Blocks at 32 GT/s, 740-750 at 64 GT/s (§4.2.8.4)
PAD = 0xF7
EI_MIN_WORDS = {R32G: 10, R64G: 20}        # 20 ns, TTX-IDLE-MIN (Table 8-7)

_EIEOS32 = bytes([1, 0]) + bytes(b >> k & 1 for b in nrz32.eieos() for k in range(8))
_EIEOS64 = bytes(pam4.bytes_to_levels(pam4.eieos()))


def num(x: int) -> int | None:
    return None if x == PAD else x


# ---------------------------------------------------------------------------- training sets
def ts32_symbols(ts: TrainingSet) -> bytes:
    """Symbols 1-9 at 32 GT/s (Tables 4-25, 4-26)."""
    if ts.kind == 2:
        sym7 = C.TS2_ID_SYM if ts.eq_ts is None else eq_ts_symbol(ts.eq_ts)
        tail = bytes([0x00, sym7, C.TS2_ID_SYM, C.TS2_ID_SYM])
    else:
        tail = eq_symbols32(ts.eq or EqInfo())
    return bytes([PAD if ts.link is None else ts.link, PAD if ts.lane is None else ts.lane, ts.n_fts, ts.rate_id,
                  ts.ctrl]) + tail


def ts64_half(ts: TrainingSet, numbers: bool) -> bytes:
    """Symbols 0-6 at 64 GT/s (Table 4-28). numbers: Configuration / Hot Reset, with Link and Lane numbers;
    in Recovery these are the equalization bytes."""
    if ts.kind == 0:
        return ts0_symbols(ts.eq or EqInfo())
    # Training Control codes of Table 4-28: 0001b Hot Reset, 0010b Disable Link
    tc = 1 if ts.ctrl & 1 else 2 if ts.ctrl & 2 else 0
    if numbers:
        s = bytes([PAD if ts.link is None else ts.link, PAD if ts.lane is None else ts.lane, 0, 0])
    else:
        s = eq_symbols64(ts.eq) if ts.kind == 1 and ts.eq else bytes(4)
    return pam4.ts_half("ts_1b1b", ts_id=C.TS1_ID_1B if ts.kind == 1 else C.TS2_ID_1B,
                        sym1=s[0], sym2=s[1], sym3=s[2], sym4=s[3],
                        link_speeds=ts.rate_id >> 1 & 0x1F, speed_change=ts.rate_id >> 7, training_ctrl=tc)


# ---------------------------------------------------------------------------- receiver
class HsRx:
    """One lane, `lane` = its logical number (it selects the scrambler seed)."""

    def __init__(self, rate: int, lane: int, width: int, precode: bool = False) -> None:
        self.rate, self.lane = rate, lane
        self.ref = (fast128.Rx32 if rate == R32G else fast128.Rx64)(lane, precode)
        self.buf = bytearray()             # 32 GT/s: one bit per entry; 64 GT/s: one level per entry
        self.aligned = self.stream = self.sds = False
        self.count = 0                     # bytes since the last Ordered Set of the Data Stream
        self.set_width(width)
        self.ts_invalid = 0
        self.idle = True
        # rules for the other side's transmitter (§4.2.5.3), kept per lane since the rate changed
        self.first_group: int | None = None    # EIEOS back to back before the first TS
        self._group = 0
        self.ts_run = self.max_ts_run = 0      # TS without an EIEOS
        self.ts1_only, self.max_ts1_run = True, 0
        self.free = self.want_free = False     # we ask for no EIEOS (Reset EIEOS Interval Count)
        self.max_free_run = 0

    def set_width(self, width: int) -> None:
        """Link width, for the distance of the Ordered Set slots (L0p changes it in L0)."""
        self.slot_bytes = SLOT_BYTES[self.rate][width]

    def push(self, bits: int, valid: int) -> list[tuple]:
        ev: list[tuple] = []
        if valid == (1 << WORD_BITS) - 1:
            self._add(ev, bits, WORD_BITS)
            return ev
        low = (~valid & valid + 1).bit_length() - 1        # signal at the start of the word, then idle
        if low:
            self._add(ev, bits, low)
        if not self.idle:                                  # Electrical Idle: start over
            self._end(ev)
            self.idle = True
            self.aligned = self.stream = self.sds = False
            self.buf.clear()
        if valid >> WORD_BITS - 1:                         # idle, then signal up to the end of the word
            high = WORD_BITS - (valid ^ (1 << WORD_BITS) - 1).bit_length()
            self._add(ev, bits >> WORD_BITS - high, high)
        return ev

    def _add(self, ev: list, bits: int, n: int) -> None:
        self.idle = False
        self.buf += fast128.unpack(bits, fast128.BITS if self.rate == R32G else fast128.LEVELS, n)
        step = self._block32 if self.rate == R32G else self._block64
        while self._align() and step(ev):
            pass

    def _end(self, ev: list) -> None:
        """The signal ended: the last Block is an EIOS, too short for the look-ahead at 32 GT/s."""
        if self.rate == R32G and self.aligned and len(self.buf) >= 130 and self.buf[0] == 1 and \
                self.ref.block(self.buf + bytes(64))[0] == "eios":
            self._os(ev, "EIOS", False)

    def _align(self) -> bool:
        if self.aligned:
            return True
        pat = _EIEOS32 if self.rate == R32G else _EIEOS64
        p = self.buf.find(pat)
        if p < 0:
            del self.buf[:max(0, len(self.buf) - len(pat) + 1)]
            return False
        del self.buf[:p]                   # the EIEOS itself is parsed next
        self.aligned = True
        return True

    def _lose(self, ev: list, why: str) -> None:
        ev.append(("ERR", why))
        self.aligned = self.stream = self.sds = False

    def _slot(self) -> bool:
        return self.stream and self.count >= self.slot_bytes

    def _data(self, ev: list, d: bytes) -> None:
        ev.append(("D", d))
        self.count += len(d)

    def _os(self, ev: list, kind: str, starts: bool) -> None:
        """An Ordered Set other than a TS. starts: a SKP that starts the Data Stream when it follows an SDS."""
        if self.stream and not self._slot():
            self._lose(ev, f"{kind} in the Data Stream outside an Ordered Set slot ({self.count} bytes)")
            return
        if kind == "SKP":
            if starts and self.sds and not self.stream:
                self.stream = True
                ev.append(("START",))
            self.count = 0
        elif self.stream:
            self.stream = False
            ev.append(("END",))
        self.sds = kind == "SDS"
        ev.append((kind,))
        if kind == "EIEOS":
            self._group += 1
            self.free = self.want_free
            self.ts_run, self.ts1_only = 0, True
        elif kind != "SKP":
            self._group = 0

    def _ts(self, ev: list, ts: TrainingSet | None) -> None:
        if self.stream:
            self._lose(ev, "TS in the Data Stream")
            return
        self.sds = False
        if self.first_group is None:
            self.first_group = self._group
        self.ts_run += 1
        if self.free:
            self.max_free_run = max(self.max_free_run, self.ts_run)
        else:
            self.max_ts_run = max(self.max_ts_run, self.ts_run)
        self.ts1_only &= ts is not None and ts.kind == 1 and not self.free
        if self.ts1_only:
            self.max_ts1_run = max(self.max_ts1_run, self.ts_run)
        if ts is None:
            self.ts_invalid += 1
        else:
            ev.append(("TS", ts))

    def _block32(self, ev: list) -> bool:
        b = self.buf
        if len(b) < 2 + 8 * 24:            # look-ahead for the longest SKP Ordered Set
            return False
        if (b[0], b[1]) == (0, 1) and (not self.stream or self._slot()):
            self._lose(ev, "Data Block where an Ordered Set is due" if self.stream else "Data Block outside a stream")
            return True
        kind, sym, used = self.ref.block(b)
        del b[:used]
        if kind == "data":
            self._data(ev, sym)
        elif kind in ("ts1", "ts2"):
            ok = nrz32.ts_valid(sym)
            ts1 = kind == "ts1"
            self._ts(ev, TrainingSet(1 if ts1 else 2, num(sym[1]), num(sym[2]), sym[4], sym[5], sym[3],
                                     parse_eq32(sym[6:10]) if ts1 else None,
                                     parse_eq_ts_symbol(sym[7]) if not ts1 and sym[7] >> 7 else None)
                     if ok else None)
        elif kind in ("eieos", "eios", "sds"):
            self._os(ev, kind.upper(), False)
        elif kind in ("skp", "skpc"):
            self._os(ev, "SKP", kind == "skpc")
        else:
            self._lose(ev, kind)
        return self.aligned or bool(self.buf)

    def _block64(self, ev: list) -> bool:
        b = self.buf
        if len(b) < 64:
            return False
        if self.stream and not self._slot():
            self._data(ev, self.ref.data(list(b[:64])))
            del b[:64]
            return True
        lv = list(b[:64])
        raw = pam4.levels_to_bytes(lv)

        def like(pat: bytes) -> bool:      # 5 of the first 8 bytes; outside a Data Stream also symbol 0 or 8
            return sum(x == y for x, y in zip(raw, pat[:8])) >= 5 and (      # (§4.2.3.1.5 and its note)
                self.stream or raw[0] == pat[0] or raw[8] == pat[8])

        if like(bytes([0xF0, 0x0F] * 8)):  # SKP: 8-byte chunks, one more after SKP_END (§4.2.8.3)
            end = C.SKP_END_1B.to_bytes(4, "big") * 2
            for n in range(1, 6):
                if len(b) < 32 * (n + 2):
                    return False
                c = pam4.levels_to_bytes(list(b[32 * n:32 * (n + 1)]))
                if sum(x == y for x, y in zip(c, end)) >= 5:
                    self.ref.hold(list(b[:32 * (n + 2)]))
                    del b[:32 * (n + 2)]
                    self._os(ev, "SKP", True)
                    return True
            self._lose(ev, "SKP without an end")
            return True
        del b[:64]
        if like(pam4.eieos()):
            self.ref.hold(lv)
            self.ref.reseed()
            self._os(ev, "EIEOS", False)
        elif like(pam4.eios()):
            self.ref.os_raw(lv)
            self._os(ev, "EIOS", False)
        elif like(pam4.sds()):
            self.ref.os_raw(lv)
            self._os(ev, "SDS", False)
        elif self.stream:
            self._lose(ev, "no Ordered Set in the slot")
        else:
            sym, ts0, dcf = self.ref.ts(lv)
            h = next((h for h in (0, 1) if pam4.ts_half_valid(sym, h, dcf[h])), None)
            if h is None:
                self._ts(ev, None)
            elif ts0:
                self._ts(ev, TrainingSet(0, None, None, eq=parse_ts0(sym[8 * h:8 * h + 8])))
            else:
                s = sym[8 * h:]
                tc = s[6] & 15             # Training Control (Table 4-28) as the bits of symbol 5 below 64 GT/s
                ctrl = (tc == 1) | (tc == 2) << 1 | (tc in (4, 5, 6, 12)) << 2 | (tc in (8, 12)) << 4
                ts1 = s[0] == C.TS1_ID_1B
                self._ts(ev, TrainingSet(1 if ts1 else 2, num(s[1]), num(s[2]), s[5] | 1, ctrl,
                                         eq=parse_eq64(s[1:5]) if ts1 else None))
        return True


# ---------------------------------------------------------------------------- transmitter
class HsTx:
    """Transmit side of the Link. `want()` tells at each unit boundary what to send: ("EI",), ("TS", list of
    TrainingSet per configured lane, numbers in 1b/1b, make_flit) or ("FLIT", make_flit)."""

    def __init__(self, rate: int, lanes: list[int], logical: dict[int, int], precode: dict[int, bool] | None = None
                 ) -> None:
        self.rate, self.lanes, self.logical = rate, lanes, logical
        self.width = len(lanes)
        pre = precode or {}
        self.tx = {i: (fast128.Tx32 if rate == R32G else fast128.Tx64)(logical[i], pre.get(i, False)) for i in lanes}
        self.out: dict[int, list[int]] = {i: (t.bits if rate == R32G else t.levels) for i, t in self.tx.items()}
        self.per_word = WORD_BITS if rate == R32G else WORD_BITS // 2
        self.idle_words = 0                # words of Electrical Idle still to send
        self.active = False
        self.stream = False
        self.flits = self.ts_count = self.blocks = 0
        self.eieos_due = False             # send an EIEOSQ before the next TS
        self.four = False                  # 64 GT/s: an EIEOSQ is four EIEOS (§4.2.5.3)
        self.control_next = False          # 32 GT/s: Standard and Control SKP alternate in a Data Stream
        self.ts_sent = self.ts_run = 0     # all TS; TS since the last EIEOS
        self.ts0 = False                   # TS0 are being sent: another SKP payload (Table 4-54)
        # L0p: lanes in use, by logical number; the ones being activated ("side") run beside the Data Stream
        self.order = sorted(lanes, key=lambda i: logical[i])
        self.act = list(self.order)
        self.down: int | None = None       # smaller width, from the next slot on
        self.damage = None                 # tests: (kind, lane, bits or levels sent, where this unit starts), changes them
        self.side_ts = None                # -> {lane: TrainingSet} for the side lanes
        self._side_off()

    def _side_off(self) -> None:
        self.side: list[int] = []
        self.side_blk = 0                  # Blocks sent on them since the last slot
        self.side_sync = False             # they start with the first flit after a slot
        self.side_cnt = 0
        self.side_eieos = self.side_four = True
        self.side_ts2 = self.side_done = self.side_sds = False
        self.side_ts2_sent = 0
        self.lead: dict[int, int] = {}

    def start_side(self, lanes: list[int]) -> None:
        self._side_off()
        self.side = list(lanes)

    def _fill_side(self) -> None:
        """Blocks on the side lanes up to where the active lanes are now. SKPs go on all lanes at the same time, an EIEOSQ
        is not started if a slot would cut it, and the SDS ends right before a slot (§4.2.6.7)."""
        w = len(self.act)
        total = SLOT_BYTES[self.rate][w] // 16
        have = self.flits * 16 // w
        sds = 1 if self.rate == R32G else 2
        while self.side_blk < have:
            left = total - self.side_blk
            grp = 2 if self.rate == R32G else 4 if self.side_four else 1
            if self.side_sds:
                raise AssertionError("SDS not at the end")
            if self.side_done and left == sds:
                for i in self.side:
                    self.tx[i].send_sds()
                self.side_sds = True
                n = sds
            elif (self.side_eieos or self.side_cnt >= 32) and left >= grp and not (self.side_done and left <= grp + sds):
                for i in self.side:
                    for _ in range(grp):
                        self.tx[i].send_eieos()
                self.side_eieos, self.side_cnt, n = False, 0, grp
            else:
                for i, ts in self.side_ts(self.side, self.side_ts2).items():
                    if self.rate == R32G:
                        self.tx[i].send_ts(nrz32.ts(ts.kind == 2, ts32_symbols(ts)))
                    else:
                        self.tx[i].send_ts(ts64_half(ts, False))
                self.side_cnt += 1
                self.side_ts2_sent += self.side_ts2
                n = 1
            self.side_blk += n

    def restart_count(self) -> None:
        """An event of §4.2.5.3 sets the count of TS to 0; after 32 TS the EIEOSQ is due and goes out."""
        if self.ts_count < 32:
            self.ts_count = 0

    def _all(self, fn, lanes=None) -> None:
        for i in self.act if lanes is None else lanes:
            fn(self.tx[i], i)

    def _eieos(self) -> None:
        for _ in range(2 if self.rate == R32G else 4 if self.four and not self.stream else 1):
            if self.rate == R32G:
                self._all(lambda t, i: t.send_eieos())
            else:
                self._all(lambda t, i: t.send_eieos(after_data=self.stream))
            self.blocks += 1
        self.ts_count, self.eieos_due = 0, False
        self.ts_run = 0

    def _hurt(self, kind: str, start: dict[int, int]) -> None:
        if self.damage is not None and self.stream:
            for i in self.act:
                self.damage(kind, i, self.out[i], start[i])

    def _skp(self, control: bool = False) -> None:
        start = {i: len(self.out[i]) for i in self.act}
        self._all(lambda t, i: t.send_skp(control) if self.rate == R32G else t.send_skp(self.ts0))
        self._hurt("SKP", start)
        self.blocks = 0

    def _unit(self, want: tuple) -> bool:
        """Add one unit to the lane buffers; False: Electrical Idle."""
        kind = want[0]
        slot = self.stream and self.flits == OS_FLITS[self.rate][len(self.act)]
        if self.stream and not slot:                       # a Data Stream ends only at a slot
            return self._flit(want[-1])
        if kind == "EI":
            if not self.active:
                return False
            self._all(lambda t, i: t.send_eios())
            self._reset_stream()
            self.active = False
            self._full_width()
            self.idle_words = EI_MIN_WORDS[self.rate]
            return True
        if not self.active:
            self._all(lambda t, i: t.exit_idle())
            self.active = True
            self.blocks = 0
        if kind == "FLIT":
            self.ts0 = False
            if not self.stream:
                self._all(lambda t, i: t.send_sds())       # 64 GT/s: two of them (§4.2.5.7)
                self._skp(True)
                self.stream, self.flits, self.control_next = True, 0, False
            elif slot:
                control = self.control_next
                if self.down is not None:                  # the lanes that go away: an EIOS instead of the SKP
                    gone, self.act = self.act[self.down:], self.act[:self.down]
                    self._all(lambda t, i: t.send_eios(), gone)
                    self.down = None
                elif self.side_sds:                        # the wider Link starts with a Control SKP (§4.2.8.4)
                    self.act = self.act + self.side
                    self._side_off()
                    control = True
                elif self.side and self.side_sync:
                    self._all(lambda t, i: t.send_skp(control) if self.rate == R32G else t.send_skp(), self.side)
                self._skp(control)
                self.control_next = not control
                self.flits = self.side_blk = 0
                if self.side and not self.side_sync:
                    self.side_sync = True
                    self._all(lambda t, i: t.exit_idle(), self.side)
                    self.lead = {i: len(self.out[self.act[0]]) for i in self.side}
            return self._flit(want[-1])
        # TS0 / TS1 / TS2
        self.ts0 = any(ts.kind == 0 for ts in want[1].values())
        if self.stream:                                    # the slot ends the stream (§4.2.3.4.5)
            idle = [i for i in self.order if i not in self.act and not (i in self.side and self.side_sync)]
            self._all(lambda t, i: t.exit_idle(), idle)
            self.lead.update({i: len(self.out[self.act[0]]) for i in idle})
            self._full_width()
            self._eieos()
            self._reset_stream()
            self._skp()
        if self.blocks >= SKP_BLOCKS[self.rate]:
            self._skp()
        if self.eieos_due or self.ts_count >= 32 or self.ts_run >= 65536:
            self._eieos()
        for i, ts in want[1].items():
            if self.rate == R32G:
                self.tx[i].send_ts(nrz32.ts(ts.kind == 2, ts32_symbols(ts)))
            else:
                self.tx[i].send_ts(ts64_half(ts, want[2]), ts.kind == 0)
        self.blocks += 1
        self.ts_count += 1
        self.ts_sent += 1
        self.ts_run += 1
        return True

    def _reset_stream(self) -> None:
        self.stream = False
        self.flits = 0

    def _full_width(self) -> None:
        self.act = list(self.order)
        self.down = None
        lead = self.lead
        self._side_off()
        self.lead = lead

    def _flit(self, make_flit) -> bool:
        f = make_flit()
        w = len(self.act)
        start = {i: len(self.out[i]) for i in self.act}
        self._all(lambda t, i: t.send_data(f[self.logical[i]::w]))
        self._hurt("FLIT", start)
        self.flits += 1
        if self.side and self.side_sync:
            self._fill_side()
        return True

    def word(self, want) -> dict[int, tuple[int, int]]:
        """The next word of every lane: {lane: (bits, valid)}. want() is called at unit boundaries."""
        first = self.out[self.order[0]]
        while len(first) < self.per_word:
            if self.idle_words and not first:
                self.idle_words -= 1
                return {i: (0, 0) for i in self.lanes}
            if self.idle_words or not self._unit(want()):
                if not first:
                    return {i: (0, 0) for i in self.lanes}
                break                                      # the rest of the last unit, then idle
        full = {}
        w = 1 if self.rate == R32G else 2
        for i in self.lanes:
            s = self.out[i]
            n0 = 0
            if self.lead.get(i):                           # still idle at the start of this word
                n0 = min(self.lead[i], self.per_word)
                self.lead[i] -= n0
            chunk = s[:self.per_word - n0]
            del s[:self.per_word - n0]
            full[i] = (fast128.pack(chunk, w) << w * n0, (1 << w * len(chunk)) - 1 << w * n0)
        return full

    @property
    def quiet(self) -> bool:
        return not self.active and not self.out[self.order[0]] and not self.idle_words
