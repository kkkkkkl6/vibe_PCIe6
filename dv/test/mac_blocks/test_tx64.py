"""Block test of the 64 GT/s transmitter (p6_tx64 with p6_scrambler and p6_pam4_enc).

Every PIPE word is decoded per Lane by an independent receiver: the reference model's LaneRx
(refmodel/pam4.py: precoding, Gray coding, half scrambling, descrambling) and a parser that
recognizes each unit from its raw symbols, as a Receiver does after Block alignment. Checked:
  * TS1 / TS2 / TS0: identifier, symbols 1-6 equal what was asked for at the start of the TS (TS0 on
    its odd bits), both halves valid, or DC Balance symbols 00h / FFh in Symbols 7 and 15 exactly
    when the running DC Balance at the start of the TS (tracked here from the levels) is past +/-47
    (§4.2.5.1); TS0 only on levels 0 / 3
  * EIEOS before the first TS after eieos_req and after every 32 TS (§4.2.5.3); EIEOS = 8 x 00h,
    8 x FFh, the LFSR re-seeded after it
  * four back-to-back EIEOS at each of these places while eieos4_i is set, else one (§4.2.5.3)
  * SKP outside a Data Stream 740-750 Blocks after the previous one (§4.2.8.4); Control SKP contents
    with the LFSR payload: type 1b, Data Parity from the receive side, the receiver's own LFSR value
    (Table 4-54, Figure 4-58); F0h payload while TS0 is sent
  * Data Stream: two SDS, a SKP, then flits striped over the logical Lanes, every flit byte equal to
    the flits taken in order; an Ordered Set after exactly the Table 4-21 number of flits; a mode
    change ends the stream at that slot with an EIEOS and a SKP (§4.2.3.4.5), also a change during the SDS
  * Electrical Idle only right after an EIOS (Table 4-33, §4.2.5.3), in a Data Stream only at an Ordered
    Set slot, also when the Lane mask is cleared together with the mode, and for at least 20 ns
    (TTX-IDLE-MIN, Table 8-7) even if the mode changes earlier; Lanes outside the Link stay idle
Runs: x4 with a random logical Lane order (precoding off, then on), x2 on Lanes 1-2.
"""

from __future__ import annotations

import copy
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

NL = 4
TX_EI, TX_TS1, TX_TS2, TX_FLIT, TX_TS0 = 0, 1, 2, 3, 5
OS_FLITS = {16: 748, 8: 374, 4: 187, 2: 93, 1: 46}   # Table 4-21, common clock, 1b/1b
TS_ID = {TX_TS1: C.TS1_ID_1B, TX_TS2: C.TS2_ID_1B, TX_TS0: C.TS0_ID}


class LaneChecker:
    """Independent receiver of one Lane: words in, units checked."""

    def __init__(self, env, phys: int, logical: int):
        self.env, self.phys, self.logical = env, phys, logical
        self.errors = env.errors
        self.active = False           # not in Electrical Idle
        self.idle_n = 1000            # words in Electrical Idle
        self.reset_idle()

    def reset_idle(self):
        self.rx = pam4.LaneRx(self.logical, self.env.precode)
        self.buf: list[tuple[int, list[int], dict]] = []   # (cycle, 32 levels, inputs) of this unit
        self.eios = False             # the last unit was an EIOS
        self.dc = 0
        self.par = 0
        self.stream = False
        self.flits = 0
        self.after_sds = False
        self.need_skp = False
        self.prev_stream = False

    def err(self, msg):
        if len(self.errors) < 30:
            self.errors.append(f"lane {self.phys} cycle {self.buf[0][0] if self.buf else '?'}: {msg}")

    def word(self, cyc: int, levels: list[int], idle: bool, inp: dict):
        if idle:
            if self.buf:
                self.err(f"Electrical Idle in the middle of a unit ({len(self.buf)} words)")
            if self.active and not self.eios:
                self.errors.append(f"lane {self.phys} cycle {cyc}: Electrical Idle without an EIOS")
            self.idle_n = 1 if self.active else self.idle_n + 1
            self.active = False
            self.reset_idle()
            if self.logical == 0:
                self.env.blocks = 0          # time in Electrical Idle does not count (§4.2.8.4)
            return
        if self.eios:
            self.errors.append(f"lane {self.phys} cycle {cyc}: an EIOS is not followed by Electrical Idle")
            self.eios = False
        if not self.active and self.idle_n < 20:
            self.errors.append(f"lane {self.phys} cycle {cyc}: only {self.idle_n} ns of Electrical Idle")
        self.active = True
        self.buf.append((cyc, levels, inp))
        raw = pam4.levels_to_bytes([x for _, lv, _ in self.buf for x in lv])
        n = len(self.buf)
        if self.stream:
            if self.flits == self.env.os_flits:
                self._os_slot(raw, n)
            elif n == self.env.flit_words:
                self._flit()
            return
        if raw[0] == 0xF0 and raw[1] == 0x0F:
            if n == 5:
                self._skp(raw)
            return
        if n < 2:
            return
        if raw[:16] == pam4.eieos():
            self._eieos()
        elif raw[:16] == pam4.eios():
            self._eios()
        elif raw[0] in TS_ID.values():
            self._ts(raw)
        elif raw[0] == C.SDS_1B_ID:
            if n == 4:
                if raw != pam4.sds() * 2:
                    self.err(f"bad SDS pair {raw.hex()}")
                self.rx.os_raw([x for _, lv, _ in self.buf for x in lv])
                self.par = 0
                self.after_sds = True
                self.env.event(self, "sds")
                self.buf = []
        else:
            self.err(f"unknown unit {raw.hex()}")
            self.buf = []

    def _levels(self):
        return [x for _, lv, _ in self.buf for x in lv]

    def _ts(self, raw: bytes):
        cyc, _, inp = self.buf[0]
        lv = self._levels()
        mode = inp["mode"]
        dc0 = self.dc
        before = copy.deepcopy(self.rx)          # receiver state at the start of the TS
        sym, ts0, dcf = self.rx.ts(lv)
        if raw[0] != TS_ID[mode]:
            self.err(f"TS identifier {raw[0]:02x}, mode {mode}")
        if ts0 and not set(lv) <= {0, 3}:
            self.err("TS0 uses levels other than 0 / 3")
        want = inp["ts_sym"][self.phys]
        mask = 0xAA if ts0 else 0xFF
        if dc0 > 47 or dc0 < -47:
            w = 0x00 if dc0 > 47 else 0xFF
            if not (raw[7] == raw[15] == w):
                self.err(f"DC Balance {dc0}: Symbols 7/15 {raw[7]:02x} {raw[15]:02x}, expected {w:02x}")
            self.env.dc_symbols += 1
        else:
            # each half is valid unless its scrambled parity happens to look like a DC Balance symbol
            # (then it is not valid, as the spec says; the TS counts when either half is valid). A 00h /
            # FFh Symbol 7 / 15 must then decode, as a scrambled symbol, to the parity: anything else is
            # a DC Balance symbol sent although the running balance was within +/-47.
            ok = [pam4.ts_half_valid(sym, h, dcf[h]) for h in (0, 1)]
            if any(not ok[h] and not dcf[h] for h in (0, 1)):
                self.err(f"TS halves valid {ok}: {sym.hex()} (DC Balance {dc0})")
            if any(dcf):
                body = pam4.Kind.HALF if ts0 else pam4.Kind.SCR
                alt = [before._sym(lv[4 * k:4 * k + 4], pam4.Kind.RAW if k in (0, 8) else body) for k in range(16)]
                x = 0
                for v in (raw[0],) + tuple(want):
                    x ^= v
                for h in (0, 1):
                    if dcf[h] and (alt[8 * h + 7] & mask) != (x & mask):
                        self.err(f"DC Balance symbol in half {h} with running DC Balance {dc0}")
        for h in (0, 1):
            got = bytes(x & mask for x in sym[8 * h + 1:8 * h + 7])
            if got != bytes(x & mask for x in want):
                self.err(f"TS half {h} symbols 1-6 {got.hex()}, asked for {bytes(want).hex()}")
        for x in lv:
            self.dc = max(-511, min(511, self.dc + pam4.DC_VALUE[x]))
        self.env.event(self, "ts", mode=mode)
        self.buf = []

    def _eieos(self):
        self.rx.hold(self._levels())
        self.rx.reseed()
        if self.prev_stream:
            self.dc = 0
        self.prev_stream = False
        self.env.event(self, "eieos")
        self.buf = []

    def _eios(self):
        self.eios = True
        self.env.event(self, "eios")
        self.buf = []

    def _skp(self, raw: bytes):
        if raw[:32] != pam4.skp(0)[:32]:
            self.err(f"bad SKP body {raw[:32].hex()}")
        inp = self.buf[-1][2]
        pl = int.from_bytes(raw[32:], "little")
        if inp["mode"] == TX_TS0:
            if raw[32:] != bytes([0xF0] * 8):
                self.err("SKP payload while TS0 is sent must be F0h")
        else:
            want = pam4.lfsr_payload(self.par, self.rx.lfsr.state)
            if pl != want:
                self.err(f"SKP payload {pl:016x}, expected {want:016x} (parity {self.par})")
        self.rx.hold(self._levels())
        self.par = 0
        self.env.event(self, "skp")
        self.buf = []
        if self.after_sds:
            self.stream, self.flits = True, 0
            self.prev_stream = True
        self.after_sds = False

    def _flit(self):
        data = self.rx.data(self._levels())
        for b in self.rx.scrambled:
            self.par ^= bin(b).count("1") & 1
        self.env.flit_part(self, data)
        self.flits += 1
        self.buf = []

    def _os_slot(self, raw: bytes, n: int):
        if raw[0] == 0xF0 and raw[1] == 0x0F:
            if n == 5:
                self.flits = 0
                self._skp(raw)
                self.stream = True
                self.prev_stream = True
        elif n == 2:
            if raw[:16] == pam4.eieos():
                self.stream = False
                self.prev_stream = True
                self._eieos()
                self.env.event(self, "stream_end")
            elif raw[:16] == pam4.eios():
                self.stream = False
                self._eios()
                self.env.event(self, "stream_eios")
            else:
                self.err(f"Ordered Set slot after {self.flits} flits holds {raw.hex()}")
                self.buf = []


class Env:
    def __init__(self, dut, cfg):
        self.dut, self.cfg = dut, cfg
        self.rng = random.Random(cfg["seed"])
        self.errors: list[str] = []
        self.width = cfg["width"]
        self.os_flits = OS_FLITS[self.width]
        self.flit_words = 32 // self.width
        self.precode = False
        lanes = cfg["lanes"]
        order = list(range(self.width))
        self.rng.shuffle(order)
        self.logical = {p: order[i] for i, p in enumerate(lanes)}
        self.chk = {p: LaneChecker(self, p, self.logical[p]) for p in lanes}
        self.taken: list[bytes] = []
        self.rx_parts: dict[int, list[bytes]] = {p: [] for p in lanes}
        self.flits_rx: list[bytes] = []
        self.dc_symbols = 0
        self.log: list[tuple[str, int]] = []      # (event, cycle) from Lane of logical 0
        self.ts_since_eieos = 0
        self.eieos_req_pending = False
        self.blocks = 0
        self.cyc = 0
        self.prev_kind = ""
        self.skps_sched = 0
        self.four = False             # an EIEOSQ is four EIEOS
        self.group = 0                # back-to-back EIEOS before TS
        self.groups4 = 0

    def event(self, lc: LaneChecker, kind: str, mode=None):
        """Schedule checks, on the Lane with logical number 0."""
        if lc.logical != 0:
            return
        self.log.append((kind, self.cyc))
        if kind == "eieos" and self.prev_kind != "stream_end":
            self.group += 1
            if self.group == 1:              # decided when the first one starts
                self.four = lc.buf[0][2]["mode"] == TX_TS0
        elif self.group:
            if self.group != (4 if self.four else 1):
                self.errors.append(f"cycle {self.cyc}: {self.group} EIEOS back to back (eieos4_i {self.four})")
            self.groups4 += self.group == 4
            self.group = 0
        if kind == "ts":
            start = lc.buf[0][0] if lc.buf else self.cyc
            if self.eieos_req_pending and start >= self.eieos_req_cyc:
                self.errors.append(f"cycle {self.cyc}: TS sent before the EIEOS that was asked for")
            self.ts_since_eieos += 1
            if self.ts_since_eieos > 32:
                self.errors.append(f"cycle {self.cyc}: {self.ts_since_eieos} TS without an EIEOS")
        if kind in ("eieos", "stream_end"):
            self.ts_since_eieos = 0
            self.eieos_req_pending = False
        # Blocks since the last SKP outside a Data Stream (§4.2.8.4: a SKP every 740-750 Blocks)
        if kind in ("ts", "eieos"):
            self.blocks += 1
        elif kind == "sds":
            self.blocks += 2
        if self.blocks > 750:
            self.errors.append(f"cycle {self.cyc}: {self.blocks} Blocks without a SKP")
            self.blocks = 0
        if kind == "skp":
            forced = self.prev_kind in ("sds", "stream_end") or lc.stream
            if not forced and not 740 <= self.blocks <= 750:
                self.errors.append(f"cycle {self.cyc}: SKP {self.blocks} Blocks after the previous one")
            self.blocks = 0
            self.skps_sched += not forced
        if kind != "eieos" or self.prev_kind != "stream_end":
            self.prev_kind = kind

    def flit_part(self, lc: LaneChecker, data: bytes):
        self.rx_parts[lc.phys].append(data)
        if all(self.rx_parts[p] for p in self.chk):
            f = bytearray(256)
            for p in self.chk:
                d = self.rx_parts[p].pop(0)
                for k, x in enumerate(d):
                    f[k * self.width + self.logical[p]] = x
            self.flits_rx.append(bytes(f))


@cocotb.test()
async def tx64(dut):
    cfg = json.loads(os.environ["TX64_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    env = Env(dut, cfg)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    lanes = cfg["lanes"]
    wl = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4}[env.width]
    dut.rst_n.value = 0
    dut.mode_i.value = TX_EI
    dut.eieos_req_i.value = 0
    dut.ts_cnt_clr_i.value = 0
    dut.eieos4_i.value = 0
    dut.precode_i.value = 0
    dut.lane_on_i.value = sum(1 << p for p in lanes)
    dut.logical_i.value = sum(env.logical.get(p, 0) << (4 * p) for p in range(NL))
    dut.wlog2_i.value = wl
    dut.flit_i.value = 0
    dut.ts_sym_i.value = 0
    await FallingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    ts_sym = {p: env.rng.randbytes(6) for p in range(NL)}
    flit = env.rng.randbytes(256)
    # scenario: (mode, cycles, precode, eieos_req at start)
    plan = []
    for pre in cfg["precode"]:
        plan += [(TX_EI, 20, pre, False), (TX_TS1, 3000, pre, True), (TX_TS2, 400, pre, False),
                 (TX_TS0, 2500, pre, True), (TX_TS1, 200, pre, True), (TX_FLIT, cfg["stream_words"], pre, False),
                 (TX_TS1, 2000, pre, True), (TX_EI, 30, pre, False), (TX_TS1, 100, pre, True),
                 (TX_FLIT, 200 + env.rng.randrange(1000), pre, False), (TX_EI, 1800, pre, False),
                 # the mode leaves TX_EI early: the EIOS is sent, so 20 ns of Electrical Idle follow
                 (TX_TS1, 91, pre, True), (TX_EI, 3, pre, False), (TX_TS1, 90, pre, True), (TX_EI, 40, pre, False),
                 # the mode leaves TX_FLIT during the SDS pair: the Data Stream still runs to its first slot
                 (TX_TS1, 91, pre, True), (TX_FLIT, 4, pre, False), (TX_TS1, 1900, pre, False),
                 (TX_EI, 40, pre, False)]
    for mode, cycles, pre, req in plan:
        for k in range(cycles):
            env.cyc += 1
            if k == 0:
                dut.eieos4_i.value = int(mode == TX_TS0)
                env.precode = bool(pre) if mode == TX_EI else env.precode
                dut.precode_i.value = (1 << NL) - 1 if pre else 0
                dut.mode_i.value = mode
                # the LTSSM clears the Lane mask together with the mode on the way to Detect
                dut.lane_on_i.value = 0 if mode == TX_EI else sum(1 << p for p in lanes)
                if req:
                    dut.eieos_req_i.value = 1
                    env.eieos_req_pending = True
                    env.eieos_req_cyc = env.cyc
            elif k == 1:
                dut.eieos_req_i.value = 0
            if env.rng.random() < 0.01:                     # TS contents change from time to time
                for p in range(NL):
                    ts_sym[p] = env.rng.randbytes(6)
            dut.ts_sym_i.value = sum(int.from_bytes(ts_sym[p], "little") << (48 * p) for p in range(NL))
            dut.flit_i.value = int.from_bytes(flit, "little")
            await Timer(100, unit="ps")
            if int(dut.flit_take_o.value):
                env.taken.append(flit)
                flit = env.rng.randbytes(256)
            data = int(dut.tx_data_o.value)
            ei = int(dut.tx_elec_idle_o.value)
            inp = dict(mode=mode, ts_sym={p: ts_sym[p] for p in range(NL)})
            for p in range(NL):
                w = (data >> (80 * p)) & ((1 << 80) - 1)
                levels = pam4.bytes_to_levels(bytes((w >> (10 * j)) & 0xFF for j in range(8)))
                idle = (ei >> (4 * p)) & 3 == 3
                if p in env.chk:
                    env.chk[p].word(env.cyc, levels, idle, inp)
                elif not idle:
                    env.errors.append(f"cycle {env.cyc}: lane {p} outside the Link is not idle")
            await FallingEdge(dut.clk)
    # ---- checks
    assert not env.errors, "\n".join(env.errors[:20])
    n = len(env.flits_rx)
    assert n > 2 * env.os_flits and env.flits_rx == env.taken[:n], \
        f"{n} flits rebuilt, {len(env.taken)} taken; first mismatch at " \
        f"{next((i for i in range(n) if env.flits_rx[i] != env.taken[i]), None)}"
    kinds = [k for k, _ in env.log]
    assert kinds.count("stream_end") == 2 * len(cfg["precode"]), kinds.count("stream_end")
    assert kinds.count("sds") == 3 * len(cfg["precode"])
    assert kinds.count("stream_eios") == len(cfg["precode"]), kinds.count("stream_eios")
    assert kinds.count("eios") == 5 * len(cfg["precode"]), kinds.count("eios")
    assert env.dc_symbols > 0, "no TS needed a DC Balance symbol"
    assert env.groups4 >= 10 * len(cfg["precode"]), f"{env.groups4} EIEOSQ of four"
    assert env.skps_sched >= 2, "no SKP was scheduled outside a Data Stream"
    dut._log.info("flits %d, DC Balance TS %d, events %s", n, env.dc_symbols,
                  {k: kinds.count(k) for k in set(kinds)})


CASES = {
    "x4": dict(lanes=[0, 1, 2, 3], width=4, precode=[0, 1], stream_words=187 * 8 * 2 + 400),
    "x2": dict(lanes=[1, 2], width=2, precode=[1], stream_words=93 * 16 * 2 + 400),
}


@pytest.mark.parametrize("name", list(CASES))
def test_tx64(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "5")) * 100 + len(name))
    run_cocotb(filelist="dv/test/mac_blocks/tx64.f", toplevel="p6_tx64", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_tx64", testcase="tx64", expect_tests=1,
               extra_env={"TX64_CFG": json.dumps(c)})
