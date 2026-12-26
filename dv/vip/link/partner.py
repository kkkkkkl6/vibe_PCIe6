"""VIP link partner: a behavioral PCIe port at 2.5, 32 and 64 GT/s (logical PHY + LTSSM).

One tick = 4 ns = one Symbol time at 2.5 GT/s. Each tick at 2.5 GT/s the partner
  1. takes 10 bits per lane from its port, locks and decodes them, deskews the lanes and parses
     Ordered Sets and data (lane.py);
  2. runs the LTSSM (Detect, Polling, Configuration, L0, Recovery, Hot Reset; §4.2.7.1-4.2.7.5,
     §4.2.7.11; L1 and L2 with a power manager, pm.py; §4.2.7.7, §4.2.7.8); Recovery.Equalization is in eq.py;
  3. sends one symbol per lane: TS1/TS2, SKP Ordered Sets, IDLE Flits or Idle data.
At 32 and 64 GT/s it does the same for 64 bits per lane every 1/2 or 1/4 tick, with the coding of hs.py.

The port is either a channel (DirectPort) or a PIPE adapter (dv/vip/pipe). Not modeled yet:
Polling.Compliance, Loopback, Disabled, equalization redo, crosslinks, Modified TS1/TS2, upconfigure,
link width changes through Recovery, 5 / 8 / 16 GT/s, speed changes in Non-Flit Mode. A path that would enter one
of these goes to Detect and is logged as a warning.

Directed actions for tests: retrain() (Recovery from L0), change_speed() (to the highest common rate, or the next
one to equalize; needs No Equalization Needed or Equalization Bypass, §4.2.7.3.6), set_hot_reset(True) (Downstream Port: Hot Reset). The FlitLink asks for Recovery on a REPLAY_NUM rollover (flit_link.recovery_req).
"""

from __future__ import annotations

import logging
import random
from collections import deque
from dataclasses import replace
from itertools import islice
from typing import Callable, Protocol

from dv.cov import func
from refmodel import flit as flitmodel
from refmodel.tlp import NOP_DW

from .codec import EIOS, LFSR_SEED, SKP_OS, TrainingSet, lfsr_table, rate_id
from .config import LinkConfig, Role
from .eq import Equalizer
from .hs import HsRx, HsTx
from .lane import LaneParser, LaneRx, LaneTx
from .rates import NAME, R2G5, R32G, R64G, STEP_BITS, STEP_TICKS, top_rate

# LTSSM states
DETECT_QUIET = "Detect.Quiet"
DETECT_ACTIVE = "Detect.Active"
POLLING_ACTIVE = "Polling.Active"
POLLING_CONFIG = "Polling.Configuration"
CFG_LW_START = "Configuration.Linkwidth.Start"
CFG_LW_ACCEPT = "Configuration.Linkwidth.Accept"
CFG_LN_WAIT = "Configuration.Lanenum.Wait"
CFG_LN_ACCEPT = "Configuration.Lanenum.Accept"
CFG_COMPLETE = "Configuration.Complete"
CFG_IDLE = "Configuration.Idle"
L0 = "L0"
RCV_LOCK = "Recovery.RcvrLock"
RCV_CFG = "Recovery.RcvrCfg"
RCV_IDLE = "Recovery.Idle"
RCV_SPEED = "Recovery.Speed"
RCV_EQ = "Recovery.Equalization"
HOT_RESET = "Hot Reset"
L1 = "L1"
L2 = "L2"
STATES = (DETECT_QUIET, DETECT_ACTIVE, POLLING_ACTIVE, POLLING_CONFIG, CFG_LW_START, CFG_LW_ACCEPT,
          CFG_LN_WAIT, CFG_LN_ACCEPT, CFG_COMPLETE, CFG_IDLE, L0, RCV_LOCK, RCV_CFG, RCV_IDLE, HOT_RESET, RCV_SPEED,
          RCV_EQ, L1, L2)
_TS2_STATES = (POLLING_CONFIG, CFG_COMPLETE, RCV_CFG)
_RCV_STATES = (RCV_LOCK, RCV_CFG, RCV_IDLE, HOT_RESET, RCV_SPEED, RCV_EQ)
_CFG_STATES = (CFG_LW_START, CFG_LW_ACCEPT, CFG_LN_WAIT, CFG_LN_ACCEPT, CFG_COMPLETE)

IDLE_FLIT = flitmodel.build(NOP_DW * flitmodel.TLP_DW, bytes(6))  # Table 4-16: NOP TLPs, DLP all 0


class Port(Protocol):
    def rx_chunk(self, n: int) -> list[tuple[int, int]]: ...
    def tx_chunk(self, chunks: list[tuple[int, int]], n: int) -> None: ...
    def start_detect(self) -> None: ...
    def detect_result(self) -> list[bool] | None: ...
    def set_power(self, p: str) -> None: ...
    def power_ready(self) -> bool: ...
    def set_rate(self, rate: int) -> None: ...      # called with this side's transmitters in Electrical Idle


class LinkPartner:
    def __init__(self, cfg: LinkConfig, port: Port) -> None:
        self.cfg = cfg
        self.port = port
        self.log = logging.getLogger(f"vip.{cfg.name}")
        n = self.n = cfg.num_lanes
        self.lane_tx = [LaneTx() for _ in range(n)]
        self.lane_rx = [LaneRx() for _ in range(n)]
        self.parser = [LaneParser() for _ in range(n)]
        self.fifo: list[deque] = [deque() for _ in range(n)]
        self.delay = [0] * n
        self._tab = lfsr_table()
        self.tx_lfsr = LFSR_SEED
        self.my_rate_id = rate_id(cfg.flit_mode, cfg.link_speeds)
        self.t = 0
        self.history: list[tuple[int, str]] = []
        self.transitions: set[tuple[str, str]] = set()
        self.warnings: list[str] = []
        self.stats = func.Stats("ltssm", dict(polarity_flips=0, rx_os_errors=0, flits_rx=0, flits_bad=0, idle_flits_rx=0,
                          flits_tx=0, lane_misaligned=0, flit_cut=0, l0_errors=0, deskews=0, recoveries=0,
                          hot_resets=0, speed_changes=0, eq_runs=0, framing_errors=0, streams_rx=0, eios_rx=0))
        self.on_state: list[Callable[[str, str], None]] = []
        self.eios_tail = 0      # tests, 2.5 GT/s: up to so many random Symbols after the EIOS for L1 or L2, on each Lane others
        self.tail: dict[int, int] = {}
        self.tail_rng, self.tail_syms = random.Random(11), 0
        self.cut_flit = False   # tests, 2.5 GT/s: TS1 of a Recovery start in the middle of a flit, not after it
        self.sym_error = None   # tests, 2.5 GT/s: (unit kind, symbol in the unit, Lane, 10-bit code, disparity) -> bits to flip
        self.l0p = None         # optional L0p controller (l0p.py): Link width changes in L0
        self.pm = None          # optional power manager (pm.py): agrees to enter L1 or L2
        self.flit_link = None   # optional FlitLink (flit retry + Data Link Layer); None: IDLE Flits only
        self.retrain_req = False     # directed: go to Recovery from L0
        self.hot_reset_req = False   # directed (Downstream Port): Hot Reset
        self.speed_req = False       # directed: change to the highest common rate
        self.l2_leave = False        # directed: from L2 to Detect
        self.rate = R2G5
        self.new_rate: int | None = None      # the line rate changes after this step
        self.eq = Equalizer(self)
        self.hs_rx: dict[int, HsRx] = {}
        self.hs_tx: HsTx | None = None
        self.due = 0.0               # line time not used yet
        self.last_rx_t = 0           # last tick a configured lane was not electrically idle
        self.going_low: str | None = None      # in L0: our EIOS goes out, then L1 or L2
        self.low_armed = False       # L1, L2: all lanes were idle
        self.l0_ts_rx = False        # a TS arrived on a configured lane in L0
        self.state = ""
        self.unit_kind, self.unit_cols, self.unit_len, self.upos = "EI", [None] * n, 1, 1
        self.since_skp = 0
        self._reset_link()
        self._goto(DETECT_QUIET)

    # ================================================================ public view
    @property
    def width(self) -> int:
        return len(self.cfg_lanes)

    @property
    def in_l0(self) -> bool:
        return self.state == L0

    # ================================================================ state bookkeeping
    def _reset_link(self) -> None:
        n = self.n
        self.link_up = False
        self.flit_mode_enabled = False
        self.active = [False] * n          # lanes that detected a receiver
        self.link_num: int | None = None
        self.lw_lanes: set[int] = set()    # USP: lanes sending the selected Link number
        self.tx_lane: dict[int, int] = {}  # Lane numbers being sent (physical lane -> number)
        self.cfg_lanes: list[int] = []     # configured lanes (physical)
        self.logical: dict[int, int] = {}  # physical -> logical lane, set in Configuration.Complete
        self.phys_of: list[int] = []       # logical -> physical
        self.rx_flit_ok = [False] * n
        self.partner_rate_id: int | None = None
        self.last_ts: list[TrainingSet | None] = [None] * n
        self.last_ts_com: list[int | None] = [None] * n
        self.last_ts_emit: list[int] = [-1] * n
        self.delay = [0] * n
        self.deskew_done = False
        self._deskew_t: int | None = None
        self.flit_buf = bytearray()
        self.det_first: list[bool] | None = None
        self.det_retry_at: int | None = None
        self.i2r = 0                       # idle_to_rlock_transitioned
        self.hr_directed = False           # Hot Reset bit seen in the TS2 of Recovery.RcvrCfg
        self.eq.reset()
        self.dsc = False                   # directed_speed_change
        self.csr = False                   # changed_speed_recovery
        self.succ = False                  # successful_speed_negotiation
        self.entry_rate = R2G5             # rate at which Recovery was entered
        self.rx_idle = [True] * n
        self.rx_eios = False
        self.frame_err = False
        self.l0p_capable = False           # both ends set the L0p Capability bit (§4.2.7.3.5)
        self.rx_act: list[int] = []        # lanes that carry the received Data Stream, by logical number
        self.segs: dict[int, deque] = {}   # per lane: bytes between two slots, and what else a slot held
        self.joining: set[int] = set()     # L0p: activated lanes whose stream has started

    def _goto(self, new: str) -> None:
        old = self.state
        if old:
            self.transitions.add((old, new))
        self.state = new
        self.t_enter = self.t
        self.history.append((self.t, new))
        self.log.debug("t=%d %s -> %s", self.t, old, new)
        n = self.n
        self._clear_hist()
        self.ts_tx = 0
        self.rx_any_ts = False
        self.rx_ts2 = False
        self.ts_tx_after_rx = 0
        self.ts2_tx_after_rx2 = 0
        self.ei_exit = [False] * n
        self.settle_t: int | None = None
        self.idle_rx_consec = 0
        self.idle_rx_any = False
        self.idle_tx_after_rx = 0
        self.pc_rx8 = False      # Polling.Configuration: eight consecutive TS2 seen
        self.rc_rx8 = False      # Recovery.RcvrCfg: the same (speed_change 0), and their Hot Reset bit
        self.rc_rx8_hr = False
        self.rx_own = False      # Recovery.RcvrLock: a TS with our Link / Lane numbers arrived
        self.rx_sc = 0           # ... and its speed_change bit
        self.hr_t = self.t       # Hot Reset: start of the 2 ms timer
        self.sc_rx: set[int] = set()   # Recovery.RcvrCfg: lanes that received a TS2 with speed_change = 1
        self.sc_tx = 0           # ... and TS2 sent with speed_change = 1 since the first
        self.sc8_t: float | None = None     # ... and when the first lane had eight of them
        self.rx_ts0 = self.rx_ts1_after = False     # Recovery.Equalization: TS0, then TS1 received
        self.speed_t: float | None = None   # Recovery.Speed: start of the 800 ns / 6 us of Electrical Idle
        self.rx_eios = False
        self.dirty = True
        if new in (CFG_IDLE, RCV_IDLE) and self.flit_link is not None:
            self.flit_link.enter_idle_handshake()      # §4.2.3.4.2.1.1
        if new == DETECT_QUIET:
            self.new_rate = R2G5                   # §4.2.7.1.1: 2.5 GT/s in Detect
            self._reset_link()
            self.port.set_power("P1")
            if self.flit_link is not None:
                self.flit_link.set_link(False, False)
        elif new == DETECT_ACTIVE:
            self.port.start_detect()
        elif new == POLLING_ACTIVE:
            self.port.set_power("P0")
        elif new == CFG_LN_WAIT:
            self.entry_lane = [ts.lane if ts else None for ts in self.last_ts]
        elif new == CFG_COMPLETE:
            self.deskew_done = False
            self._deskew_t = None
        elif new == CFG_IDLE:
            self.link_up = True
        elif new == CFG_LW_START and old in _RCV_STATES:
            # §4.2.7.3.1: from Recovery, the lanes of the configured Link are the active lanes
            self.active = [i in self.logical for i in range(n)]
        elif new == L0:
            self.i2r = 0                           # §4.2.7.3.6, §4.2.7.4.5
            if self.cfg.role == Role.DOWNSTREAM and self.cfg.eq_auto and self.flit_mode_enabled and \
                    self.eq.next_rate() is not None:
                self.speed_req = True              # §4.2.4: the Downstream Port starts the change
        elif new in (L1, L2):
            self.port.set_power("P1")
        elif new == RCV_LOCK:
            self.succ = False
            if old == L1:
                self.port.set_power("P0")
                self._relock()
            if old not in (RCV_SPEED, RCV_EQ):
                self.csr = False
                self.entry_rate = self.rate
            if old == L0:
                self.stats["recoveries"] += 1
        elif new == RCV_CFG:
            self.deskew_done = False               # §4.2.7.4.4: deskew before leaving (8b/10b)
            self._deskew_t = None
        elif new == RCV_EQ:
            self.eq.enter()
        elif new == RCV_SPEED:
            self.eios_sent = False
        elif new == RCV_IDLE:
            self.dsc = self.csr = False            # §4.2.7.4.4
        elif new == HOT_RESET:
            self.stats["hot_resets"] += 1
            self.link_up = False                   # §4.2.7.11: LinkUp = 0b
            if self.flit_link is not None:
                self.flit_link.set_link(False, False)
        self.going_low, self.low_armed = None, False
        if old == L0 and self.l0p is not None:
            self.l0p.reset()
        if new not in (RCV_LOCK, RCV_EQ):
            self.eq.after_eq = False
        if new != RCV_EQ:
            self.eq.phase = -1
        if self.hs_tx is not None and new == RCV_LOCK and old == RCV_EQ:
            self.hs_tx.eieos_due = True
        elif self.hs_tx is not None and new in (RCV_LOCK, CFG_LW_START):
            self.hs_tx.eieos_due = True            # §4.2.5.3: an EIEOSQ before the first TS1
            self.hs_tx.four = new == RCV_LOCK and old in (RCV_SPEED, L1) and self.rate == R64G
        if new == L0:
            func.hit("width", f"{func.RATE[self.rate]}/x{self.width}")
        for fn in self.on_state:
            fn(old, new)

    def _clear_hist(self) -> None:
        self.hist: list[deque] = [deque(maxlen=16) for _ in range(self.n)]

    def _free_eieos(self, on: bool) -> None:
        """We set Reset EIEOS Interval Count: the other side stops sending EIEOS."""
        for rx in self.hs_rx.values():
            rx.want_free = on
            rx.free |= on

    def _warn(self, msg: str) -> None:
        self.warnings.append(f"t={self.t} {self.state}: {msg}")
        self.log.warning("%s: %s", self.state, msg)

    def _to_detect(self, why: str) -> None:
        self._warn(f"to Detect ({why})")
        self._goto(DETECT_QUIET)

    # ================================================================ tick
    def advance(self, ticks: float) -> None:
        """Run for this much line time."""
        self.due += ticks
        while self.due >= STEP_TICKS[self.rate]:
            self.due -= STEP_TICKS[self.rate]
            self.tick()

    def tick(self) -> None:
        """One step at the present rate: a Symbol time at 2.5 GT/s, 64 bits per lane at 32 and 64 GT/s."""
        if self.rate == R2G5:
            self._tick_lo()
        else:
            self._tick_hs()
        if self.new_rate is not None:
            rate, self.new_rate = self.new_rate, None
            if rate != self.rate:
                self._set_rate(rate)

    def _tick_lo(self) -> None:
        chunks = self.port.rx_chunk(10)
        self.rx_data: dict[int, int] = {}
        self._os_seen = False
        t = self.t
        for i, (bits, valid) in enumerate(chunks):
            rx = self.lane_rx[i]
            self.rx_idle[i] = not valid
            if valid:
                self.ei_exit[i] = True
                if i in self.logical:
                    self.last_rx_t = t
            elif not rx.locked and not rx.vbuf and not self.fifo[i]:
                continue
            syms = rx.push(bits, valid, 10)
            fifo = self.fifo[i]
            for s in syms:
                fifo.append((s, t))
            # the end of the signal: take the rest of the EIOS out of the deskew FIFO
            d = self.delay[i] if valid or self.state != RCV_SPEED else 0
            while len(fifo) > d:
                s, ta = fifo.popleft()
                for ev in self.parser[i].feed(s, ta):
                    self._rx_event(i, ev)
        if self.rx_data or self._os_seen:
            self._rx_symbol_time()
        self._l0_requests()
        self._step()
        self._tx()
        self.t += 1

    def _l0_requests(self) -> None:
        if self.state == L0 and (self.going_low or self.retrain_req or self.hot_reset_req or self.speed_req or self._ei_inferred() or
                                 (self.flit_link is not None and self.flit_link.recovery_req)):
            self.dirty = True

    # ================================================================ 32 and 64 GT/s
    def _set_rate(self, rate: int) -> None:
        """New line rate, both directions; every transmitter is in Electrical Idle."""
        self.log.info("t=%s %s: %s -> %s", self.t, self.state, NAME[self.rate], NAME[rate])
        self.rate = rate
        self.port.set_rate(rate)
        self.hs_rx, self.hs_tx = {}, None
        self._all_lanes()
        self.flit_buf = bytearray()
        if rate != R2G5:
            eq = self.eq
            self.hs_rx = {i: HsRx(rate, self.logical[i], self.width, eq.rx_precode[rate]) for i in self.cfg_lanes}
            self.hs_tx = HsTx(rate, self.cfg_lanes, self.logical, eq.tx_precode[rate])
            self.hs_tx.side_ts = self._side_ts
            eq.enter_rate(rate, self.cfg_lanes)
            return
        self.t = -(-self.t // 1)
        for i in range(self.n):                    # polarity stays (§4.2.5.5)
            self.lane_rx[i].reset()
            self.parser[i].reset()
            self.fifo[i].clear()
        self.unit_kind, self.unit_cols, self.unit_len, self.upos = "EI", [None] * self.n, 1, 1

    def _all_lanes(self) -> None:
        """The received Data Stream uses, or will use, the configured width."""
        self.rx_act = sorted(self.cfg_lanes, key=lambda i: self.logical[i])
        self.segs = {i: deque() for i in self.cfg_lanes}
        self.joining.clear()
        for rx in self.hs_rx.values():
            rx.set_width(self.width)

    def _side_ts(self, lanes: list[int], ts2: bool) -> dict[int, TrainingSet]:
        """L0p: the TS for lanes being activated, as in Recovery (§4.2.6.7)."""
        return {i: TrainingSet(2 if ts2 else 1, self.link_num, self.logical[i], self.my_rate_id, 0) for i in lanes}

    def _relock(self) -> None:
        """The receivers start again after Electrical Idle, at the same rate."""
        self.flit_buf = bytearray()
        self._all_lanes()
        if self.rate != R2G5:
            pre = self.eq.rx_precode[self.rate]
            self.hs_rx = {i: HsRx(self.rate, self.logical[i], self.width, pre) for i in self.cfg_lanes}
        for i in range(self.n):
            self.lane_rx[i].reset()
            self.parser[i].reset()
            self.fifo[i].clear()

    def _tick_hs(self) -> None:
        rate = self.rate
        chunks = self.port.rx_chunk(STEP_BITS[rate])
        for i, rx in self.hs_rx.items():
            bits, valid = chunks[i]
            self.rx_idle[i] = not valid
            if valid:
                self.ei_exit[i] = True
                self.last_rx_t = self.t
            elif rx.idle:
                continue
            if self.lane_rx[i].invert:
                bits ^= valid
            for ev in rx.push(bits, valid):
                self._hs_event(i, ev)
        self._hs_flits()
        if self.l0p is not None and self.state == L0:
            self.l0p.step()
        self._l0_requests()
        tx = self.hs_tx
        if tx.four and (all(self.ei_exit[i] for i in self.cfg_lanes) or
                        any(self._consec(i, 2, lambda ts: ts.kind == 1) for i in self.cfg_lanes)):
            tx.four = False                        # §4.2.5.3
        self._step()
        out = [(0, 0)] * self.n
        if self.new_rate is None:                  # else: Electrical Idle, the rate changes after this step
            sent = tx.ts_sent
            for i, w in tx.word(self._hs_want).items():
                out[i] = w
            if tx.ts_sent != sent:
                self._count_ts()
                self.eq.ts_made()
            self.port.sending_ts0(tx.ts0)
            self.ts2_tx_after_rx2 = min(self.ts2_tx_after_rx2, tx.ts_run)   # not interrupted by an EIEOS
        self.port.tx_chunk(out, STEP_BITS[rate])
        self.t += STEP_TICKS[rate]

    def _hs_event(self, i: int, ev: tuple) -> None:
        kind = ev[0]
        if kind == "D":
            if self.segs[i] and isinstance(self.segs[i][-1], bytearray):
                self.segs[i][-1] += ev[1]
            return
        self.dirty = True
        if kind == "TS":
            ts = ev[1]
            if ts.kind == 1 and self.state in (RCV_LOCK, RCV_EQ):
                self.eq.check_ts1(i, ts)
            if self.state == RCV_EQ:
                self._eq_eieos(i, ts)
            if self.rate == R64G and self.state in (RCV_LOCK, RCV_EQ, RCV_CFG, RCV_IDLE):
                # Table 4-28: no numbers in Recovery; in Recovery.Idle symbols 1 and 2 can be PAD
                pad = self.state == RCV_IDLE and ts.link is None and ts.lane is None
                ts = replace(ts, link=None if pad else self.link_num, lane=None if pad else self.logical[i])
            if self.state == RCV_CFG and ts.kind == 2 and not self.rx_ts2:
                self.hs_tx.restart_count()            # §4.2.5.3: so that 16 TS2 follow without an EIEOS
            self._rx_ts(i, ts, None)
        elif kind == "START":
            if self.state == L0 and self.l0p is not None and i not in self.rx_act:
                self.joining.add(i)
            elif len(self.rx_act) < self.width:
                self._all_lanes()                  # a new Data Stream after Recovery: the configured width
            self.segs[i].clear()
            self.stats["streams_rx"] += 1
        elif kind == "SKP":
            if self.hs_rx[i].stream:
                self.segs[i].append(bytearray())
        elif kind == "EIEOS":
            if self.segs[i]:
                self.segs[i].append("EIEOS")
        elif kind == "EIOS":
            if self.segs[i]:
                self.segs[i].append("EIOS")
            if not (self.state == L0 and self.l0p is not None and self.l0p.expects_eios(i)):
                self.rx_eios = True
            self.stats["eios_rx"] += 1
        elif kind == "ERR":                        # Framing Error (§4.2.2.3.4, §4.2.3.2)
            self.log.info("t=%s lane %d: %s", self.t, i, ev[1])
            self.stats["framing_errors"] += 1
            self.segs[i].clear()
            if self.state == L0 and not (self.l0p is not None and self.l0p.is_side(i)):
                self.stats["l0_errors"] += 1
                self.frame_err = True

    def _eq_eieos(self, i: int, ts: TrainingSet) -> None:
        """§4.2.5.3: what sets the count of TS between two EIEOSQ to 0 in Recovery.Equalization."""
        last = self.hist[i][-1] if self.hist[i] else None
        if ts.kind == 1 and self.rx_ts0 and not self.rx_ts1_after:
            self.rx_ts1_after = True
            self.hs_tx.restart_count()
        self.rx_ts0 |= ts.kind == 0
        if self.eq.phase == (2 if self.eq.dsp else 3) and ts.eq and ts.eq.rst and last and last.eq and last.eq.rst:
            self.hs_tx.restart_count()

    def _hs_flits(self) -> None:
        segs = self.segs
        while True:
            act, w = self.rx_act, len(self.rx_act)
            k = flitmodel.FLIT_BYTES // max(w, 1)
            if not w or not all(segs[i] for i in act):
                return
            if all(len(segs[i][0]) >= k for i in act if isinstance(segs[i][0], bytearray)) and \
                    all(isinstance(segs[i][0], bytearray) for i in act):
                f = bytearray(flitmodel.FLIT_BYTES)
                for i in act:
                    f[self.logical[i]::w] = segs[i][0][:k]
                    del segs[i][0][:k]
                self.dirty = True
                self._rx_flit(bytes(f))
                continue
            # a slot: every lane has reached it
            if not all(len(segs[i]) > 1 for i in act) or not self._slot(act):
                return

    def _slot(self, act: list[int]) -> bool:
        """All lanes of the stream are at an Ordered Set slot; L0p changes the width here. False: nothing more to do yet."""
        segs = self.segs
        side = [i for i in self.cfg_lanes if i not in act]
        up = self.l0p is not None and self.l0p.state == "UP" and self.state == L0
        want = [i for i in side if self.logical[i] < self.l0p.target] if up else []
        if want and any(self.hs_rx[i].sds or i in self.joining for i in want):
            if not all(i in self.joining and segs[i] for i in want):
                return False                       # skew: the SDS says that they join here
            if any(segs[i][0] for i in act):
                self._l0p_fail("a flit was cut at the slot")
                return False
        else:
            want = []
        if any(segs[i][0] for i in act):
            self.stats["flit_cut"] += 1
        for i in act:
            segs[i].popleft()
        gone = [i for i in act if segs[i][0] == "EIOS"]
        if gone and len(gone) == len(act) or any(segs[i][0] == "EIEOS" for i in act):
            for i in act:                          # the Data Stream is over
                segs[i].clear()
            return False
        if gone and self.state != L0:              # we are in Recovery already, the other Port is still in L0 and does the
            for s in segs.values():                # change that was agreed before: the rest of its Data Stream is not used
                s.clear()
            return False
        if gone:
            if self.l0p is None or not self.l0p.rx_down(gone):
                self._l0p_fail(f"EIOS on lanes {gone} without an agreement")
                return False
            for i in gone:
                segs[i].clear()
        elif not want:
            return True
        else:
            self.l0p.rx_join(want)
        self.rx_act = [i for i in act if i not in gone] + sorted(want, key=lambda i: self.logical[i])
        self.joining.clear()
        for i in self.rx_act:
            self.hs_rx[i].set_width(len(self.rx_act))
        return True

    def _l0p_fail(self, why: str) -> None:
        self._warn(why)
        self.frame_err = True                      # §4.2.6.7: the LTSSM must enter Recovery
        for s in self.segs.values():
            s.clear()

    def _hs_want(self) -> tuple:
        """What HsTx sends next (hs.HsTx)."""
        st = self.state
        if st in (RCV_SPEED, DETECT_QUIET, DETECT_ACTIVE, L1, L2) or self.going_low or not self.port.power_ready():
            return ("EI", self._hs_flit)
        if st in (CFG_IDLE, RCV_IDLE, L0):
            return ("FLIT", self._hs_flit)
        on = self._tx_lanes()
        ctrl, rid, ts = self._ts_ctrl(), self._tx_rate_id(), {}
        for i in self.cfg_lanes:
            if not on[i]:
                continue
            kind, eq, eq_ts = 2 if st in _TS2_STATES else 1, None, None
            if st in (RCV_LOCK, RCV_EQ):
                kind, eq = self.eq.ts_fields(i)
            elif st == RCV_CFG:
                eq_ts = self.eq.eq_ts2(i)
            ts[i] = TrainingSet(kind, *self._ts_numbers(i), rid, ctrl, eq=eq, eq_ts=eq_ts)
        return ("TS", ts, st not in (RCV_LOCK, RCV_EQ, RCV_CFG), self._hs_flit)

    def _hs_flit(self) -> bytes:
        """The next flit of the Data Stream, which goes on to its next slot after the LTSSM left L0."""
        if self.state in (CFG_IDLE, RCV_IDLE, L0) and self.idle_rx_any:
            self.idle_tx_after_rx += 1
        return self._flit()

    def _flit(self) -> bytes:
        self.stats["flits_tx"] += 1
        if self.flit_link is None:
            return IDLE_FLIT
        self._set_flit_link()                      # flit retry + DLL (M6) choose the flit
        return self.flit_link.next_tx_flit()

    def _set_flit_link(self) -> None:
        eq = self.eq                               # §4.2.4: who may send DLLPs when equalization is used
        ok = not eq.bypass or (eq.next_rate() is None if eq.dsp else eq.dllp_seen)
        self.flit_link.no_dllp = eq.dsp and not ok     # the Upstream Port must wait for our first DLLP
        fl, w = self.flit_link, max(len(self.hs_tx.act) if self.hs_tx is not None else self.width, 1)
        fl.rate64 = self.rate == R64G
        fl.flit_ns = {R2G5: 1024.0, R32G: 65.0, R64G: 32.0}[self.rate] / w     # 256 bytes, 10b / 130b / 1b/1b
        fl.set_link(self.link_up, self.state == L0, ok)

    def _watch_dllp(self, dlp: dict) -> None:
        eq = self.eq
        if not eq.bypass or eq.dllp_seen or dlp["dllp_payload_type"] or not dlp["dllp_payload"]:
            return
        eq.dllp_seen = True
        if eq.dsp and (self.flit_link is None or self.flit_link.dl == "DL_Inactive"):
            self._warn("DLLP from the Upstream Port before the first one of the Downstream Port")
        elif not eq.dsp and eq.next_rate() is not None:
            self._warn("DLLP from the Downstream Port before the end of equalization")

    # ================================================================ receive
    def _rx_event(self, i: int, ev: tuple) -> None:
        kind = ev[0]
        if kind == "D":
            self.rx_data[i] = ev[1]
            return
        self.dirty = True
        if kind == "TS":
            self._rx_ts(i, ev[1], ev[2])
            self._os_seen = True
        elif kind in ("SKP", "EIOS"):
            self._os_seen = True
            if kind == "EIOS" and i in self.logical:
                self.rx_eios = True
                self.stats["eios_rx"] += 1
        elif kind == "POL":
            if not self.link_up:
                self.lane_rx[i].flip_polarity()
                self.parser[i].reset()
                self.fifo[i].clear()
                self.stats["polarity_flips"] += 1
                self.log.debug("t=%d lane %d: polarity inverted", self.t, i)
        else:  # ERR
            self.stats["rx_os_errors"] += 1
            if self.state == L0 and i in self.logical:
                self.stats["l0_errors"] += 1

    def _rx_ts(self, i: int, ts: TrainingSet, t_com: int | None) -> None:
        self.hist[i].append(ts)
        self.last_ts[i] = ts
        self.last_ts_com[i] = t_com
        self.last_ts_emit[i] = self.t
        self.rx_any_ts = True
        if ts.kind == 2:
            self.rx_ts2 = True
            if self.state == L0 and self.l0p is not None and i in self.l0p.ts2_rx:
                self.l0p.ts2_rx[i] += 1
            if ts.rate_id >> 7 and self.state == RCV_CFG and i in self.logical:
                self.sc_rx.add(i)
        if self.state == L0 and i in self.logical and not (self.l0p is not None and self.l0p.is_side(i)):
            self.l0_ts_rx = True

    def _rx_symbol_time(self) -> None:
        """Called once per tick with the data bytes of all lanes (after deskew)."""
        lanes = self.cfg_lanes
        if self._os_seen and self.flit_buf:
            self.stats["flit_cut"] += 1
            self.flit_buf = bytearray()
        if not self.rx_data or not lanes or not self.deskew_done:
            return
        if not i_in(self.rx_data, lanes):
            if any(i in self.rx_data for i in lanes):
                self.stats["lane_misaligned"] += 1
                if self.state == L0:
                    self.stats["l0_errors"] += 1
            return
        data = bytes(self.rx_data[p] for p in self.phys_of)
        self.dirty = True
        if self.flit_mode_enabled:
            self.flit_buf += data
            if len(self.flit_buf) >= flitmodel.FLIT_BYTES:
                self._rx_flit(bytes(self.flit_buf[:flitmodel.FLIT_BYTES]))
                del self.flit_buf[:flitmodel.FLIT_BYTES]
        else:
            if any(data):
                if self.idle_rx_consec < 8:
                    self.idle_rx_consec = 0
                if self.state == L0:
                    self.stats["l0_errors"] += 1
            else:
                self.idle_rx_consec += 1
                self.idle_rx_any = True

    def _rx_flit(self, f: bytes) -> None:
        self.stats["flits_rx"] += 1
        chk = flitmodel.check(f)
        if chk.valid:
            self._watch_dllp(chk.dlp)
        if self.flit_link is not None:
            self._set_flit_link()
            self.flit_link.rx_flit(f)
        idle = chk.valid and not any(chk.tlp_bytes) and not any(chk.dlp.values())
        if not chk.valid:
            self.stats["flits_bad"] += 1
            if self.state == L0:
                self.stats["l0_errors"] += 1
        if idle:
            self.stats["idle_flits_rx"] += 1
            self.idle_rx_consec += 1
            self.idle_rx_any = True
        elif self.idle_rx_consec < 2:
            self.idle_rx_consec = 0   # once 2 IDLE Flits in a row were seen, that part of the L0 rule is met

    def _consec(self, i: int, n: int, pred: Callable[[TrainingSet], bool]) -> bool:
        h = self.hist[i]
        return len(h) >= n and all(pred(ts) for ts in islice(reversed(h), n))

    def _settled(self, cond_any: bool, cond_all: bool) -> bool:
        """True when all lanes meet a condition, or some do and the others had settle_ticks to
        catch up (so lane-to-lane skew does not make the Link narrower than it can be)."""
        if cond_all:
            return True
        if not cond_any:
            self.settle_t = None
            return False
        if self.settle_t is None:
            self.settle_t = self.t
        return self.t - self.settle_t >= self.cfg.settle_ticks

    # ================================================================ LTSSM
    def _step(self) -> None:
        if not self.dirty and self.settle_t is None and self.state not in (
                DETECT_QUIET, DETECT_ACTIVE, POLLING_ACTIVE, RCV_SPEED, RCV_EQ, L1, L2):
            if self.t - self.t_enter < self._timeout_ticks():
                return
        self.dirty = False
        getattr(self, "_st_" + self.state.replace(".", "_").replace(" ", "_").lower())()

    def _timeout_ticks(self) -> int:
        st = self.state
        if st == POLLING_ACTIVE:
            return self.cfg.ticks("polling_active")
        if st == POLLING_CONFIG:
            return self.cfg.ticks("polling_config")
        if st == CFG_LW_START:
            return self.cfg.ticks("cfg_lw_start")
        if st in (CFG_LW_ACCEPT, CFG_LN_WAIT, CFG_LN_ACCEPT, CFG_COMPLETE, CFG_IDLE, RCV_IDLE, HOT_RESET):
            return self.cfg.ticks("cfg_2ms")
        if st == RCV_LOCK:
            return self.cfg.ticks("rcv_lock")
        if st == RCV_CFG:
            return self.cfg.ticks("rcv_cfg")
        if st == RCV_SPEED:
            return self.cfg.ticks("rcv_speed")
        return 1 << 62

    def _timed_out(self) -> bool:
        return self.t - self.t_enter >= self._timeout_ticks()

    def _act(self) -> list[int]:
        return [i for i in range(self.n) if self.active[i]]

    def _all_pad_ts1(self, lanes: list[int]) -> bool:
        """§4.2.7.3.2-4: all lanes receive two consecutive TS1 with Link and Lane = PAD → Detect."""
        return bool(lanes) and all(
            self._consec(i, 2, lambda ts: ts.kind == 1 and ts.link is None and ts.lane is None) for i in lanes)

    # ---------------------------------------------------------------- Detect (§4.2.7.1)
    def _st_detect_quiet(self) -> None:
        if self.t - self.t_enter >= self.cfg.ticks("detect_quiet") or any(self.ei_exit):
            self._goto(DETECT_ACTIVE)

    def _st_detect_active(self) -> None:
        if self.det_retry_at is not None:
            if self.t >= self.det_retry_at:
                self.det_retry_at = None
                self.port.start_detect()
            return
        res = self.port.detect_result()
        if res is None:
            return
        if all(res):
            self.active = list(res)
            self._goto(POLLING_ACTIVE)
        elif not any(res):
            self._goto(DETECT_QUIET)
        elif self.det_first is None:
            self.det_first = list(res)          # some lanes: wait 12 ms and detect again
            self.det_retry_at = self.t + self.cfg.ticks("detect_retry")
        elif list(res) == self.det_first:
            self.active = list(res)             # same lanes twice: train on those lanes
            self._goto(POLLING_ACTIVE)
        else:
            self._goto(DETECT_QUIET)

    # ---------------------------------------------------------------- Polling (§4.2.7.2)
    @staticmethod
    def _polling_ts(ts: TrainingSet) -> bool:
        if ts.link is not None or ts.lane is not None:
            return False
        return ts.kind == 2 or not ts.compliance_receive or ts.loopback

    def _st_polling_active(self) -> None:
        act = self._act()
        ok = [self._consec(i, 8, self._polling_ts) for i in act]
        if self.ts_tx >= self.cfg.ts1_polling and all(ok):
            self._goto(POLLING_CONFIG)
        elif self._timed_out():
            if any(ok) and self.ts_tx_after_rx >= self.cfg.ts1_polling and all(self.ei_exit[i] for i in act):
                for i, good in zip(act, ok):
                    self.active[i] = good
                self._goto(POLLING_CONFIG)
            else:
                self._to_detect("Polling.Active timeout (Polling.Compliance not modeled)")

    def _st_polling_configuration(self) -> None:
        pred = lambda ts: ts.kind == 2 and ts.link is None and ts.lane is None  # noqa: E731
        # §4.2.7.2.3: eight consecutive TS2 "are received" on any lane: once seen in this state it
        # counts, even if the partner has moved on and sends the TS1 of Configuration now
        if any(self._consec(i, 8, pred) for i in self._act()):
            self.pc_rx8 = True
        if self.pc_rx8 and self.ts2_tx_after_rx2 >= 16:
            for i in self._act():
                # Flit Mode Supported in the last TS2s this lane received (a late lane may have fewer)
                ts2 = [ts for ts in self.hist[i] if pred(ts)][-8:]
                self.rx_flit_ok[i] = bool(ts2) and all(ts.flit_mode_supported for ts in ts2)
            self._goto(CFG_LW_START)
        elif self._timed_out():
            self._to_detect("Polling.Configuration timeout")

    # ---------------------------------------------------------------- Configuration (§4.2.7.3)
    def _set_flit_mode(self, lanes) -> None:
        """§4.2.7.3.2: Flit_Mode_Enabled if both sides advertised Flit Mode in Polling.Configuration."""
        self.flit_mode_enabled = self.cfg.flit_mode and all(self.rx_flit_ok[i] for i in lanes)

    def _st_configuration_linkwidth_start(self) -> None:
        act = self._act()
        if self.cfg.role == Role.DOWNSTREAM:
            pred = lambda ts: ts.kind == 1 and ts.link == self.cfg.link_number and ts.lane is None  # noqa: E731
            if any(self._consec(i, 2, pred) for i in act):
                self.link_num = self.cfg.link_number
                self._goto(CFG_LW_ACCEPT)
                return
        else:
            pred = lambda ts: ts.kind == 1 and ts.link is not None and ts.lane is None  # noqa: E731
            got = [i for i in act if self._consec(i, 2, pred)]
            if self._settled(bool(got), len(got) == len(act)):
                self.link_num = self.hist[got[0]][-1].link
                self.lw_lanes = {i for i in got if self.hist[i][-1].link == self.link_num}
                self._goto(CFG_LW_ACCEPT)
                return
        if self._timed_out():
            self._to_detect("Configuration.Linkwidth.Start timeout")

    def _dsp_numbering(self, ok: set[int]) -> dict[int, int] | None:
        """§4.2.7.3.2.1: Lane numbers 0..w-1 on the widest group that includes lane 0 (or, with lane
        reversal, the highest lane)."""
        n = self.n
        for w in self.cfg.valid_widths:
            if all(i in ok for i in range(w)):
                return {i: i for i in range(w)}
            if self.cfg.lane_reversal and all(n - 1 - k in ok for k in range(w)):
                return {n - 1 - k: k for k in range(w)}
        return None

    def _usp_numbering(self, rx: dict[int, int]) -> dict[int, int] | None:
        """§4.2.7.3.2.2: send back the received Lane numbers (reversed if needed and supported),
        or the opposite numbers when this port cannot reverse."""
        nums = set(rx.values())
        m = next((w for w in self.cfg.valid_widths if set(range(w)) <= nums), 0)
        if not m:
            return None
        if self.cfg.lane_reversal or all(rx[i] == i for i in rx if rx[i] < m):
            return {i: rx[i] for i in rx if rx[i] < m}
        if all(i in rx for i in range(m)):
            return {i: i for i in range(m)}
        return None

    def _st_configuration_linkwidth_accept(self) -> None:
        act = self._act()
        if self._all_pad_ts1(act):
            self._to_detect("all lanes PAD in Linkwidth.Accept")
            return
        if self.cfg.role == Role.DOWNSTREAM:
            pred = lambda ts: ts.kind == 1 and ts.link == self.link_num  # noqa: E731
            ok = {i for i in act if self._consec(i, 2, pred)}
            if self._settled(bool(ok), ok == set(act)):
                numbering = self._dsp_numbering(ok)
                if numbering is None:
                    self._to_detect("no Link can be formed")
                    return
                self.tx_lane = numbering
                self._set_flit_mode(numbering)
                self._goto(CFG_LN_WAIT)
                return
        else:
            pred = lambda ts: ts.kind == 1 and ts.link == self.link_num and ts.lane is not None  # noqa: E731
            ok = {i for i in act if self._consec(i, 2, pred)}
            if self._settled(bool(ok), ok == self.lw_lanes):
                numbering = self._usp_numbering({i: self.hist[i][-1].lane for i in ok})
                if numbering is None:
                    self._to_detect("no Link can be formed")
                    return
                self.tx_lane = numbering
                self._set_flit_mode(numbering)
                self._goto(CFG_LN_WAIT)
                return
        if self._timed_out():
            self._to_detect("Configuration.Linkwidth.Accept timeout")

    def _st_configuration_lanenum_wait(self) -> None:
        act = self._act()
        if self._all_pad_ts1(act):
            self._to_detect("all lanes PAD in Lanenum.Wait")
            return
        lanes = sorted(self.tx_lane)
        changed = [i for i in act if self._consec(
            i, 2, lambda ts, i=i: ts.kind == 1 and ts.link is not None and ts.lane != self.entry_lane[i])]
        if self.cfg.role == Role.DOWNSTREAM:
            match = all(self._consec(i, 2, lambda ts, i=i: ts.kind == 1 and ts.link == self.link_num
                                     and ts.lane == self.tx_lane[i]) for i in lanes)
            all_changed = all(i in changed for i in lanes)
            if match or self._settled(bool(changed), all_changed):
                self._goto(CFG_LN_ACCEPT)
                return
        else:
            ts2 = [i for i in lanes if self._consec(i, 2, lambda ts: ts.kind == 2)]
            if ts2 or changed:
                self._goto(CFG_LN_ACCEPT)
                return
        if self._timed_out():
            self._to_detect("Configuration.Lanenum.Wait timeout")

    def _st_configuration_lanenum_accept(self) -> None:
        act = self._act()
        if self._all_pad_ts1(act):
            self._to_detect("all lanes PAD in Lanenum.Accept")
            return
        lanes = sorted(self.tx_lane)
        w = len(lanes)
        if self.cfg.role == Role.DOWNSTREAM:
            pred = lambda ts: ts.kind == 1 and ts.link == self.link_num and ts.lane is not None  # noqa: E731
            ok = {i for i in lanes if self._consec(i, 2, pred)}
            if not self._settled(bool(ok), ok == set(lanes)):
                if self._timed_out():
                    self._to_detect("Configuration.Lanenum.Accept timeout")
                return
            rx = {i: self.hist[i][-1].lane for i in ok}
            if ok == set(lanes) and all(rx[i] == self.tx_lane[i] for i in lanes):
                self._enter_complete(rx)
            elif ok == set(lanes) and self.cfg.lane_reversal and all(rx[i] == w - 1 - self.tx_lane[i] for i in lanes):
                self._enter_complete(rx)            # reversed Lane numbers: this port reverses
            else:
                good = {self.tx_lane[i] for i in ok if rx[i] == self.tx_lane[i]}
                m = next((v for v in self.cfg.valid_widths if v < w and set(range(v)) <= good), 0)
                if not m:
                    self._to_detect("no Link can be formed in Lanenum.Accept")
                    return
                self.tx_lane = {i: k for i, k in self.tx_lane.items() if k < m}
                self._goto(CFG_LN_WAIT)
        else:
            ts2 = {i for i in lanes if self._consec(i, 2, lambda ts, i=i: ts.kind == 2 and ts.link == self.link_num
                                                       and ts.lane == self.tx_lane[i])}
            any_ts2 = any(self._consec(i, 2, lambda ts: ts.kind == 2) for i in lanes)
            if any_ts2:
                if not self._settled(True, ts2 == set(lanes)):
                    return
                if ts2 == set(lanes):
                    self._enter_complete(dict(self.tx_lane))
                else:
                    self._to_detect("TS2 Lane numbers do not match in Lanenum.Accept")
                return
            pred = lambda ts: ts.kind == 1 and ts.link == self.link_num and ts.lane is not None  # noqa: E731
            ok = {i for i in act if self._consec(i, 2, pred)}
            if self._settled(bool(ok), ok >= set(lanes)):
                numbering = self._usp_numbering({i: self.hist[i][-1].lane for i in ok})
                if numbering is None:
                    self._to_detect("no Link can be formed in Lanenum.Accept")
                    return
                self.tx_lane = numbering
                self._goto(CFG_LN_WAIT)
                return
        if self._timed_out():
            self._to_detect("Configuration.Lanenum.Accept timeout")

    def _enter_complete(self, logical: dict[int, int]) -> None:
        self.logical = dict(logical)
        self.cfg_lanes = sorted(logical)
        self.phys_of = [0] * len(logical)
        for p, lg in logical.items():
            self.phys_of[lg] = p
        self._goto(CFG_COMPLETE)

    def _st_configuration_complete(self) -> None:
        lanes = self.cfg_lanes
        self._deskew()

        def pred(ts, i):
            return ts.kind == 2 and ts.link == self.link_num and ts.lane == self.logical[i]

        ok = all(self._consec(i, 8, lambda ts, i=i: pred(ts, i)) for i in lanes)
        if ok and self.ts2_tx_after_rx2 >= 16 and self.deskew_done:
            ids = {ts.rate_id for i in lanes for ts in islice(reversed(self.hist[i]), 8)}
            if len(ids) == 1:
                self.partner_rate_id = ids.pop()
                if not self.link_up:
                    self.l0p_capable = self.flit_mode_enabled and self.cfg.l0p and bool(self.partner_rate_id >> 6 & 1)
                if not self.link_up:              # §4.2.7.3.6: No Equalization Needed sent and received
                    self.eq.partner_top = top_rate(self.partner_rate_id >> 1 & 0x1F)
                    self.eq.negotiate(self._enh_link(), {ts.ctrl >> 6 for i in lanes for ts in
                                                         islice(reversed(self.hist[i]), 8)}, self._common_rate())
                self._goto(CFG_IDLE)
                return
        if self._timed_out():
            self._to_detect("Configuration.Complete timeout")

    def _deskew(self) -> None:
        """Lane-to-lane deskew on the COM of the TS2s (§4.2.5.12). Measure when each lane's COM
        arrived (before the deskew FIFO), delay the early lanes, then check that the next TS2
        completes on all lanes in the same Symbol time."""
        if self.deskew_done:
            return
        lanes = self.cfg_lanes
        if any(self.last_ts_emit[i] <= self.t_enter for i in lanes):
            return
        if self._deskew_t is None:
            arr = [self.last_ts_com[i] for i in lanes]
            if max(arr) - min(arr) > self.cfg.max_deskew:
                return                        # lanes are looking at different TS2s; try next tick
            top = max(arr)
            for i, a in zip(lanes, arr):
                self.delay[i] = top - a
            self._deskew_t = self.t
            self.stats["deskews"] += 1
            return
        emit = [self.last_ts_emit[i] for i in lanes]
        if min(emit) <= self._deskew_t + self.cfg.max_deskew:
            return
        spread = max(emit) - min(emit)
        if spread == 0:
            self.deskew_done = True
        elif spread < self.cfg.max_deskew:
            self._deskew_t = None             # still misaligned: measure again

    def _idle_done(self) -> bool:
        """L0 condition of Configuration.Idle / Recovery.Idle at 8b/10b (§4.2.7.3.6, §4.2.7.4.5)."""
        if self.flit_mode_enabled:
            return self.idle_rx_consec >= 2 and self.idle_tx_after_rx >= 4
        return self.idle_rx_consec >= 8 and self.idle_tx_after_rx >= 16

    def _idle_timeout(self) -> None:
        """2 ms in Configuration.Idle / Recovery.Idle: Recovery.RcvrLock unless
        idle_to_rlock_transitioned is FFh (set to FFh at 2.5 GT/s), else Detect."""
        if self.i2r < 0xFF:
            self.i2r = 0xFF if self.rate == R2G5 else self.i2r + 1
            self._goto(RCV_LOCK)
        else:
            self._to_detect(f"{self.state} timeout")

    def _st_configuration_idle(self) -> None:
        if self._idle_done():
            self._goto(L0)
        elif self._timed_out():
            self._idle_timeout()

    def _ei_inferred(self) -> bool:
        """§4.2.7.5: Electrical Idle on all configured lanes (no signal) for 128 µs permits Recovery."""
        return self.t - self.last_rx_t >= self.cfg.ticks("ei_infer")

    def _st_l0(self) -> None:
        """§4.2.7.5: Recovery on a received TS1/TS2, when directed, or on inferred Electrical Idle."""
        fl = self.flit_link
        why = None
        if self.rx_eios and not self.going_low:
            self.going_low = self.pm.eios() if self.pm is not None else None
            self.eios_sent = False
            if self.going_low is None:
                why = "EIOS without an agreement to enter L1 or L2"
                self._warn(why)
        elif self.going_low and self._tx_quiet():
            self._goto(L1 if self.going_low == "L1" else L2)
            return
        if why:
            pass
        elif self.l0_ts_rx:
            why = "TS received"
        elif self.frame_err:
            why = "Framing Error"
        elif self.retrain_req:
            why = "directed"
        elif self.speed_req:
            self.speed_req = False
            goal = min(self.eq.top(), top_rate(self.eq.speeds()))
            if self.flit_mode_enabled and (self.eq.noeq or self.eq.bypass) and goal not in (R2G5, self.rate):
                why = f"speed change to {NAME[goal]}"
                self.dsc = True
            else:
                self._warn("speed change not possible (same rate, or equalization needed)")
        elif self.hot_reset_req and self.cfg.role == Role.DOWNSTREAM:
            why = "directed (Hot Reset)"
        elif fl is not None and fl.recovery_req:
            why = "flit layer (REPLAY_NUM rollover / handshake timeout)"
        elif self._ei_inferred():
            why = "Electrical Idle on all lanes"
        if why:
            self.log.info("t=%d L0 -> Recovery: %s", self.t, why)
            self.l0_ts_rx = self.frame_err = False
            self.retrain_req = False
            if fl is not None:
                fl.recovery_req = False
            self._goto(RCV_LOCK)

    # ---------------------------------------------------------------- L1, L2 (§4.2.7.7, §4.2.7.8)
    def _low_exit(self) -> bool:
        idle = [self.rx_idle[i] for i in self.cfg_lanes]
        self.low_armed |= all(idle)
        return self.low_armed and not all(idle)

    def _st_l1(self) -> None:
        exit_ = self._low_exit()
        if self.t - self.t_enter < 16 or not self.port.power_ready():     # 64 ns: more than 40 ns in L1.Idle
            return
        if exit_ or (self.pm is not None and self.pm.wake()):
            if not exit_ and self.pm is not None:
                self.pm.stats["wakes"] += 1
                func.hit("pm_event", "wakes")
            self._goto(RCV_LOCK)

    def _st_l2(self) -> None:
        if self._low_exit() or self.l2_leave:
            self.l2_leave = False
            self._goto(DETECT_QUIET)

    # ---------------------------------------------------------------- Recovery (§4.2.7.4)
    def _own(self, i: int, ts: TrainingSet) -> bool:
        """The Link and Lane numbers set in Configuration, as lane i sends them."""
        return ts.link == self.link_num and ts.lane == self.logical.get(i)

    def _st_recovery_rcvrlock(self) -> None:
        lanes = self.cfg_lanes
        if self.rate != R2G5 and not self.eq.dsp and (
                all(self._consec(i, 8, lambda ts: ts.kind == 0) for i in lanes) and self.csr or
                all(self._consec(i, 8, lambda ts, i=i: ts.kind == 1 and self._own(i, ts) and not ts.rate_id >> 7 and
                                 ts.eq.ec != 0) for i in lanes)):
            self._goto(RCV_EQ)
            return
        for i in lanes:
            ts = self.last_ts[i]
            if ts is not None and self.last_ts_emit[i] > self.t_enter and self._own(i, ts):
                self.rx_own, self.rx_sc = True, ts.rate_id >> 7
        if any(self._consec(i, 8, lambda ts: ts.kind == 1 and ts.rate_id >> 7 == 1) for i in lanes):
            self.dsc = True
        # eight consecutive TS1/TS2, our numbers, speed_change = directed_speed_change
        pred = lambda ts, i: ts.kind and self._own(i, ts) and ts.rate_id >> 7 == self.dsc and (  # noqa: E731
            ts.eq is None or ts.eq.ec == 0)
        if all(self._consec(i, 8, lambda ts, i=i: pred(ts, i)) for i in lanes):
            self._goto(RCV_CFG)
        elif self._timed_out():
            # 24 ms: on with a speed change that some lanes see; else give this rate up; else, at 2.5 GT/s,
            # Configuration if a TS with our numbers and speed_change = 0 arrived; else Detect
            if any(self._consec(i, 8, lambda ts, i=i: self._own(i, ts) and ts.rate_id >> 7 == 1 and (
                    self.rate != R2G5 or ts.rate_id >> 2 & 1 == 1)) for i in lanes):
                self._goto(RCV_CFG)
            elif self.rate != R2G5 or self.csr:
                self._goto(RCV_SPEED)
            elif self.rx_own and not self.rx_sc and not self.dsc:
                self._goto(CFG_LW_START)
            else:
                self._to_detect("Recovery.RcvrLock timeout")

    def _st_recovery_rcvrcfg(self) -> None:
        lanes = self.cfg_lanes
        if self.rate == R2G5:
            self._deskew()
        # speed change: eight identical TS2 with speed_change = 1 on any lane, 32 (128) such TS2 sent; EQ TS2 are
        # needed on all lanes, or on any lane for 1 ms (§4.2.7.4.4 i-iv)
        sc = [i for i in lanes if self.dsc and self._consec(
            i, 8, lambda ts, i=i: ts.kind == 2 and self._own(i, ts) and ts.rate_id >> 7 == 1) and (
            self.rate != R2G5 or self.hist[i][-1].rate_id >> 2 & 1) and len(
            {(ts.rate_id, ts.eq_ts) for ts in islice(reversed(self.hist[i]), 8)}) == 1]
        if sc:
            if self.sc8_t is None:
                self.sc8_t = self.t
            std = any(self.hist[i][-1].eq_ts is None for i in sc)
            if (std or len(sc) == len(lanes) or self.t - self.sc8_t >= self.cfg.ticks("rcv_eq_ts2")) and \
                    self.sc_tx >= (32 if self.rate == R2G5 else 128):
                self.partner_rate_id = self.hist[sc[0]][-1].rate_id & 0x7F
                self.eq.partner_top = max(self.eq.partner_top, top_rate(self.partner_rate_id >> 1 & 0x1F))
                self.succ = True
                self.goal_rate = self._common_rate()
                self.eq.leave_rcvrcfg(self.goal_rate, lanes)
                self._goto(RCV_SPEED)
                return
        pred = lambda ts, i: ts.kind == 2 and self._own(i, ts) and not ts.rate_id >> 7  # noqa: E731
        ok = all(self._consec(i, 8, lambda ts, i=i: pred(ts, i)) for i in lanes)
        same_ids = all(len({ts.rate_id for ts in islice(reversed(self.hist[i]), 8)}) == 1 for i in lanes)
        if ok and same_ids:                                    # "are received": stays true when TS1 follow
            self.rc_rx8 = True
            self.rc_rx8_hr = any(all(ts.hot_reset for ts in islice(reversed(self.hist[i]), 8)) for i in lanes)
        if self.rc_rx8 and self.ts2_tx_after_rx2 >= 16 and (self.deskew_done or self.rate != R2G5):
            # Flit Mode: the Hot Reset bit in the eight TS2 on any lane directs this port to Hot Reset
            self.hr_directed = self.flit_mode_enabled and self.rc_rx8_hr
            self._goto(RCV_IDLE)
        elif (self.rate != R2G5 or self.csr) and not self.rx_ts2 and (
                self.rx_eios or any(self.rx_idle[i] for i in lanes)):
            self._goto(RCV_SPEED)                           # the other side gave this rate up
        elif self._timed_out():
            if self.rate != R2G5 and self.i2r < 0xFF:
                self._goto(RCV_IDLE)
            else:
                self._to_detect("Recovery.RcvrCfg timeout")     # 48 ms

    def _common_rate(self) -> int:
        """Highest rate that both Ports advertise in Recovery.RcvrCfg."""
        return min(top_rate(self.eq.speeds()), top_rate(self.partner_rate_id >> 1 & 0x1F))

    def _tx_quiet(self) -> bool:
        if self.hs_tx is not None:
            return self.hs_tx.quiet
        return self.eios_sent and self.unit_kind == "EI"

    def _st_recovery_speed(self) -> None:
        """§4.2.7.4.3: Electrical Idle until the receivers are idle and then 800 ns (6 us after a failed
        negotiation); in between the rate changes."""
        if self.speed_t is None:
            if self._tx_quiet() and all(self.rx_idle[i] for i in self.cfg_lanes):
                if self.succ:
                    new, self.csr = self.goal_rate, True
                elif self.csr:
                    new, self.csr = self.entry_rate, False
                else:
                    new = R32G if self.rate == R64G else R2G5
                self.dsc = False
                self.speed_t = self.t
                if new != self.rate:
                    self.stats["speed_changes"] += 1
                    self.new_rate = new
                return
        elif self.t - self.speed_t >= (200 if self.succ else 1500):
            self._goto(RCV_LOCK)
            if self.eq.start and self.rate != R2G5:        # §4.2.7.4.1: at once
                self._goto(RCV_EQ)
            return
        if self._timed_out():
            self._to_detect("Recovery.Speed timeout")

    def _st_recovery_equalization(self) -> None:
        nxt = self.eq.step()
        if nxt == "lock":
            self._goto(RCV_LOCK)
        elif nxt == "speed":
            self.succ = False
            self._goto(RCV_SPEED)

    def _st_recovery_idle(self) -> None:
        lanes = self.cfg_lanes
        dsp = self.cfg.role == Role.DOWNSTREAM
        if dsp:
            hr = self.hot_reset_req
        elif self.flit_mode_enabled:
            hr = self.hr_directed
        else:                                   # Non-Flit Mode: two TS1 with the Hot Reset bit
            hr = any(self._consec(i, 2, lambda ts, i=i: ts.kind == 1 and ts.hot_reset and self._own(i, ts))
                     for i in lanes)
        if hr:
            self._goto(HOT_RESET)
        elif any(self._consec(i, 2, lambda ts: ts.kind == 1 and ts.lane is None) for i in lanes):
            self._goto(CFG_LW_START)
        elif self._idle_done():
            self._goto(L0)
        elif self._timed_out():
            self._idle_timeout()

    def _st_hot_reset(self) -> None:
        """§4.2.7.11. Directed (Downstream Port): two TS1 with the Hot Reset bit end it, unless the
        test holds hot_reset_req. Not directed: such TS1 restart the 2 ms timer."""
        lanes = self.cfg_lanes
        got = [i for i in lanes if self.last_ts_emit[i] > self.hr_t and
               self._consec(i, 2, lambda ts, i=i: ts.kind == 1 and ts.hot_reset and self._own(i, ts))]
        if got:
            if self.cfg.role == Role.DOWNSTREAM:
                if not self.hot_reset_req:
                    self._goto(DETECT_QUIET)
                    return
            self.hr_t = self.t
        if self.t - self.hr_t >= self.cfg.ticks("cfg_2ms"):
            self._goto(DETECT_QUIET)

    # ---------------------------------------------------------------- directed actions
    def retrain(self) -> None:
        """Directed: go from L0 to Recovery (like the Retrain Link bit)."""
        self.retrain_req = True
        self.dirty = True

    def change_speed(self) -> None:
        """Directed: go from L0 through Recovery to the highest rate both sides support."""
        self.speed_req = True
        self.dirty = True

    def set_hot_reset(self, on: bool) -> None:
        """Directed (Downstream Port): Hot Reset; held while on."""
        self.hot_reset_req = on
        self.dirty = True

    # ================================================================ transmit
    def _tx_lanes(self) -> list[bool]:
        if self.state in (CFG_COMPLETE, CFG_IDLE, L0) + _RCV_STATES:
            on = [False] * self.n
            for i in self.cfg_lanes:
                on[i] = True
            return on
        return self.active

    def _ts_numbers(self, i: int) -> tuple[int | None, int | None]:
        st = self.state
        dsp = self.cfg.role == Role.DOWNSTREAM
        if st in (POLLING_ACTIVE, POLLING_CONFIG):
            return None, None
        if st in (CFG_LW_START, CFG_LW_ACCEPT):
            if dsp:
                return self.cfg.link_number, None
            if st == CFG_LW_ACCEPT and i in self.lw_lanes:
                return self.link_num, None
            return None, None
        if st in (CFG_LN_WAIT, CFG_LN_ACCEPT):
            if i in self.tx_lane:
                return self.link_num, self.tx_lane[i]
            return None, None
        if st == CFG_COMPLETE or st in _RCV_STATES:
            return self.link_num, self.logical[i]
        return None, None

    def _ts_ctrl(self) -> int:
        """TS symbol 5 (Training Control): Hot Reset bit in Hot Reset, and in the TS2 of
        Recovery.RcvrCfg of a Downstream Port directed to Hot Reset in Flit Mode (§4.2.7.4.4)."""
        if self.state == HOT_RESET:
            return 1
        if self.state == RCV_CFG and self.cfg.role == Role.DOWNSTREAM and self.flit_mode_enabled and \
                self.hot_reset_req:
            return 1
        if self.state in (POLLING_ACTIVE, POLLING_CONFIG) + _CFG_STATES and not self.link_up:
            return self._enh_link() << 6
        return 0

    def _enh_link(self) -> int:
        """Enhanced Link Behavior Control (Table 4-25), only with support of 32 GT/s or more."""
        return self.cfg.enh_link if top_rate(self.cfg.link_speeds) != R2G5 else 0

    def _tx_rate_id(self) -> int:
        """TS symbol 4: speed_change = directed_speed_change in Recovery.RcvrLock and RcvrCfg."""
        rid = self.my_rate_id
        if self.state == CFG_COMPLETE and not self.link_up and self.cfg.l0p:
            rid |= 0x40                            # L0p Capability (§4.2.7.3.5)
        if self.state in _RCV_STATES and self.eq.speeds() != self.cfg.link_speeds:
            rid = rate_id(self.cfg.flit_mode, self.eq.speeds())
        return rid | (0x80 if self.dsc and self.state in (RCV_LOCK, RCV_CFG) else 0)

    def _count_ts(self) -> None:
        self.ts_tx += 1
        if self.rx_any_ts:
            self.ts_tx_after_rx += 1
        if self.rx_ts2:
            self.ts2_tx_after_rx2 += 1
        if self.sc_rx and self.dsc:
            self.sc_tx += 1
        self.dirty = True

    def _next_unit(self) -> None:
        self.upos = 0
        n = self.n
        st = self.state
        if st in (DETECT_QUIET, DETECT_ACTIVE) or not self.port.power_ready():
            self.unit_kind, self.unit_cols, self.unit_len = "EI", [None] * n, 1
            self.since_skp = 0
            return
        on = self._tx_lanes()
        if st in (RCV_SPEED, L1, L2) or self.going_low:  # §4.2.5.3: an EIOS, then Electrical Idle
            if self.eios_sent:
                self.unit_kind, self.unit_cols, self.unit_len = "EI", [None] * n, 1
            else:
                self.unit_kind, self.unit_cols, self.unit_len = "EIOS", [EIOS if x else None for x in on], len(EIOS)
                self.eios_sent = True
                if self.eios_tail and (self.going_low or st in (L1, L2)):
                    self.tail = {i: self.tail_rng.randint(0, self.eios_tail) for i in range(n) if on[i]}
            self.since_skp = 0
            return
        if self.since_skp >= self.cfg.skp_interval:      # §4.2.8.4: SKP every 1180-1538 Symbol times
            self.unit_kind, self.unit_len = "SKP", len(SKP_OS)
            self.unit_cols = [SKP_OS if on[i] else None for i in range(n)]
            self.since_skp = 0
            return
        if st in (CFG_IDLE, RCV_IDLE, L0):
            if self.idle_rx_any:
                self.idle_tx_after_rx += 1
            if self.flit_mode_enabled:                   # IDLE Flits striped over the lanes (§4.2.3)
                w = self.width
                cols: list = [None] * n
                f = self._flit()
                for p in self.cfg_lanes:
                    cols[p] = f[self.logical[p]::w]
                self.unit_kind, self.unit_cols, self.unit_len = "DATA", cols, flitmodel.FLIT_BYTES // w
            else:                                        # Idle data: 00h, scrambled (§4.2.1.2)
                self.unit_kind, self.unit_len = "DATA", 1
                self.unit_cols = [(0,) if on[i] else None for i in range(n)]
            return
        kind = 2 if st in _TS2_STATES else 1
        ctrl = self._ts_ctrl()
        cols = []
        for i in range(n):
            if on[i]:
                link, lane = self._ts_numbers(i)
                eq_ts = self.eq.eq_ts2(i) if st == RCV_CFG else None
                cols.append(TrainingSet(kind, link, lane, self._tx_rate_id(), ctrl, eq_ts=eq_ts).symbols())
            else:
                cols.append(None)
        self.unit_kind, self.unit_cols, self.unit_len = "TS", cols, 16
        self._count_ts()

    def _tx(self) -> None:
        if self.upos >= self.unit_len or (self.cut_flit and self.unit_kind == "DATA" and self.state == RCV_LOCK):
            self._next_unit()
        kind, pos = self.unit_kind, self.upos
        ks = 0
        if kind == "DATA":
            ks, self.tx_lfsr = self._tab[self.tx_lfsr]
        elif kind in ("TS", "SKP", "EIOS"):
            if pos == 0:
                self.tx_lfsr = LFSR_SEED                 # COM initializes the LFSR
            elif kind != "SKP":
                self.tx_lfsr = self._tab[self.tx_lfsr][1]
        chunks = []
        for i, col in enumerate(self.unit_cols):
            if col is None and self.tail.get(i) and kind == "EI":
                self.tail_syms += 1
                self.tail[i] -= 1                    # nothing is defined on the wire until Electrical Idle is reached
                chunks.append((self.tail_rng.getrandbits(10), 0x3FF))
            elif col is None:
                chunks.append((0, 0))
            else:
                rd = self.lane_tx[i].rd
                code = self.lane_tx[i].encode(col[pos] ^ ks)
                if self.sym_error is not None:
                    code ^= self.sym_error(kind, pos, i, code, rd)
                chunks.append((code, 0x3FF))
        self.port.tx_chunk(chunks, 10)
        self.upos += 1
        if kind != "EI":
            self.since_skp += 1


def i_in(d: dict, lanes) -> bool:
    return all(i in d for i in lanes)
