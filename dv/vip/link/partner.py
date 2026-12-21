"""VIP link partner: a behavioral PCIe port at 2.5 GT/s (logical PHY + LTSSM).

One tick = one Symbol time. Each tick the partner
  1. takes 10 bits per lane from its port, locks and decodes them, deskews the lanes and parses
     Ordered Sets and data (lane.py);
  2. runs the LTSSM (Detect, Polling, Configuration, L0, Recovery, Hot Reset; §4.2.7.1-4.2.7.5,
     §4.2.7.11);
  3. sends one symbol per lane: TS1/TS2, SKP Ordered Sets, IDLE Flits or Idle data.

The port is either a channel (DirectPort) or a PIPE adapter (dv/vip/pipe). Not modeled yet:
Polling.Compliance, Loopback, Disabled, Recovery.Speed / Equalization, crosslinks, Modified TS1/TS2,
upconfigure, link width changes through Recovery, rates above 2.5 GT/s. A path that would enter one
of these goes to Detect and is logged as a warning.

Directed actions for tests: retrain() (Recovery from L0), set_hot_reset(True) (Downstream Port:
Hot Reset). The FlitLink asks for Recovery on a REPLAY_NUM rollover (flit_link.recovery_req).
"""

from __future__ import annotations

import logging
from collections import deque
from itertools import islice
from typing import Callable, Protocol

from refmodel import flit as flitmodel
from refmodel.tlp import NOP_DW

from .codec import LFSR_SEED, SKP_OS, TrainingSet, lfsr_table, rate_id
from .config import LinkConfig, Role
from .lane import LaneParser, LaneRx, LaneTx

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
HOT_RESET = "Hot Reset"
STATES = (DETECT_QUIET, DETECT_ACTIVE, POLLING_ACTIVE, POLLING_CONFIG, CFG_LW_START, CFG_LW_ACCEPT,
          CFG_LN_WAIT, CFG_LN_ACCEPT, CFG_COMPLETE, CFG_IDLE, L0, RCV_LOCK, RCV_CFG, RCV_IDLE, HOT_RESET)
_TS2_STATES = (POLLING_CONFIG, CFG_COMPLETE, RCV_CFG)
_RCV_STATES = (RCV_LOCK, RCV_CFG, RCV_IDLE, HOT_RESET)
_CFG_STATES = (CFG_LW_START, CFG_LW_ACCEPT, CFG_LN_WAIT, CFG_LN_ACCEPT, CFG_COMPLETE)

IDLE_FLIT = flitmodel.build(NOP_DW * flitmodel.TLP_DW, bytes(6))  # Table 4-16: NOP TLPs, DLP all 0


class Port(Protocol):
    def rx_chunk(self, n: int) -> list[tuple[int, int]]: ...
    def tx_chunk(self, chunks: list[tuple[int, int]], n: int) -> None: ...
    def start_detect(self) -> None: ...
    def detect_result(self) -> list[bool] | None: ...
    def set_power(self, p: str) -> None: ...
    def power_ready(self) -> bool: ...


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
        self.stats = dict(polarity_flips=0, rx_os_errors=0, flits_rx=0, flits_bad=0, idle_flits_rx=0,
                          flits_tx=0, lane_misaligned=0, flit_cut=0, l0_errors=0, deskews=0, recoveries=0,
                          hot_resets=0)
        self.on_state: list[Callable[[str, str], None]] = []
        self.flit_link = None   # optional FlitLink (flit retry + Data Link Layer); None: IDLE Flits only
        self.retrain_req = False     # directed: go to Recovery from L0
        self.hot_reset_req = False   # directed (Downstream Port): Hot Reset
        self.last_rx_t = 0           # last tick a configured lane was not electrically idle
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

    def _goto(self, new: str) -> None:
        old = self.state
        if old:
            self.transitions.add((old, new))
        self.state = new
        self.t_enter = self.t
        self.history.append((self.t, new))
        self.log.debug("t=%d %s -> %s", self.t, old, new)
        n = self.n
        self.hist: list[deque] = [deque(maxlen=16) for _ in range(n)]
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
        self.rx_own = False      # Recovery.RcvrLock: a TS with our Link / Lane numbers arrived
        self.rx_sc = 0           # ... and its speed_change bit
        self.hr_t = self.t       # Hot Reset: start of the 2 ms timer
        self.dirty = True
        if new in (CFG_IDLE, RCV_IDLE) and self.flit_link is not None:
            self.flit_link.enter_idle_handshake()      # §4.2.3.4.2.1.1
        if new == DETECT_QUIET:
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
        elif new == RCV_LOCK:
            if old == L0:
                self.stats["recoveries"] += 1
        elif new == RCV_CFG:
            self.deskew_done = False               # §4.2.7.4.4: deskew before leaving (8b/10b)
            self._deskew_t = None
        elif new == HOT_RESET:
            self.stats["hot_resets"] += 1
            self.link_up = False                   # §4.2.7.11: LinkUp = 0b
            if self.flit_link is not None:
                self.flit_link.set_link(False, False)
        for fn in self.on_state:
            fn(old, new)

    def _warn(self, msg: str) -> None:
        self.warnings.append(f"t={self.t} {self.state}: {msg}")
        self.log.warning("%s: %s", self.state, msg)

    def _to_detect(self, why: str) -> None:
        self._warn(f"to Detect ({why})")
        self._goto(DETECT_QUIET)

    # ================================================================ tick
    def tick(self) -> None:
        chunks = self.port.rx_chunk(10)
        self.rx_data: dict[int, int] = {}
        self._os_seen = False
        t = self.t
        for i, (bits, valid) in enumerate(chunks):
            rx = self.lane_rx[i]
            if valid:
                self.ei_exit[i] = True
                if i in self.logical:
                    self.last_rx_t = t
            elif not rx.locked and not rx.nb:
                continue
            syms = rx.push(bits, valid, 10)
            fifo = self.fifo[i]
            for s in syms:
                fifo.append((s, t))
            d = self.delay[i]
            while len(fifo) > d:
                s, ta = fifo.popleft()
                for ev in self.parser[i].feed(s, ta):
                    self._rx_event(i, ev)
        if self.rx_data or self._os_seen:
            self._rx_symbol_time()
        if self.state == L0 and (self.retrain_req or self.hot_reset_req or self._ei_inferred() or
                                 (self.flit_link is not None and self.flit_link.recovery_req)):
            self.dirty = True
        self._step()
        self._tx()
        self.t += 1

    # ================================================================ receive
    def _rx_event(self, i: int, ev: tuple) -> None:
        kind = ev[0]
        if kind == "D":
            self.rx_data[i] = ev[1]
            return
        self.dirty = True
        if kind == "TS":
            ts = ev[1]
            self.hist[i].append(ts)
            self.last_ts[i] = ts
            self.last_ts_com[i] = ev[2]
            self.last_ts_emit[i] = self.t
            self.rx_any_ts = True
            if ts.kind == 2:
                self.rx_ts2 = True
            if self.state == L0 and i in self.logical:
                self.l0_ts_rx = True
            self._os_seen = True
        elif kind in ("SKP", "EIOS"):
            self._os_seen = True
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
        if self.flit_link is not None:
            self.flit_link.set_link(self.link_up, self.state == L0)
            self.flit_link.rx_flit(f)
        chk = flitmodel.check(f)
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
        if not self.dirty and self.settle_t is None and self.state not in (DETECT_QUIET, DETECT_ACTIVE, POLLING_ACTIVE):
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
            self.i2r = 0xFF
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
        if self.l0_ts_rx:
            why = "TS received"
        elif self.retrain_req:
            why = "directed"
        elif self.hot_reset_req and self.cfg.role == Role.DOWNSTREAM:
            why = "directed (Hot Reset)"
        elif fl is not None and fl.recovery_req:
            why = "flit layer (REPLAY_NUM rollover / handshake timeout)"
        elif self._ei_inferred():
            why = "Electrical Idle on all lanes"
        if why:
            self.log.info("t=%d L0 -> Recovery: %s", self.t, why)
            self.l0_ts_rx = False
            self.retrain_req = False
            if fl is not None:
                fl.recovery_req = False
            self._goto(RCV_LOCK)

    # ---------------------------------------------------------------- Recovery (§4.2.7.4)
    def _own(self, i: int, ts: TrainingSet) -> bool:
        """The Link and Lane numbers set in Configuration, as lane i sends them."""
        return ts.link == self.link_num and ts.lane == self.logical.get(i)

    def _st_recovery_rcvrlock(self) -> None:
        lanes = self.cfg_lanes
        for i in lanes:
            ts = self.last_ts[i]
            if ts is not None and self.last_ts_emit[i] > self.t_enter and self._own(i, ts):
                self.rx_own, self.rx_sc = True, ts.rate_id >> 7
        # eight consecutive TS1/TS2, our numbers, speed_change = directed_speed_change (0 here)
        pred = lambda ts, i: self._own(i, ts) and not ts.rate_id >> 7  # noqa: E731
        if all(self._consec(i, 8, lambda ts, i=i: pred(ts, i)) for i in lanes):
            self._goto(RCV_CFG)
        elif self._timed_out():
            # 24 ms at 2.5 GT/s, no speed change: Configuration if a TS with our numbers and
            # speed_change = 0 arrived, else Detect
            if self.rx_own and not self.rx_sc:
                self._goto(CFG_LW_START)
            else:
                self._to_detect("Recovery.RcvrLock timeout")

    def _st_recovery_rcvrcfg(self) -> None:
        lanes = self.cfg_lanes
        self._deskew()
        pred = lambda ts, i: ts.kind == 2 and self._own(i, ts) and not ts.rate_id >> 7  # noqa: E731
        ok = all(self._consec(i, 8, lambda ts, i=i: pred(ts, i)) for i in lanes)
        same_ids = all(len({ts.rate_id for ts in islice(reversed(self.hist[i]), 8)}) == 1 for i in lanes)
        if ok and same_ids and self.ts2_tx_after_rx2 >= 16 and self.deskew_done:
            # Flit Mode: the Hot Reset bit in the eight TS2 on any lane directs this port to Hot Reset
            self.hr_directed = self.flit_mode_enabled and any(
                all(ts.hot_reset for ts in islice(reversed(self.hist[i]), 8)) for i in lanes)
            self._goto(RCV_IDLE)
        elif self._timed_out():
            self._to_detect("Recovery.RcvrCfg timeout")     # 48 ms at 2.5 GT/s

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
        return 0

    def _next_unit(self) -> None:
        self.upos = 0
        n = self.n
        st = self.state
        if st in (DETECT_QUIET, DETECT_ACTIVE) or not self.port.power_ready():
            self.unit_kind, self.unit_cols, self.unit_len = "EI", [None] * n, 1
            self.since_skp = 0
            return
        on = self._tx_lanes()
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
                f = IDLE_FLIT
                if self.flit_link is not None:            # flit retry + DLL (M6) choose the flit
                    self.flit_link.set_link(self.link_up, st == L0)
                    f = self.flit_link.next_tx_flit()
                for p in self.cfg_lanes:
                    cols[p] = f[self.logical[p]::w]
                self.unit_kind, self.unit_cols, self.unit_len = "DATA", cols, flitmodel.FLIT_BYTES // w
                self.stats["flits_tx"] += 1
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
                cols.append(TrainingSet(kind, link, lane, self.my_rate_id, ctrl).symbols())
            else:
                cols.append(None)
        self.unit_kind, self.unit_cols, self.unit_len = "TS", cols, 16
        self.ts_tx += 1
        if self.rx_any_ts:
            self.ts_tx_after_rx += 1
        if self.rx_ts2:
            self.ts2_tx_after_rx2 += 1
        self.dirty = True

    def _tx(self) -> None:
        if self.upos >= self.unit_len:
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
            if col is None:
                chunks.append((0, 0))
            else:
                chunks.append((self.lane_tx[i].encode(col[pos] ^ ks), 0x3FF))
        self.port.tx_chunk(chunks, 10)
        self.upos += 1
        if kind != "EI":
            self.since_skp += 1


def i_in(d: dict, lanes) -> bool:
    return all(i in d for i in lanes)
