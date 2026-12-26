"""Flit Mode retry and Data Link Layer of the VIP link partner.

  Flit retry (§4.2.3.4.2.1): IDLE Flit, Sequence Number and Normal Flit Exchange handshake
  phases, Flit Sequence Numbers, Ack / Standard Nak / Selective Nak scheduling, the Ack/Nak/Discard
  rules, the TX and RX Retry Buffers, Standard and Selective Replay. The variable names are the spec's.
  Where the spec lets the receiver choose the Nak type or what to do on a full RX Retry Buffer, FlitLinkConfig
  gives the odds. Two readings of the spec text (docs/design/link_arch.md §3): a NOP Flit in sequence does not
  end a Selective Nak (the spec's example, step 8), and Replay Schedule Rule 2 compares N + 1.
  Recovery: the partner calls enter_idle_handshake() when its LTSSM enters Configuration.Idle or
  Recovery.Idle; recovery_req is raised on a REPLAY_NUM rollover (§4.2.3.4.2.1.7) and after 256
  flits (1b/1b: 512) in the Sequence Number Handshake Phase (§4.2.3.4.2.1.2) and taken by the partner in L0.

  Data Link Layer (§3.2-3.4): DL_Inactive -> DL_Feature -> DL_Init (FC_INIT1, FC_INIT2) ->
  DL_Active, the Data Link Feature DLLP, and the six InitFC1 / InitFC2 DLLPs of Flit Mode.
  In DL_Active the Transaction Layer (dv/vip/tl/tl.py) supplies UpdateFC DLLPs through the TL hooks.

One DLLP travels in DLP bytes 2..5 of every flit.

Hooks for tests:
  tlp_source       deque of 236-byte TLP areas waiting to be sent in Payload Flits
  delivered        TLP areas of received Payload Flits, in order, each exactly once
  tx_corrupt(f, info) -> bytes | None    change a flit after CRC/ECC are added (error injection)
  rx_corrupt(f) -> bytes | None          change a received flit before it is checked
Transaction Layer hooks (set by dv/vip/tl/tl.py): tlp_pull, on_deliver, dllp_active, on_fc.
"""

from __future__ import annotations

import logging
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Callable

from dv.cov import func
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel.fields_gen import DllpFcKind, DllpType, FcScale, FlitUsage, ReplayCmd

IDLE_FLIT = flitmodel.build(bytes(flitmodel.TLP_BYTES), bytes(6))
NOP_TLP_AREA = bytes(flitmodel.TLP_BYTES)   # 59 NOP TLPs (NOP TLP = 00000000h)

# handshake phases
PH_IDLE, PH_SEQ, PH_NORMAL = "IDLE", "SEQ", "NORMAL"
STANDARD, SELECTIVE = 0, 1                  # NAK_SCHEDULED_TYPE, REPLAY_SCHEDULED_TYPE
# Data Link states
DL_INACTIVE, DL_FEATURE, DL_INIT1, DL_INIT2, DL_ACTIVE = "DL_Inactive", "DL_Feature", "FC_INIT1", "FC_INIT2", \
    "DL_Active"

FC_TYPES = ("P", "NP", "CPL")
_INIT1 = {"P": DllpFcKind.INITFC1_P, "NP": DllpFcKind.INITFC1_NP, "CPL": DllpFcKind.INITFC1_CPL}
_INIT2 = {"P": DllpFcKind.INITFC2_P, "NP": DllpFcKind.INITFC2_NP, "CPL": DllpFcKind.INITFC2_CPL}
_KIND_TYPE = {int(v): (k, 1) for k, v in _INIT1.items()} | {int(v): (k, 2) for k, v in _INIT2.items()}
_UPDATEFC = {int(DllpFcKind.UPDATEFC_P), int(DllpFcKind.UPDATEFC_NP), int(DllpFcKind.UPDATEFC_CPL)}


def seq_add(a: int, n: int) -> int:
    """Flit Sequence Number arithmetic: 1..1023, rolls over from 1023 to 1."""
    return (a - 1 + n) % 1023 + 1


def seq_sub(a: int, b: int) -> int:
    """(a - b) mod 1023"""
    return (a - b) % 1023


@dataclass(frozen=True)
class Fc:
    hdr_scale: int
    hdr_fc: int
    data_scale: int
    data_fc: int


@dataclass
class FlitLinkConfig:
    max_unack: int = 64                 # MAX_UNACKNOWLEDGED_FLITS (= TX Retry Buffer size, <= 511)
    replay_timeout: int = 1500          # REPLAY_TIMEOUT_FLIT_COUNT limit (Replay Schedule Rule 0)
    nak_ignore_flits: int = 4           # Nak Ignore Window, in flits sent
    sel_nak: float = 0.0                # how often a Selective Nak is chosen where both types are allowed
    rx_retry_depth: int = 64            # RX Retry Buffer, in flits
    overflow_keep: float = 0.5          # RX Retry Buffer full: how often the Selective Nak is kept (Nak Schedule 4)
    seed: int = 1                       # for these choices
    feature_support: int = 0x000001     # Table 3-1: bit 0 Scaled Flow Control (required in Flit Mode)
    # Shared credits advertised (Table 3-2 row 3: scale 01b, non-zero); dedicated credits are Zero (row 4)
    shared_fc: dict[str, tuple[int, int]] = field(default_factory=lambda: {"P": (32, 256), "NP": (32, 4),
                                                                            "CPL": (32, 256)})

    def init_fc(self, kind: str, shared: bool) -> Fc:
        if shared:
            # Table 3-2 row 3: a shared type is infinite as scale 00b / value 0, else scale 01b / value
            hdr, data = self.shared_fc[kind]
            return Fc(FcScale.X1 if hdr else FcScale.NOT_SUPPORTED, hdr,
                      FcScale.X1 if data else FcScale.NOT_SUPPORTED, data)
        return Fc(FcScale.X1, 0, FcScale.X1, 0)  # Zero dedicated credits


@dataclass
class _TxEntry:
    seq: int
    tlp: bytes


class FlitLink:
    def __init__(self, cfg: FlitLinkConfig | None = None, name: str = "") -> None:
        self.cfg = cfg or FlitLinkConfig()
        self.log = logging.getLogger(f"vip.{name}.flit")
        self.rng = random.Random(self.cfg.seed)
        self.rate64 = False                       # 1b/1b encoding (64 GT/s), set by the partner
        self.flit_ns = 0.0                        # time of one flit, set by the partner (Nak Ignore Window)
        self.tlp_source: deque[bytes] = deque()
        self.delivered: list[bytes] = []
        self.sent_tlp_areas: list[bytes] = []     # new Payload Flits, in Flit Sequence Number order
        self.tx_corrupt: Callable[[bytes, dict], bytes | None] | None = None
        self.rx_corrupt: Callable[[bytes], bytes | None] | None = None
        # Transaction Layer hooks (M7); all optional
        self.tlp_pull: Callable[[], bytes | None] | None = None   # next TLP area when tlp_source is empty
        self.on_deliver: Callable[[bytes], None] | None = None     # each delivered TLP area
        self.dllp_active: Callable[[], int] | None = None          # DLLP to send in DL_Active (else NOP2)
        self.on_fc: Callable[[str, int], None] | None = None       # ("dllp" | "opt", value) FC update received
        self.dl_history: list[str] = []
        self.errors: list[str] = []
        self.stats = func.Stats("flit", dict(tx_flits=0, tx_payload=0, tx_nop=0, tx_replayed=0, tx_acks=0, tx_naks=0, tx_sel_naks=0,
                          rx_flits=0, rx_invalid=0, rx_payload_ok=0, rx_naks=0, rx_sel_naks=0, rx_acks=0, replays=0,
                          sel_replays=0, sel_to_std=0, stored=0, overflows=0, sel_done=0, sel_lost=0, duplicates=0,
                          replay_timeouts=0, discarded=0, protocol_errors=0, rollovers=0, seq_timeouts=0,
                          idle_handshakes=0, blind=0))
        self.late_nak = False
        self.pm = None              # optional power manager (pm.py)
        self.l0p = None             # optional L0p controller (l0p.py)
        self.link_up = False
        self.in_l0 = False
        self._reset()

    # =============================================================== state
    no_dllp = False          # set by the link partner: the other Port may not send a DLLP yet

    def _reset(self) -> None:
        """DL_Inactive: everything back to its default value (§3.2.1, §4.2.3.4.2.1 Flags and Counters)."""
        self.dl = DL_INACTIVE
        self.epoch = getattr(self, "epoch", -1) + 1   # counts link resets (DL_Inactive), for the TL
        self.tx_phase = PH_IDLE
        self.rx_phase = PH_IDLE
        self.rx_idle_run = 0
        self.recovery_req = False   # this side asks its LTSSM for Recovery
        self.seq_phase_flits = 0    # flits sent in the Sequence Number Handshake Phase
        # transmitter
        self.NEXT_TX_FLIT_SEQ_NUM = 1
        self.TX_ACKNAK_FLIT_SEQ_NUM = 1023
        self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS = 0
        self.CONSECUTIVE_TX_NAK_FLITS = 0
        self.ACKD_FLIT_SEQ_NUM = 1023
        self.REPLAY_SCHEDULED = False
        self.REPLAY_SCHEDULED_TYPE = STANDARD
        self.REPLAY_IN_PROGRESS = False
        self.TX_REPLAY_FLIT_SEQ_NUM = 0
        self.FLIT_REPLAY_NUM = 0
        self.REPLAY_TIMEOUT_FLIT_COUNT = 0
        self.NAK_IGNORE_FLIT_SEQ_NUM = 0
        self.nak_ignore_started: int | None = None   # tx flit count when the window started
        self.retry_buf: deque[_TxEntry] = deque()
        self.replay_idx = 0
        self.prior_tx_payload = False
        self.last_wire_seq = 1023   # number the receiver will give the last Payload Flit we sent
        self.tx_count = 0
        self.tx_explicit_nz = 0
        self.tx_acks_nz_after_rx = 0
        self.rx_explicit_nz_seen = False
        # receiver
        self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM = 1
        self.IMPLICIT_RX_FLIT_SEQ_NUM = 0
        self.NAK_SCHEDULED = False
        self.NAK_SCHEDULED_TYPE = STANDARD
        self.NAK_WITHDRAWAL_ALLOWED = False
        self.rx_history = ""                # last two flits: E Explicit, x invalid, - other
        self.lost_after = ""                # the two flits before the invalid one
        self.NEXT_RX_FLIT_SEQ_NUM_TO_STORE = 0
        self.RX_RETRY_BUFFER_OVERFLOW = False
        self.RX_RETRY_BUFFER_LAST_FLIT_SEQ_NUM = 0
        self.rx_retry_buf: list[bytes] = []
        self.NON_IDLE_EXPLICIT_SEQ_NUM_FLIT_RCVD = False
        # Data Link Layer
        self.remote_feature: int | None = None
        self.remote_fc: dict[tuple[str, bool], Fc] = {}
        self.fc_tx_idx = 0

    def _err(self, msg: str) -> None:
        self.errors.append(msg)
        self.log.warning(msg)

    def _dl_goto(self, st: str) -> None:
        self.log.debug("%s -> %s", self.dl, st)
        self.dl = st
        self.dl_history.append(st)
        self.fc_tx_idx = 0

    @property
    def dl_up(self) -> bool:
        return self.dl in (DL_INIT2, DL_ACTIVE)

    def set_link(self, link_up: bool, in_l0: bool, dllp_ok: bool = True) -> None:
        """Called by the link partner with the LTSSM status (Physical LinkUp, L0). dllp_ok = False: no DLLP may be
        sent yet because of equalization (§4.2.4); the Data Link Layer waits in DL_Inactive."""
        if not link_up and self.link_up:
            self._reset()
            self.dl_history.append(DL_INACTIVE)
        self.link_up, self.in_l0 = link_up, in_l0
        if link_up and dllp_ok and self.dl == DL_INACTIVE:
            self._dl_goto(DL_FEATURE)   # this Port supports the Data Link Feature Exchange (§3.2.1)
        if in_l0 and self.tx_phase == PH_IDLE:
            self.tx_phase = PH_SEQ       # §4.2.3.4.2.1.1: the Transmitter moves on when the LTSSM enters L0

    def enter_idle_handshake(self) -> None:
        """§4.2.3.4.2.1.1: 'A Port enters this phase when the LTSSM enters Configuration.Idle or
        Recovery.Idle'. Both directions start the handshake again; sequence numbers, the TX Retry
        Buffer and the receiver's numbers are kept. The counts that end the Sequence Number
        Handshake Phase start over."""
        self.tx_phase = PH_IDLE
        self.rx_phase = PH_IDLE
        self.rx_idle_run = 0
        self.tx_explicit_nz = 0
        self.tx_acks_nz_after_rx = 0
        self.rx_explicit_nz_seen = False
        self.seq_phase_flits = 0
        self.recovery_req = False
        # IDLE Flits are sent now: the next flit's prior flit is not a Payload Flit, and runs of
        # Explicit / Nak flits are broken
        self.prior_tx_payload = False
        self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS = 0
        self.CONSECUTIVE_TX_NAK_FLITS = 0
        self.stats["idle_handshakes"] += 1

    # =============================================================== Data Link Layer: DLLPs
    def _dllp_fc(self, kind: int, shared: bool, fc: Fc) -> int:
        b = fields.to_bytes("dllp_fc", fields.pack(
            "dllp_fc", fc_kind=kind, shared=int(shared), vc=0, hdr_scale=fc.hdr_scale, hdr_fc=fc.hdr_fc,
            data_scale=fc.data_scale, data_fc=fc.data_fc))
        return int.from_bytes(b, "big")

    def _next_dllp(self) -> int:
        """The DLLP for the next flit's DLP bytes 2..5 (one per flit)."""
        if self.dl == DL_FEATURE:
            b = fields.to_bytes("dllp_feature", fields.pack(
                "dllp_feature", feature_ack=int(self.remote_feature is not None),
                feature_support=self.cfg.feature_support))
            return int.from_bytes(b, "big")
        if self.dl in (DL_INIT1, DL_INIT2):
            # P, NP, Cpl dedicated, then P, NP, Cpl shared (§3.4.1), repeated
            i = self.fc_tx_idx % 6
            self.fc_tx_idx += 1
            kind, shared = FC_TYPES[i % 3], i >= 3
            table = _INIT1 if self.dl == DL_INIT1 else _INIT2
            return self._dllp_fc(table[kind], shared, self.cfg.init_fc(kind, shared))
        if self.dl == DL_ACTIVE and self.l0p is not None:
            v = self.l0p.dllp()
            if v is not None:
                return v
        if self.dl == DL_ACTIVE and self.pm is not None:
            v = self.pm.dllp()
            if v is not None:
                return v
        if self.dl == DL_ACTIVE and self.dllp_active:
            return self.dllp_active()
        return 0  # NOP2

    def _rx_dllp(self, v: int) -> None:
        if v and self.no_dllp:
            self.errors.append(f"DLLP {v:08x} before equalization is complete (§4.2.4)")
        b = v.to_bytes(4, "big")
        if b[0] == DllpType.DL_FEATURE:
            f = fields.unpack("dllp_feature", b)
            if self.dl == DL_FEATURE:
                if self.remote_feature is None:
                    self.remote_feature = f["feature_support"]
                if f["feature_ack"]:
                    self._dl_goto(DL_INIT1)
            return
        if b[0] == DllpType.LINK_MGMT and self.dl == DL_ACTIVE:
            if self.l0p is not None:
                self.l0p.rx_dllp(v)
            return
        if self.pm is not None and b[0] in (0x20, 0x21, 0x23) and self.dl == DL_ACTIVE:
            self.pm.rx_dllp(b[0])
            return
        kind = b[0] >> 4
        if kind in _KIND_TYPE:
            f = fields.unpack("dllp_fc", b)
            name, n = _KIND_TYPE[kind]
            if self.dl == DL_FEATURE and n == 1:
                self._dl_goto(DL_INIT1)            # an InitFC1 ends the Feature Exchange
            if self.dl == DL_INIT1:
                self.remote_fc[(name, bool(f["shared"]))] = Fc(f["hdr_scale"], f["hdr_fc"], f["data_scale"],
                                                                f["data_fc"])
                if len(self.remote_fc) == 6:           # flag FI1: all six recorded
                    self._dl_goto(DL_INIT2)
            elif self.dl == DL_INIT2 and n == 2:
                self._dl_goto(DL_ACTIVE)               # flag FI2
        elif kind in _UPDATEFC:
            if self.dl == DL_INIT2:
                self._dl_goto(DL_ACTIVE)
            if self.dl == DL_ACTIVE and self.on_fc:
                self.on_fc("dllp", v)

    # =============================================================== transmit
    def next_tx_flit(self) -> bytes:
        """The next flit to send (called once per flit slot in Configuration.Idle and L0)."""
        if self.tx_phase == PH_IDLE:
            return IDLE_FLIT
        self.tx_count += 1
        self._late_nak()
        third = False
        if self.tx_phase == PH_SEQ:
            self.seq_phase_flits += 1
            if self.seq_phase_flits == (512 if self.rate64 else 256):     # §4.2.3.4.2.1.2: still here -> Recovery
                self.stats["seq_timeouts"] += 1
                self.recovery_req = True
        cmd = self._choose_cmd()
        explicit = cmd == ReplayCmd.EXPLICIT_SEQ
        only = None                             # the flit of a Selective Replay
        replayed = False
        # Flit Replay Transmit Rules 0 / 1 / 2 (§4.2.3.4.2.1.7): a scheduled replay starts on an Explicit flit
        # when CONSECUTIVE_TX_NAK_FLITS is 0 or > 2; in the Sequence Number Handshake only on the first Explicit flit
        # of a group (§4.2.3.4.2.1.2), whatever the Nak count (it is always 1 there if a Nak is scheduled)
        start = self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS == 0 if self.tx_phase == PH_SEQ else \
            self.CONSECUTIVE_TX_NAK_FLITS == 0 or self.CONSECUTIVE_TX_NAK_FLITS > 2
        if explicit and self.REPLAY_SCHEDULED and not self.REPLAY_IN_PROGRESS and start:
            selective = self.REPLAY_SCHEDULED_TYPE == SELECTIVE
            if selective:
                only = next((e for e in self.retry_buf if e.seq == self.TX_REPLAY_FLIT_SEQ_NUM), None)
            if selective and only is None:
                self.REPLAY_SCHEDULED = False      # acknowledged in the meantime: nothing to replay
            elif self.FLIT_REPLAY_NUM < (7 if self.rate64 else 6):
                # +1 at 64 GT/s and for a Selective Replay, else +2
                self.FLIT_REPLAY_NUM += 1 if self.rate64 or selective else 2
                self.REPLAY_SCHEDULED = False
                self.stats["replays"] += 1
                third = self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS == 2
                self.REPLAY_IN_PROGRESS = not selective    # a Selective Replay is over with this flit
                self.stats["sel_replays"] += int(selective)
                self.replay_idx = next((k for k, e in enumerate(self.retry_buf)
                                        if e.seq == self.TX_REPLAY_FLIT_SEQ_NUM), 0)
            else:
                only = None
                # Rule 2 (§4.2.3.4.2.1.7) leaves REPLAY_SCHEDULED at 1b, other than Rules 0 and 1: the replay goes on after
                # the Recovery without another Nak
                self.FLIT_REPLAY_NUM = (self.FLIT_REPLAY_NUM + (1 if self.rate64 else 2)) % 8
                self.stats["rollovers"] += 1          # REPLAY_NUM Rollover: the Port must enter Recovery
                self.recovery_req = True
                self.log.info("REPLAY_NUM rollover: Recovery requested")
        # flit contents
        hold = not explicit and self._gap()   # see _gap(): no Payload Flit with an implicit number now
        if only is not None:
            payload, seq_own, tlp, replayed = True, only.seq, only.tlp, True
            self.stats["tx_replayed"] += 1
        elif hold:
            payload, seq_own, tlp = False, seq_add(self.NEXT_TX_FLIT_SEQ_NUM, -1), NOP_TLP_AREA
            self.stats["tx_nop"] += 1
        elif self.REPLAY_IN_PROGRESS and self.replay_idx < len(self.retry_buf):
            e = self.retry_buf[self.replay_idx]
            self.replay_idx += 1
            if self.replay_idx >= len(self.retry_buf):
                self.REPLAY_IN_PROGRESS = False
            payload, seq_own, tlp, replayed = True, e.seq, e.tlp, True
            self.stats["tx_replayed"] += 1
        else:
            self.REPLAY_IN_PROGRESS = False
            can_send = self.dl == DL_ACTIVE and \
                seq_sub(self.NEXT_TX_FLIT_SEQ_NUM, self.ACKD_FLIT_SEQ_NUM) <= self.cfg.max_unack
            if can_send and not self.tlp_source and self.tlp_pull:
                area = self.tlp_pull()
                if area is not None:
                    self.tlp_source.append(area)
            if can_send and self.tlp_source:
                tlp = self.tlp_source.popleft()
                seq_own = self.NEXT_TX_FLIT_SEQ_NUM
                self.retry_buf.append(_TxEntry(seq_own, tlp))
                self.sent_tlp_areas.append(tlp)
                self.NEXT_TX_FLIT_SEQ_NUM = seq_add(self.NEXT_TX_FLIT_SEQ_NUM, 1)
                payload = True
                self.stats["tx_payload"] += 1
            else:
                payload, seq_own, tlp = False, seq_add(self.NEXT_TX_FLIT_SEQ_NUM, -1), NOP_TLP_AREA
                self.stats["tx_nop"] += 1
        seq = seq_own if explicit else self.TX_ACKNAK_FLIT_SEQ_NUM
        # Nak Ignore Window starts when Payload flit NAK_IGNORE+1 is sent with an explicit number
        if explicit and payload and self.NAK_IGNORE_FLIT_SEQ_NUM and \
                seq_own == seq_add(self.NAK_IGNORE_FLIT_SEQ_NUM, 1):
            self.nak_ignore_started = self.tx_count
        dlp = dict(flit_usage=FlitUsage.PAYLOAD if payload else FlitUsage.IDLE_OR_NOP,
                   prior_flit_payload=int(self.prior_tx_payload), dllp_payload_type=0, replay_cmd=cmd,
                   seq_num=seq, dllp_payload=self._next_dllp())
        f = flitmodel.build(tlp, dlp)
        # counters
        self.prior_tx_payload = payload
        if payload:
            self.last_wire_seq = seq_own
        elif explicit:
            self.last_wire_seq = seq_own      # an explicit NOP Flit also sets the receiver's number
        self.stats["tx_flits"] += 1
        if explicit:
            self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS += 1
            if seq:
                self.tx_explicit_nz += 1
        else:
            self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS = 0
        if cmd in (ReplayCmd.STD_NAK, ReplayCmd.SEL_NAK):
            self.CONSECUTIVE_TX_NAK_FLITS = min(self.CONSECUTIVE_TX_NAK_FLITS + 1, 7)
            self.stats["tx_naks"] += 1
            self.stats["tx_sel_naks"] += int(cmd == ReplayCmd.SEL_NAK)
        else:
            self.CONSECUTIVE_TX_NAK_FLITS = 0
        if cmd == ReplayCmd.ACK:
            self.stats["tx_acks"] += 1
            if seq and self.rx_explicit_nz_seen:
                self.tx_acks_nz_after_rx += 1
        if self.retry_buf:
            self.REPLAY_TIMEOUT_FLIT_COUNT = min(self.REPLAY_TIMEOUT_FLIT_COUNT + 1, 0x7FF)
        self._replay_rule0()
        if self.tx_phase == PH_SEQ and self.tx_acks_nz_after_rx >= 3 and self.tx_explicit_nz >= 9:
            self.tx_phase = PH_NORMAL
            self.log.debug("Normal Flit Exchange Phase")
        if self.tx_corrupt:
            g = self.tx_corrupt(f, dict(payload=payload, seq=seq_own, cmd=cmd, replay=replayed, third=third))
            if g is not None:
                f = g
        return f

    def _late_nak(self) -> None:
        """late_nak (set by a test): act as if a Nak that is long out of date had arrived, at the moment that makes
        the replay start on the third Explicit flit of a group."""
        if not self.late_nak or self.tx_phase != PH_NORMAL or self.REPLAY_SCHEDULED or self.REPLAY_IN_PROGRESS or \
                len(self.retry_buf) < 8:
            return
        if self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS == 2:
            self.REPLAY_SCHEDULED, self.REPLAY_SCHEDULED_TYPE = True, STANDARD
            self.TX_REPLAY_FLIT_SEQ_NUM = self.retry_buf[0].seq
            self.late_nak = False
        elif not self.NAK_IGNORE_FLIT_SEQ_NUM:
            self.NAK_IGNORE_FLIT_SEQ_NUM = self.ACKD_FLIT_SEQ_NUM     # Explicit flits are sent now

    def _gap(self) -> bool:
        """Implementation choice (not a spec rule): True when the next Payload Flit's number does not
        follow the last Payload Flit sent, because an Ack purged flits that were waiting to be
        replayed. Such a flit must carry an explicit number; with an implicit one the receiver's
        IMPLICIT_RX_FLIT_SEQ_NUM would lag, it would drop the new flits as duplicates and later
        accept one under the wrong number. Until an explicit flit is allowed, NOP Flits are sent."""
        if self.REPLAY_IN_PROGRESS and self.replay_idx < len(self.retry_buf):
            nxt = self.retry_buf[self.replay_idx].seq
        else:
            nxt = self.NEXT_TX_FLIT_SEQ_NUM
        return nxt != seq_add(self.last_wire_seq, 1)

    def _choose_cmd(self) -> int:
        """Flit Replay Command Rules (§4.2.3.4.2.1.2 / .3), in order of priority."""
        ce = self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS
        if self.tx_phase == PH_SEQ:
            if ce < 3:
                return ReplayCmd.EXPLICIT_SEQ
        else:
            cn = self.CONSECUTIVE_TX_NAK_FLITS
            want = (self.REPLAY_SCHEDULED or self.REPLAY_IN_PROGRESS or ce > 0 or self._gap() or
                    (not self.REPLAY_SCHEDULED and not self.REPLAY_IN_PROGRESS and self.NAK_IGNORE_FLIT_SEQ_NUM))
            if want and ce < 3 and (cn == 0 or cn > 2):
                return ReplayCmd.EXPLICIT_SEQ
        if self.NAK_SCHEDULED:
            return ReplayCmd.SEL_NAK if self.NAK_SCHEDULED_TYPE == SELECTIVE else ReplayCmd.STD_NAK
        return ReplayCmd.ACK

    def _replay_rule0(self) -> None:
        """Replay Schedule Rule 0: replay timeout."""
        if self.REPLAY_TIMEOUT_FLIT_COUNT >= self.cfg.replay_timeout and not self.REPLAY_SCHEDULED and \
                not self.REPLAY_IN_PROGRESS:
            self.REPLAY_SCHEDULED = True
            self.REPLAY_SCHEDULED_TYPE = STANDARD
            self.TX_REPLAY_FLIT_SEQ_NUM = seq_add(self.ACKD_FLIT_SEQ_NUM, 1)
            self.CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS = 0
            self.CONSECUTIVE_TX_NAK_FLITS = 0
            self.REPLAY_TIMEOUT_FLIT_COUNT = 0
            self.stats["replay_timeouts"] += 1

    # =============================================================== receive
    def rx_flit(self, raw: bytes) -> None:
        """A flit from the Physical Layer (after lane deskew and descrambling)."""
        # Not in the IDLE Flit Handshake: the LTSSM of the link partner enters L0 on two valid IDLE Flits (§4.2.7.4.5), and it
        # sees the flits undamaged. Damaged here only, this receiver would stay in the handshake while the Link is in L0
        # and discard everything, which cannot happen. (IDLE Flits that we send are not damaged either)
        if self.rx_corrupt and self.rx_phase != PH_IDLE:
            g = self.rx_corrupt(raw)
            if g is not None:
                raw = g
        chk = flitmodel.check(raw)
        d = chk.dlp
        valid = chk.valid and d["flit_usage"] in (0, 1)
        idle = valid and not any(chk.tlp_bytes) and not any(d.values())
        self.stats["rx_flits"] += 1
        if not valid:
            self.stats["rx_invalid"] += 1
        if self.rx_phase == PH_IDLE:                   # §4.2.3.4.2.1.1: discard, wait for 2 IDLE Flits
            self.rx_idle_run = self.rx_idle_run + 1 if idle else 0
            if self.rx_idle_run >= 2:
                self.rx_phase = PH_SEQ
            return
        cmd = d["replay_cmd"]
        explicit = cmd == ReplayCmd.EXPLICIT_SEQ
        payload = d["flit_usage"] == FlitUsage.PAYLOAD
        prior = bool(d["prior_flit_payload"])
        n = d["seq_num"]
        if valid and explicit and n and not idle:
            self.rx_explicit_nz_seen = True
        self._update_implicit(valid, idle, explicit, payload, prior, n)
        if not valid:
            self.lost_after = self.rx_history
        self.rx_history = (self.rx_history + ("x" if not valid else "E" if explicit and not idle else "-"))[-2:]
        if valid and not idle:
            if not explicit:
                self._rx_acknak(cmd, n)
            if d["dllp_payload_type"] == 0:
                self._rx_dllp(d["dllp_payload"])
            elif not d["dllp_payload"] >> 31:           # Optimized_Update_FC
                if self.dl == DL_INIT2:
                    self._dl_goto(DL_ACTIVE)            # sets FI2
                if self.dl == DL_ACTIVE and self.on_fc:
                    self.on_fc("opt", d["dllp_payload"])
            if payload and self.dl == DL_INIT2:
                self._dl_goto(DL_ACTIVE)                # any TLP received sets FI2 (§3.4.1)
        self._ack_nak_discard(valid, idle, explicit, payload, prior, n, chk.tlp_bytes)

    def _update_implicit(self, valid, idle, explicit, payload, prior, n) -> None:
        """IMPLICIT_RX_FLIT_SEQ_NUM Rules (§4.2.3.4.2.1)."""
        nwa = self.NAK_WITHDRAWAL_ALLOWED
        if not valid:
            if self.NON_IDLE_EXPLICIT_SEQ_NUM_FLIT_RCVD:
                self.IMPLICIT_RX_FLIT_SEQ_NUM = seq_add(self.IMPLICIT_RX_FLIT_SEQ_NUM, 1)
        elif idle or (explicit and n == 0):
            pass
        elif explicit:
            self.IMPLICIT_RX_FLIT_SEQ_NUM = n
            self.NON_IDLE_EXPLICIT_SEQ_NUM_FLIT_RCVD = True
        elif not self.NON_IDLE_EXPLICIT_SEQ_NUM_FLIT_RCVD:
            pass
        elif payload:
            if not nwa or prior:
                self.IMPLICIT_RX_FLIT_SEQ_NUM = seq_add(self.IMPLICIT_RX_FLIT_SEQ_NUM, 1)
        elif nwa and not prior:  # valid NOP right after an invalid NOP
            self.IMPLICIT_RX_FLIT_SEQ_NUM = seq_add(self.IMPLICIT_RX_FLIT_SEQ_NUM, -1)

    # helpers named as in the spec pseudo-code
    def _bad_seq(self) -> bool:
        return seq_sub(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, self.IMPLICIT_RX_FLIT_SEQ_NUM) > 511

    def _bad_nop_seq(self) -> bool:
        return self._bad_seq() or self.IMPLICIT_RX_FLIT_SEQ_NUM == self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM

    def _duplicate(self) -> bool:
        return seq_sub(self.TX_ACKNAK_FLIT_SEQ_NUM, self.IMPLICIT_RX_FLIT_SEQ_NUM) < 511

    def _nak_schedule(self) -> None:          # Nak Schedule 1 / 2 / 6 with a Standard Nak
        if self.NAK_SCHEDULED and self.NAK_SCHEDULED_TYPE == SELECTIVE:
            self.stats["sel_lost"] += 1
        self.TX_ACKNAK_FLIT_SEQ_NUM = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, -1)
        self.NAK_SCHEDULED = True
        self.NAK_SCHEDULED_TYPE = STANDARD
        self._purge_rx_retry_buf()
        self.NAK_WITHDRAWAL_ALLOWED = False

    def _purge_rx_retry_buf(self) -> None:
        self.rx_retry_buf.clear()
        self.RX_RETRY_BUFFER_OVERFLOW = False
        self.RX_RETRY_BUFFER_LAST_FLIT_SEQ_NUM = 0

    def _selective_nak(self) -> None:
        """Exactly the flit NEXT_EXPECTED was lost: ask for it alone."""
        self._purge_rx_retry_buf()
        self.TX_ACKNAK_FLIT_SEQ_NUM = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, -1)
        self.NAK_SCHEDULED = True
        self.NAK_SCHEDULED_TYPE = SELECTIVE
        self.NEXT_RX_FLIT_SEQ_NUM_TO_STORE = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, 1)

    def _selective_nak_procedure(self, explicit, tlp) -> None:
        """selective_nak_procedure(): a Payload Flit while a Selective Nak is scheduled."""
        n = self.IMPLICIT_RX_FLIT_SEQ_NUM
        if self._duplicate():
            self._discard()
            self.stats["duplicates"] += 1
        elif explicit and n == self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM:
            last = self.RX_RETRY_BUFFER_LAST_FLIT_SEQ_NUM if self.rx_retry_buf else n
            self.TX_ACKNAK_FLIT_SEQ_NUM = last
            self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM = seq_add(last, 1)
            flits = [tlp, *self.rx_retry_buf]
            if self.RX_RETRY_BUFFER_OVERFLOW:                    # Nak Schedule 5
                self.NAK_SCHEDULED_TYPE = STANDARD
            else:                                                # Ack Schedule 2
                self.NAK_SCHEDULED = False
                self.stats["sel_done"] += 1
            self._purge_rx_retry_buf()
            self.NAK_WITHDRAWAL_ALLOWED = False
            for t in flits:
                self._deliver(t)
        elif n == self.NEXT_RX_FLIT_SEQ_NUM_TO_STORE:
            if len(self.rx_retry_buf) >= self.cfg.rx_retry_depth:    # Nak Schedule 4
                self.stats["overflows"] += 1
                if self.rx_retry_buf and self.rng.random() < self.cfg.overflow_keep:
                    self.RX_RETRY_BUFFER_OVERFLOW = True
                else:
                    self._nak_schedule()
            else:                                                # Nak Schedule 3
                self.rx_retry_buf.append(bytes(tlp))
                self.RX_RETRY_BUFFER_LAST_FLIT_SEQ_NUM = n
                self.NEXT_RX_FLIT_SEQ_NUM_TO_STORE = seq_add(n, 1)
                self.stats["stored"] += 1
            self.NAK_WITHDRAWAL_ALLOWED = False
        else:
            self._nak_schedule()                                 # Nak Schedule 2

    def _deliver(self, tlp: bytes) -> None:
        self.delivered.append(bytes(tlp))
        self.stats["rx_payload_ok"] += 1
        if self.on_deliver:
            self.on_deliver(bytes(tlp))

    def _discard(self) -> None:
        self.NAK_WITHDRAWAL_ALLOWED = False
        self.stats["discarded"] += 1

    def _standard_nak_procedure(self, explicit, tlp) -> None:
        if self._duplicate():
            if self.NAK_SCHEDULED:
                self._discard()
            else:
                self._nak_schedule()
        elif explicit and self.IMPLICIT_RX_FLIT_SEQ_NUM == self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM:
            # Ack Schedule 1
            self.NAK_SCHEDULED = False
            self.TX_ACKNAK_FLIT_SEQ_NUM = self.IMPLICIT_RX_FLIT_SEQ_NUM
            self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM = seq_add(self.IMPLICIT_RX_FLIT_SEQ_NUM, 1)
            self.NAK_WITHDRAWAL_ALLOWED = False
            self._deliver(tlp)
        elif self.NAK_SCHEDULED:
            self._discard()
        else:
            self._nak_schedule()

    def _ack_nak_discard(self, valid, idle, explicit, payload, prior, n, tlp) -> None:
        """Ack, Nak, and Discard Rules (§4.2.3.4.2.1.5)."""
        selective = self.NAK_SCHEDULED and self.NAK_SCHEDULED_TYPE == SELECTIVE
        if not valid:
            if selective:
                self._nak_schedule()                             # Nak Schedule 6
            elif self.NAK_SCHEDULED:
                self._discard()                                  # Flit Discard 1
            elif self.NAK_WITHDRAWAL_ALLOWED:
                self._nak_schedule()                             # Nak Schedule 1
            else:
                self.NAK_WITHDRAWAL_ALLOWED = True               # Nak Schedule 0
                self.stats["discarded"] += 1
            return
        if self.tx_phase == PH_NORMAL and explicit and n == 0:
            self._discard()                                      # Flit Discard 2 (IDLE Flit in L0)
            if not idle:
                self.stats["protocol_errors"] += 1
            return
        if self.NAK_WITHDRAWAL_ALLOWED and idle:
            # an IDLE Flit after the handshake: neither a NOP nor a Payload Flit (§4.2.3.4), so no number to check; the next
            # flit with a number tells what the invalid one was
            self.stats["discarded"] += 1
            return
        if self.NAK_WITHDRAWAL_ALLOWED:
            self.NAK_WITHDRAWAL_ALLOWED = False
            if prior:
                # one Payload Flit was lost: its number is the one expected next, and this flit follows it. With more
                # lost, or a duplicate, a Standard Nak is chosen
                one = self.IMPLICIT_RX_FLIT_SEQ_NUM == seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, int(payload))
                # after two Explicit flits the lost one may have been the third, and a replay may start there
                # (§4.2.3.4.2.1.7 names no position in the group): the flits that follow would get wrong numbers
                blind = len(self.lost_after) == 2 and "-" not in self.lost_after
                self.stats["blind"] += int(one and blind)
                if one and not blind and self.rng.random() < self.cfg.sel_nak:
                    self._selective_nak()
                    if payload:
                        self._selective_nak_procedure(explicit, tlp)
                elif not payload:
                    self._nak_schedule()
                else:
                    self._standard_nak_procedure(explicit, tlp)
            else:
                if self._bad_seq() or (not payload and self._bad_nop_seq()):
                    self._nak_schedule()                         # Nak Schedule 2
                else:                                            # withdraw the Nak
                    if (payload and self._duplicate()) or not payload:
                        self.TX_ACKNAK_FLIT_SEQ_NUM = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, -1)
                        self.stats["discarded"] += 1
                    elif self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM == self.IMPLICIT_RX_FLIT_SEQ_NUM:
                        self.TX_ACKNAK_FLIT_SEQ_NUM = self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM   # Ack Schedule 3
                        self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, 1)
                        self._deliver(tlp)
            return
        if not payload:
            # the number of a NOP Flit is that of the last Payload Flit: in sequence with the flits stored, it is only
            # discarded (example in §4.2.3.4.2.1, step 8); by the pseudo-code it would end every Selective Nak
            stored = seq_add(self.NEXT_RX_FLIT_SEQ_NUM_TO_STORE, -1 if not self.RX_RETRY_BUFFER_OVERFLOW else 0)
            if selective and self.IMPLICIT_RX_FLIT_SEQ_NUM == stored:
                self._discard()
            elif not idle and self._bad_nop_seq():
                self._nak_schedule()                             # Nak Schedule 2
            else:
                self._discard()                                  # Flit Discard 0
        elif selective:
            self._selective_nak_procedure(explicit, tlp)
        elif self.NAK_SCHEDULED:
            self._standard_nak_procedure(explicit, tlp)
        elif self._duplicate():
            self._discard()
            self.stats["duplicates"] += 1
        elif self._bad_seq():
            self._nak_schedule()
        else:                                                    # Ack Schedule 0: forward progress
            self.TX_ACKNAK_FLIT_SEQ_NUM = self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM
            self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM = seq_add(self.NEXT_EXPECTED_RX_FLIT_SEQ_NUM, 1)
            self._deliver(tlp)

    def _rx_acknak(self, cmd: int, n: int) -> None:
        """Received Ack and Nak Processing (§4.2.3.4.2.1.4) and Replay Schedule Rules 1 and 2."""
        if n == 0:
            return
        mx = self.cfg.max_unack
        if seq_sub(seq_add(self.NEXT_TX_FLIT_SEQ_NUM, -1), n) > mx or seq_sub(n, self.ACKD_FLIT_SEQ_NUM) > mx:
            self.stats["protocol_errors"] += 1
            return
        self.stats["rx_acks" if cmd == ReplayCmd.ACK else "rx_naks"] += 1
        self.stats["rx_sel_naks"] += int(cmd == ReplayCmd.SEL_NAK)
        purged = False
        while self.retry_buf and seq_sub(n, self.retry_buf[0].seq) <= mx:
            self.retry_buf.popleft()
            purged = True
            if self.REPLAY_IN_PROGRESS:
                self.replay_idx = max(self.replay_idx - 1, 0)
        if self.REPLAY_IN_PROGRESS and self.replay_idx >= len(self.retry_buf):
            self.REPLAY_IN_PROGRESS = False
        if purged:
            self.REPLAY_TIMEOUT_FLIT_COUNT = 0
        if seq_sub(n, self.ACKD_FLIT_SEQ_NUM) > 0:
            self.FLIT_REPLAY_NUM = 0
        self.ACKD_FLIT_SEQ_NUM = n
        last = seq_add(self.NEXT_TX_FLIT_SEQ_NUM, -1)
        if cmd == ReplayCmd.ACK:
            self.NAK_IGNORE_FLIT_SEQ_NUM = 0
            self.nak_ignore_started = None
            if seq_sub(n, self.TX_REPLAY_FLIT_SEQ_NUM) < mx:
                self.TX_REPLAY_FLIT_SEQ_NUM = 0
            return
        if n == last:
            self.NAK_IGNORE_FLIT_SEQ_NUM = n
        elif n != self.NAK_IGNORE_FLIT_SEQ_NUM:
            self.NAK_IGNORE_FLIT_SEQ_NUM = 0
            self.nak_ignore_started = None
        # Replay Schedule Rule 2: a Standard Nak for the flit whose Selective Replay has not started yet
        if cmd == ReplayCmd.STD_NAK and self.REPLAY_SCHEDULED and not self.REPLAY_IN_PROGRESS and \
                self.REPLAY_SCHEDULED_TYPE == SELECTIVE and seq_add(n, 1) == self.TX_REPLAY_FLIT_SEQ_NUM:
            self.REPLAY_SCHEDULED_TYPE = STANDARD
            self.stats["sel_to_std"] += 1
        # Replay Schedule Rule 1. Nak Ignore Window: 300 ns, but at least nak_ignore_flits
        window = max(self.cfg.nak_ignore_flits, 300 / self.flit_ns if self.flit_ns else 0)
        window_open = self.nak_ignore_started is not None and self.tx_count - self.nak_ignore_started < window
        if any(e.seq == seq_add(n, 1) for e in self.retry_buf) and not self.REPLAY_SCHEDULED and \
                not self.REPLAY_IN_PROGRESS and (self.NAK_IGNORE_FLIT_SEQ_NUM != n or not window_open):
            self.REPLAY_SCHEDULED = True
            self.REPLAY_SCHEDULED_TYPE = SELECTIVE if cmd == ReplayCmd.SEL_NAK else STANDARD
            self.TX_REPLAY_FLIT_SEQ_NUM = seq_add(n, 1)
            self.NAK_IGNORE_FLIT_SEQ_NUM = n
            self.nak_ignore_started = None
