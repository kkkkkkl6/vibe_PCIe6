"""Transaction Layer of the VIP link partner (Flit Mode, VC0).

Sits on top of FlitLink (dv/vip/link/flitlink.py) through its hooks:

  TX   send(tlp) puts a TLP into the Posted, Non-Posted or Completion queue. When the flit layer has
       room for a Payload Flit it pulls 236 TLP bytes: queue heads that are allowed by the ordering
       rules (§2.4.1) and by the shared credit gate (§2.6.1, Equation 2-8, blocks of 4) are packed
       with refmodel.flit.FlitPacker (NOP rules, at most 8 TLPs per flit half).
  RX   TLP areas of received Payload Flits are cut into TLPs (refmodel.flit.TlpExtractor), counted
       against the advertised credits (Equation 2-14) and queued in arrival order. The owner (Root
       Complex or Endpoint model) takes them with service(); each TLP taken frees its credits.
  FC   One UpdateFC (shared) per flit in DL_Active, rotating P, NP, Cpl (skipping infinite ones).
       Received UpdateFC and Optimized_Update_FC raise the transmit limits.

Only shared credits are used: the partner must advertise Zero dedicated credits (Table 3-2 row 4).
"""

from __future__ import annotations

import logging
import random
from collections import deque
from dataclasses import dataclass, field

from dv.cov import func
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod
from refmodel.fc import SharedRx, SharedTx, credits_for
from refmodel.fields_gen import DllpFcKind, FcScale

FC_TYPES = ("P", "NP", "CPL")
_FC_OF = {"PR": "P", "NPR": "NP", "CPL": "CPL"}
_UPD = {"P": DllpFcKind.UPDATEFC_P, "NP": DllpFcKind.UPDATEFC_NP, "CPL": DllpFcKind.UPDATEFC_CPL}
_UPD_KIND = {int(v): k for k, v in _UPD.items()}
_SHIFT = {0: 0, 1: 0, 2: 2, 3: 4}               # credits per FC unit by scale (Table 3-5): x1, x1, x4, x16
_HDR_FS = {0: 8, 1: 8, 2: 10, 3: 12}            # Table 2-47
_DATA_FS = {0: 12, 1: 12, 2: 14, 3: 16}


def fc_class(tlp_bytes: bytes) -> str | None:
    """P, NP, CPL, or None for a NOP / prefix."""
    t = tlp_bytes[0]
    while tlpmod.is_prefix_type(t):
        tlp_bytes = tlp_bytes[4:]
        t = tlp_bytes[0]
    return _FC_OF.get(fields.tlp_type_info(t)["fc"])


def tlp_credits(tlp_bytes: bytes) -> tuple[int, int]:
    """(header, data) credits of one TLP (§2.6.1, Table 2-46)."""
    while tlpmod.is_prefix_type(tlp_bytes[0]):
        tlp_bytes = tlp_bytes[4:]
    d = fields.unpack("tlp_dw0", tlp_bytes[:4])
    return credits_for(tlpmod.payload_dw(d["tlp_type"], d["length"]))


@dataclass
class TlConfig:
    # Shared credits this side advertises: (header, data); 0 = infinite. Must match the flit layer's
    # InitFC values (FlitLinkConfig.shared_fc).
    adv: dict[str, tuple[int, int]] = field(default_factory=lambda: {"P": (32, 256), "NP": (32, 4),
                                                                      "CPL": (32, 256)})
    idle_prob: float = 0.0       # chance of NOPs (to a 4-DW boundary) before a TLP, to vary packing
    service_prob: float = 1.0    # chance per call that service() hands TLPs to the owner
    service_max: int = 64        # most TLPs handed over per service() call
    seed: int = 1


class TransactionLayer:
    def __init__(self, flitlink, cfg: TlConfig | None = None, name: str = "") -> None:
        self.fl = flitlink
        self.cfg = cfg or TlConfig()
        self.name = name
        self.log = logging.getLogger(f"vip.{name}.tl")
        self.rng = random.Random(self.cfg.seed)
        self.errors: list[str] = []
        self.break_credits = False
        self.stats = dict(tx_tlps=0, rx_tlps=0, credit_stalls=0, rx_overflow=0, updatefc_tx=0, updatefc_rx=0)
        self.sent_log: list[bytes] = []      # TLPs in the order they went into flits
        self.queued_log: list[bytes] = []    # TLPs in the order send() was called
        self.on_tx = None                    # callback(tlp bytes) when a TLP goes into a flit
        self.cov_mps, self.cov_segment = 128, None      # for functional coverage: Max_Payload_Size in DW, our Segment
        fl = flitlink
        fl.tlp_pull = self._pull_area
        fl.on_deliver = self._rx_area
        fl.dllp_active = self._next_dllp
        fl.on_fc = self._rx_fc
        self._reset()

    def _reset(self) -> None:
        self.q: dict[str, deque] = {k: deque() for k in FC_TYPES}   # entries: (bytes, stamp)
        self.p_queued = 0
        self.p_sent = 0
        self.packer = flitmodel.FlitPacker()
        self.areas: deque[bytes] = deque()                           # finished flits not yet sent
        self.extractor = flitmodel.TlpExtractor()
        self.tx_fc: dict[tuple[str, str], SharedTx] | None = None    # set at DL_Active
        self.tx_shift: dict[tuple[str, str], int] = {}
        self.rx_fc = {}
        for k in FC_TYPES:
            h, d = self.cfg.adv[k]
            self.rx_fc[(k, "H")] = SharedRx(8)
            self.rx_fc[(k, "D")] = SharedRx(12)
            self.rx_fc[(k, "H")].init(h)
            self.rx_fc[(k, "D")].init(d)
        self.rx_q: deque[bytes] = deque()
        self.upd_idx = 0
        self.link_epoch = None

    def _err(self, msg: str) -> None:
        self.errors.append(msg)
        self.log.warning(msg)

    # =============================================================== TX
    def send(self, tlp) -> None:
        """Queue a TLP (refmodel.tlp.Tlp or bytes)."""
        self.check_link()
        b = tlp.to_bytes() if isinstance(tlp, tlpmod.Tlp) else bytes(tlp)
        k = fc_class(b)
        if k is None:
            raise ValueError("cannot send a NOP or a bare prefix")
        self.queued_log.append(b)
        if k == "P":
            self.p_queued += 1
            self.q[k].append((b, 0))
        else:
            self.q[k].append((b, self.p_queued))   # may go only after this many Posted TLPs are sent

    @property
    def tx_pending(self) -> int:
        return sum(len(v) for v in self.q.values()) + len(self.areas) + bool(self.packer._cur)

    def _ensure_tx_fc(self) -> bool:
        if self.tx_fc is not None:
            return True
        if not self.fl.dl_up or len(self.fl.remote_fc) < 6:
            return False
        self.tx_fc = {}
        for k in FC_TYPES:
            fc = self.fl.remote_fc[(k, True)]
            ded = self.fl.remote_fc[(k, False)]
            if ded.hdr_fc or ded.data_fc or ded.hdr_scale != FcScale.X1 or ded.data_scale != FcScale.X1:
                self._err(f"{k}: dedicated credits not Zero (01b/0); merged or dedicated credits not supported")
            for part, scale, val, fs in (("H", fc.hdr_scale, fc.hdr_fc, _HDR_FS), ("D", fc.data_scale, fc.data_fc,
                                                                                  _DATA_FS)):
                t = SharedTx(fs[scale])
                # Table 3-2 row 3: infinite = scale 00b with value 0; value 0 with a scale is not legal
                if (scale == 0) != (val == 0):
                    self._err(f"{k} {part}: illegal shared InitFC (scale {scale}, value {val})")
                t.init_limit(val << _SHIFT[scale], infinite=scale == 0 and val == 0)
                self.tx_fc[(k, part)] = t
                self.tx_shift[(k, part)] = _SHIFT[scale]
        return True

    def _eligible(self, k: str) -> bool:
        if not self.q[k]:
            return False
        b, stamp = self.q[k][0]
        if k != "P" and self.p_sent < stamp:
            return False                          # an older Posted TLP is still queued (§2.4.1)
        h, d = tlp_credits(b)
        if not (self.tx_fc[(k, "H")].can_send(h) and self.tx_fc[(k, "D")].can_send(d)):
            if k == "P" and self.break_credits:
                self.stats["over_credit"] = self.stats.get("over_credit", 0) + 1
                return True                       # error injection: sent without credits
            self.stats["credit_stalls"] += 1
            return False
        return True

    def _pick(self) -> bytes | None:
        """Posted first, then Completions, then Non-Posted, among the allowed heads."""
        if not self._ensure_tx_fc():
            return None
        for k in ("P", "CPL", "NP"):
            if self._eligible(k):
                b, _ = self.q[k].popleft()
                h, d = tlp_credits(b)
                for part, n in (("H", h), ("D", d)):
                    if self.tx_fc[(k, part)].can_send(n):   # always, unless break_credits
                        self.tx_fc[(k, part)].consume(n)
                if k == "P":
                    self.p_sent += 1
                func.tlp("rx", b, mps=self.cov_mps, segment=self.cov_segment)
                return b
        return None

    def _pull_area(self) -> bytes | None:
        """Called by the flit layer when it can send a Payload Flit: 236 TLP bytes or None."""
        self.check_link()
        if self.fl.pm is not None and self.fl.pm.blocked:
            return None                           # L1 or L2 is being entered: no TLP is scheduled
        while True:
            self.areas.extend(a for a, _ in self.packer.flits_ready())
            if self.areas:
                return self.areas.popleft()
            b = self._pick()
            if b is None:
                if self.packer._cur:              # a flit has started: finish it with NOPs
                    self.packer.flush()
                    continue
                return None
            if self.cfg.idle_prob and self.rng.random() < self.cfg.idle_prob:
                self.packer.idle()
            self.packer.push(b)
            self.sent_log.append(b)
            self.stats["tx_tlps"] += 1
            if self.on_tx:
                self.on_tx(b)
            # (a long TLP can finish two flits at once: the second waits in self.areas)

    # =============================================================== RX
    def _rx_area(self, area: bytes) -> None:
        self.check_link()
        for t in self.extractor.feed(area):
            k = fc_class(t)
            h, d = tlp_credits(t)
            okh = self.rx_fc[(k, "H")].receive(h) if self.cfg.adv[k][0] else True
            okd = self.rx_fc[(k, "D")].receive(d) if self.cfg.adv[k][1] else True
            if not (okh and okd):
                self.stats["rx_overflow"] += 1
                self._err(f"Receiver Overflow: {k} TLP over the advertised credits")
                continue
            self.stats["rx_tlps"] += 1
            func.tlp("tx", t, mps=self.cov_mps)
            self.rx_q.append(t)

    def service(self) -> list[bytes]:
        """TLPs for the owner, in arrival order; their buffer space is freed now."""
        self.check_link()
        out = []
        if self.rx_q and self.rng.random() < self.cfg.service_prob:
            while self.rx_q and len(out) < self.cfg.service_max:
                t = self.rx_q.popleft()
                k = fc_class(t)
                h, d = tlp_credits(t)
                if self.cfg.adv[k][0]:
                    self.rx_fc[(k, "H")].free(h)
                if self.cfg.adv[k][1]:
                    self.rx_fc[(k, "D")].free(d)
                out.append(t)
        return out

    # =============================================================== FC DLLPs
    def _next_dllp(self) -> int:
        """UpdateFC (shared) for the next type with finite credits, rotating P, NP, Cpl."""
        self.check_link()
        for _ in range(3):
            k = FC_TYPES[self.upd_idx % 3]
            self.upd_idx += 1
            h, d = self.cfg.adv[k]
            if h or d:
                self.stats["updatefc_tx"] += 1
                b = fields.to_bytes("dllp_fc", fields.pack(
                    "dllp_fc", fc_kind=_UPD[k], shared=1, vc=0,
                    hdr_scale=FcScale.X1, hdr_fc=self.rx_fc[(k, "H")].allocated & 0xFF if h else 0,
                    data_scale=FcScale.X1, data_fc=self.rx_fc[(k, "D")].allocated & 0xFFF if d else 0))
                return int.from_bytes(b, "big")
        return 0

    def _rx_fc(self, kind: str, v: int) -> None:
        if not self._ensure_tx_fc():
            return
        self.stats["updatefc_rx"] += 1
        if kind == "dllp":
            f = fields.unpack("dllp_fc", v.to_bytes(4, "big"))
            k = _UPD_KIND[f["fc_kind"]]
            if not f["shared"]:
                if f["hdr_fc"] or f["data_fc"]:
                    self._err("UpdateFC for dedicated credits that were advertised Zero")
                return
            self.tx_fc[(k, "H")].update_limit(f["hdr_fc"] << self.tx_shift[(k, "H")])
            self.tx_fc[(k, "D")].update_limit(f["data_fc"] << self.tx_shift[(k, "D")])
        else:
            f = fields.unpack("opt_update_fc", v.to_bytes(4, "big"))
            self.tx_fc[("NP", "H")].update_limit(f["shared_np_hdr_fc"] << self.tx_shift[("NP", "H")])
            self.tx_fc[("P", "H")].update_limit(f["shared_p_hdr_fc"] << self.tx_shift[("P", "H")])
            self.tx_fc[("P", "D")].update_limit(f["shared_p_data_fc"] << self.tx_shift[("P", "D")])

    # =============================================================== link status
    def check_link(self) -> None:
        """Physical LinkUp = 0 (DL_Down) since the last call: everything goes back to its defaults
        (§2.9.1). Uses the FlitLink's reset count, since LinkUp may already be 1 again."""
        if self.link_epoch is not None and self.link_epoch != self.fl.epoch:
            self._reset()
        self.link_epoch = self.fl.epoch
