"""Power management of a Downstream Port (§5.2, §5.3.2.1, §5.4.1.3.1) for the link partner: answers the PM DLLPs of the
Endpoint, blocks its own TLPs, and takes the link partner to L1 or L2.

Checks on the Endpoint:
  * no new Payload Flit between its first request DLLP and the end of the negotiation
  * PM_Active_State_Request_L1 only with ASPM L1 enabled, PM_Enter_L1 only in D3Hot, PM_Enter_L23 only after PME_TO_Ack
  * after a PM_Active_State_Nak, 10 us without requests before the next ones (§5.4.1.3.1)
  * an EIOS only after PM_Request_Ack was sent
"""

from __future__ import annotations

import random
from typing import Callable

from dv.cov import func
from refmodel import tlp as tlpmod
from refmodel.fields_gen import DllpType

ACTIVE, BLOCK, ACK, LOW = "ACTIVE", "BLOCK", "ACK", "LOW"
KINDS = {DllpType.PM_AS_REQUEST_L1: "ASPM", DllpType.PM_ENTER_L1: "PM", DllpType.PM_ENTER_L23: "L23"}
TICK_NS = 4.0


class DspPm:
    def __init__(self, partner, flit_link, tl, nak_prob: float = 0.0, seed: int = 1) -> None:
        self.p, self.fl, self.tl = partner, flit_link, tl
        self.rng = random.Random(seed)
        self.nak_prob = nak_prob
        self.errors: list[str] = []
        self.stats = func.Stats("pm", dict(aspm=0, pm=0, l23=0, wakes=0, naks=0, interrupted=0, l1=0, l2=0),
                                lambda: func.RATE[partner.rate])
        # what software allowed, set by the test or the Root Complex
        self.aspm_ok: Callable[[], bool] = lambda: False
        self.d3: Callable[[], bool] = lambda: False
        self.to_ack: Callable[[], bool] = lambda: False
        self.state = ACTIVE
        self.kind = ""
        self.last_req: float | None = None      # time of the last request DLLP
        self.naked = False                      # ... of a request that was refused
        self.n = 0
        partner.pm = self
        flit_link.pm = self
        partner.on_state.append(self._on_state)

    def _err(self, msg: str) -> None:
        self.errors.append(f"t={self.p.t}: {msg}")

    @property
    def now(self) -> float:
        return self.p.t * TICK_NS

    # ---------------------------------------------------------------- hooks of the flit layer
    def rx_dllp(self, kind: int) -> None:
        name = KINDS[kind]
        t, last = self.now, self.last_req
        self.last_req = t
        ok = {"ASPM": self.aspm_ok, "PM": self.d3, "L23": self.to_ack}[name]()
        if not ok:
            self._err(f"{name} request, not allowed now")
        if self.state in (BLOCK, ACK):
            if name != self.kind:
                self._err(f"{name} request during a {self.kind} negotiation")
            return
        if self.state != ACTIVE:
            return
        if self.naked and name == "ASPM":
            gap = t - last
            if gap < 9500:                       # still the request that was refused
                if gap > 6 * max(self.fl.flit_ns, 40.0) + 300:
                    self._err(f"ASPM request {gap:.0f} ns after a refused one")
                return
        self.naked = False
        if name == "ASPM" and self.rng.random() < self.nak_prob:
            self.naked = True
            self.stats["naks"] += 1
            func.hit("pm_event", "naks")
            self.tl.send(tlpmod.message(0x14, route=4))
            return
        self.state, self.kind = BLOCK, name
        self.stats[name.lower()] += 1

    def new_payload(self) -> None:
        """A Payload Flit that is not a replay arrived."""
        if self.state in (BLOCK, ACK):
            self._err(f"new Payload Flit during a {self.kind} negotiation")

    @property
    def blocked(self) -> bool:
        return self.state != ACTIVE

    def dllp(self) -> int | None:
        """The DLLP for the next flit, or None: the usual one."""
        if self.state == BLOCK and not self.fl.retry_buf:
            self.state = ACK
        self.n += 1
        if self.state == ACK and self.n % 3:
            return DllpType.PM_REQUEST_ACK << 24
        return None

    # ---------------------------------------------------------------- hooks of the LTSSM
    def eios(self) -> str | None:
        """An EIOS arrived in L0: the state to go to, or None (not agreed)."""
        if self.state != ACK:
            return None
        return "L2" if self.kind == "L23" else "L1"

    def wake(self) -> bool:
        return self.tl.tx_pending > 0

    def _on_state(self, old: str, new: str) -> None:
        if new in ("L1", "L2"):
            self.state = LOW
            self.stats[new.lower()] += 1
        elif new == "Recovery.RcvrLock":
            if self.state in (BLOCK, ACK):
                self.stats["interrupted"] += 1
        elif new == "L0" or new == "Detect.Quiet":
            self.state = ACTIVE
        if old == "L0" and new == "Recovery.RcvrLock":
            self.state = ACTIVE                 # §5.2: back to the idle state
        if new == "Detect.Quiet":
            self.naked, self.last_req = False, None
