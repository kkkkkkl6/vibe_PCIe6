"""L0p of the link partner (§4.2.6.7): Link width changes inside L0 at 32 and 64 GT/s, either port type.

Negotiation with Link Management DLLPs (§4.2.6.7.1), then
  down  the Lanes that go away send an EIOS in the next Ordered Set slot, the others a SKP
  up    TS1 and TS2 on the Lanes that come back while the stream goes on, an SDS right before a SKP on all Lanes
The transmit side is in hs.HsTx, the receive side in partner.py; this class decides and checks the other Port:
the answer within 1 us, no request while it is not allowed (L0p Enable, Hardware Autonomous Width Disable, 1 us after the
last change), legal widths, the right Lanes with an EIOS."""

from __future__ import annotations

import random

from dv.cov import func
from refmodel import fields
from refmodel.fields_gen import DllpType

REQUEST, ACK, NAK = 0b0100, 0b0110, 0b0111                             # Table 4-44
CODE = {1: 0b0001, 2: 0b0010, 4: 0b0100, 8: 0b1000, 16: 0b0000}
WIDTH = {v: k for k, v in CODE.items()}
IDLE, WAIT, DOWN, UP = "IDLE", "WAIT", "DOWN", "UP"
TICK_NS = 4.0


def encode(cmd: int, width: int, prio: int = 0) -> int:
    w = CODE[width]
    b = fields.to_bytes("dllp_link_mgmt", fields.pack(
        "dllp_link_mgmt", dllp_type=DllpType.LINK_MGMT, lm_type=0, l0p_priority=prio, l0p_cmd=cmd,
        response_payload=0 if cmd == REQUEST else w, link_width=w if cmd == REQUEST else 0))
    return int.from_bytes(b, "big")


class L0p:
    def __init__(self, partner, nak_prob: float = 0.0, seed: int = 1) -> None:
        self.p = partner
        self.rng = random.Random(seed)
        self.nak_prob = nak_prob
        self.dsp = partner.cfg.role.value == "DSP"
        self.enabled = True                    # our L0p Enable
        self.peer_may_ask = True               # what software allowed the other Port ...
        self.peer_may_shrink = True            # ... Hardware Autonomous Width Disable
        self.errors: list[str] = []
        self.stats = func.Stats("l0p_event", dict(down=0, up=0, requests_rx=0, naks_tx=0, naks_rx=0, retries=0, abandoned=0, lost_races=0, won_races=0,
                          implied_acks=0, train_timeouts=0, rx_blocked=0))
        self.drop_tx = 0                       # tests: this many of our DLLPs are lost
        self.drop_rx = 0                       # ... or of the other Port's
        self.no_train = False                  # tests: agree to more width, then do not train
        self.widths: list[int] = []            # width after each change
        self.reset()
        self.t_done = -1e9
        partner.l0p = self
        if partner.flit_link is not None:
            partner.flit_link.l0p = self

    def reset(self) -> None:
        """Left L0, or the start: the configured width."""
        self.state, self.target, self.mine, self.prio = IDLE, 0, False, 0
        self.out: list[int] = []
        self.t_req = self.t_start = 0.0
        self.tries = 0
        self.asked: float | None = None        # the other Port waits for our answer since then
        self.rx_ts2_n = -1
        self.started = False
        self.early: float | None = None        # Lanes left Electrical Idle before our own training started
        self.ts2_rx: dict[int, int] = {}       # TS2 received on Lanes being activated

    # ---------------------------------------------------------------- helpers
    @property
    def now(self) -> float:
        return self.p.t * TICK_NS

    def _err(self, msg: str) -> None:
        self.errors.append(f"t={self.p.t}: {msg}")

    @property
    def usable(self) -> bool:
        return self.p.l0p_capable and self.p.rate != 0 and self.p.state == "L0"

    @property
    def full(self) -> int:
        return self.p.width

    @property
    def width(self) -> int:
        """Present width; both directions agree while nothing is in progress."""
        return len(self.p.rx_act)

    @property
    def busy(self) -> bool:
        return self.state != IDLE

    def lanes(self, lo: int, hi: int) -> list[int]:
        return [self.p.phys_of[k] for k in range(lo, hi)]

    # ---------------------------------------------------------------- directed by the test
    def request(self, width: int, prio: int = 0) -> bool:
        """Ask for another width. False: not possible now."""
        if not self.usable or self.busy or not self.enabled or width == self.width or width > self.full or \
                self.now - self.t_done < 1000 or (self.p.pm is not None and self.p.pm.blocked):
            return False
        self.state, self.target, self.mine, self.prio, self.tries = WAIT, width, True, prio, 0
        self._ask()
        return True

    def _ask(self) -> None:
        self.t_req = self.now
        self._send(encode(REQUEST, self.target, self.prio))

    def _send(self, v: int) -> None:
        if self.drop_tx:
            self.drop_tx -= 1
            return
        self.out.append(v)

    # ---------------------------------------------------------------- DLLPs
    def dllp(self) -> int | None:
        return self.out.pop(0) if self.out else None

    def rx_dllp(self, v: int) -> None:
        f = fields.unpack("dllp_link_mgmt", v.to_bytes(4, "big"))
        cmd, code = f["l0p_cmd"], f["link_width"] if f["l0p_cmd"] == REQUEST else f["response_payload"]
        if f["lm_type"] != 0 or cmd not in (REQUEST, ACK, NAK) or code not in WIDTH:
            return                                                     # silently ignored (§4.2.6.7.1)
        if not self.usable:                    # L0p is a part of L0 (§4.2.6.7). In Recovery the last flits of the
            return                             # Data Stream still come in: a request in them is made again afterwards
        if self.drop_rx:
            self.drop_rx -= 1
            return
        w = WIDTH[code]
        self.stats["rx_blocked"] += self.p.pm is not None and self.p.pm.blocked       # the way to L1 or L2 has begun
        if cmd == REQUEST:
            self._rx_request(w, f["l0p_priority"])
        elif self.state == WAIT and w == self.target:
            if cmd == ACK:
                self._start()
            else:
                self.stats["naks_rx"] += 1
                self.state = IDLE

    def _rx_request(self, w: int, prio: int) -> None:
        self.stats["requests_rx"] += 1
        if not self.peer_may_ask:
            self._err("L0p Request while L0p is not enabled")
        if w > self.full:
            self._err(f"L0p Request for x{w} on a x{self.full} Link")
            return
        if w < self.width and not self.peer_may_shrink:
            self._err("L0p Request for a smaller width with Hardware Autonomous Width Disable set")
        if self.p.pm is not None and self.p.pm.blocked:
            return                                                     # the Link goes to L1: full width afterwards
        if self.state in (DOWN, UP):
            if w == self.target and not self.mine:
                self._send(encode(ACK, w))                             # our first Ack was lost
            elif w != self.target:
                self._err(f"L0p Request for x{w} while the change to x{self.target} is in progress")
            return
        if self.state == WAIT:                                         # both ask at the same time
            if prio and self.prio:
                win = self.target < w or (self.target == w and self.dsp)
            elif prio != self.prio:
                win = bool(self.prio)
            else:
                win = self.target > w or (self.target == w and self.dsp)
            self.stats["won_races" if win else "lost_races"] += 1
            if win:
                return
        elif self.now - self.t_done < 900:
            self._err(f"L0p Request {self.now - self.t_done:.0f} ns after the last change")
        if not self.enabled or (w < self.width and not prio and self.state != WAIT and self.rng.random() < self.nak_prob):
            self.stats["naks_tx"] += 1
            self._send(encode(NAK, w))
            self.state = IDLE
            return
        self._send(encode(ACK, w))
        self.mine, self.target = False, w
        self._start()

    def _start(self) -> None:
        w = self.width
        self.t_start = self.now
        self.rx_ts2_n = -1
        self.started = False
        self.early = None
        if self.target == w:
            self.state = IDLE
        elif self.target < w:
            self.state = DOWN
            self.p.hs_tx.down = self.target
        else:
            self.state = UP
            for i in self.lanes(w, self.target):
                self.p.hist[i].clear()
                self.ts2_rx[i] = 0

    # ---------------------------------------------------------------- called by the partner
    def expects_eios(self, i: int) -> bool:
        """An EIOS on this Lane belongs to a smaller width that is agreed, or that we asked for."""
        return self.state in (WAIT, DOWN) and self.target < self.width and self.p.logical[i] >= self.target

    def rx_down(self, gone: list[int]) -> bool:
        """These Lanes had an EIOS in a slot, the others a SKP."""
        if self.state == WAIT and self.mine:                           # it counts as the Ack (§4.2.6.7)
            self.stats["implied_acks"] += 1
            self._start()
        want = set(self.lanes(self.target, self.width)) if self.state == DOWN else set()
        if set(gone) != want:
            self._err(f"EIOS on lanes {sorted(gone)}, expected on {sorted(want)}")
            return False
        return True

    def rx_join(self, lanes: list[int]) -> None:
        """These Lanes joined the received Data Stream: at least 16 TS2 came before (§4.2.6.7)."""
        for i in lanes:
            if self.ts2_rx.get(i, 0) < 16:
                self._err(f"lane {i}: SDS after {self.ts2_rx.get(i, 0)} TS2")

    def is_side(self, i: int) -> bool:
        """A Lane that is idle or being activated."""
        return self.p.state == "L0" and self.p.rate != 0 and i not in self.p.rx_act

    def step(self) -> None:
        if not self.usable:
            return
        p, tx = self.p, self.p.hs_tx
        if self.state == WAIT and self.now - self.t_req > 2000:
            self.tries += 1
            if self.tries >= 3:
                self.stats["abandoned"] += 1
                self.state = IDLE
            else:
                self.stats["retries"] += 1
                self._ask()
        elif self.state == UP:
            side = self.lanes(len(tx.act), self.target) if len(tx.act) < self.target else []
            rside = self.lanes(self.width, self.target)
            # only the Port that asked starts by itself; the other one waits for our signal (§4.2.6.7)
            if self.mine and not tx.side_sync and side and any(not p.rx_idle[i] for i in rside):
                self.early = self.early or self.now
            # Recovery of the other Port also wakes these Lanes, and its TS1 on the others are seen a little later
            if self.early and self.now - self.early > 600:
                self._err("training started by the Port that did not ask")
                self.early = None
            if not self.started and not self.no_train and (self.mine or any(not p.rx_idle[i] for i in rside)):
                self.started = True
                tx.start_side(side)
            if self.started and side:
                def own(ts, i, kinds):
                    return ts.kind in kinds and (p.rate == 5 or p._own(i, ts))
                if tx.side_four and (all(not p.rx_idle[i] for i in rside) or
                                     any(p._consec(i, 2, lambda ts: ts.kind == 1) for i in rside)):
                    tx.side_four = False
                if all(p._consec(i, 8, lambda ts, i=i: own(ts, i, (1, 2))) for i in rside):
                    tx.side_ts2 = True
                if self.rx_ts2_n < 0 and tx.side_ts2 and all(
                        p._consec(i, 1, lambda ts: ts.kind == 2) for i in rside):
                    self.rx_ts2_n = tx.side_ts2_sent
                if self.rx_ts2_n >= 0 and tx.side_ts2_sent - self.rx_ts2_n >= 16 and \
                        all(p._consec(i, 8, lambda ts, i=i: own(ts, i, (2,))) for i in rside):
                    tx.side_done = True
            if not self.no_train and self.now - self.t_start > p.cfg.ticks("rcv_lock") * TICK_NS:
                self.stats["train_timeouts"] += 1
                p.retrain()
        if self.state in (DOWN, UP) and len(tx.act) == self.target == self.width:
            self.stats["down" if self.state == DOWN else "up"] += 1
            self.widths.append(self.target)
            if self.target <= 4:
                func.hit("l0p", f"{func.RATE[p.rate]}/x{self.target}/{self.state.lower()}/" +
                         ("partner asks" if self.mine else "dut asks"))
            self.state, self.t_done = IDLE, self.now
