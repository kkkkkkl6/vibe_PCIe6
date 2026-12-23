"""Link equalization of the VIP link partner at 32 and 64 GT/s (§4.2.4, §4.2.7.4.2).

Covers what the partner needs in Configuration.Complete (Equalization Bypass / No Equalization Needed), in
Recovery.RcvrCfg (EQ TS2, precode request) and all phases of Recovery.Equalization, for both Port types.

  Phase  Downstream Port                      Upstream Port
  0      -                                    EC = 00b with its starting preset
  1      EC = 01b, FS and LF                  EC = 01b, FS and LF
  2      answers the requests (EC = 10b)      asks for presets / coefficients, keeps the best
  3      asks, keeps the best (EC = 11b)      answers (EC = 11b)

At 64 GT/s TS0 are used as in Table 4-51. Requests are a random mix per Lane: presets, legal coefficients, and
requests that must be rejected (illegal coefficients, a Reserved preset). Every answer is compared with the setting
the other transmitter really has (port.peer_eq) and with the 500 ns limit; each problem is a warning of the partner.
The figure of merit comes from the channel (port.fom)."""

from __future__ import annotations

import random
from itertools import islice
from typing import TYPE_CHECKING

from refmodel.fields_gen import LinkSpeeds

from .codec import EqInfo, TrainingSet
from .config import Role
from .eqtab import Coef, coef_legal, preset_coef
from .rates import NAME, R2G5, R32G, R64G, STEP_BITS, STEP_TICKS, top_rate

if TYPE_CHECKING:
    from .partner import LinkPartner

NS500 = 125                    # ticks
NS1000 = 250


class Equalizer:
    def __init__(self, p: "LinkPartner") -> None:
        self.p, self.cfg = p, p.cfg
        self.dsp = p.cfg.role == Role.DOWNSTREAM
        self.rng = random.Random(p.cfg.eq_seed)
        self.fs, self.lf = p.cfg.eq_fs, p.cfg.eq_fs // 3
        self.log: list[tuple] = []       # (rate, lane, request, accepted, figure of merit) of our requests
        self.best: dict[tuple[int, int], tuple] = {}         # (rate, lane) -> (request, figure of merit) kept
        self.answered: dict[tuple[int, int], list] = {}      # (rate, lane) -> [(request, accepted)] of the partner
        self.last_preset: dict[tuple[int, int], int] = {}    # (rate, lane) -> last preset asked for
        self.phases: list[tuple[int, int]] = []              # (rate, phase) in order
        self.reset()

    def reset(self) -> None:
        """Detect: nothing negotiated, no settings, no precoding (§4.2.2.5)."""
        self.noeq = self.bypass = False
        self.done = {R32G: False, R64G: False}
        self.start = False                      # start_equalization_w_preset
        self.partner_top = R2G5                 # highest rate the other Port advertised since Detect
        self.dllp_seen = False
        self.tx_precode: dict[int, dict[int, bool]] = {R32G: {}, R64G: {}}
        self.rx_precode = {R32G: False, R64G: False}
        self.cur: dict[int, dict[int, tuple[int, Coef]]] = {R32G: {}, R64G: {}}     # lane -> (preset, coefficients)
        self.given: dict[int, int] = {}         # lane -> preset received in EQ TS2
        self.sent_pre: dict[int, dict[int, int]] = {R32G: {}, R64G: {}}             # ... and sent
        self.bad_given: dict[int, int] = {}
        self.phase = -1
        self.t_phase = 0.0
        self.req: dict[int, tuple] = {}         # lane -> (request, Reset EIEOS Interval Count)
        self.after_eq = False                   # Recovery.RcvrLock was entered from a finished equalization

    # ================================================================ negotiation and speed change
    def negotiate(self, sent: int, received: set[int], common: int) -> None:
        """§4.2.7.3.6, Enhanced Link Behavior Control sent and received in Configuration.Complete."""
        if common == R2G5 or len(received) != 1:
            return
        got = received.copy().pop()
        self.noeq = sent == got == 0b10
        self.bypass = not self.noeq and sent in (0b01, 0b10) and got in (0b01, 0b10)
        if self.noeq:
            self.done = {R32G: True, R64G: True}

    def top(self) -> int:
        return min(top_rate(self.cfg.link_speeds), self.partner_top)

    def next_rate(self) -> int | None:
        """Lowest common rate that still needs equalization."""
        if not self.bypass:
            return None
        return next((r for r in (R32G, R64G) if r <= self.top() and not self.done[r]), None)

    def speeds(self) -> int:
        """Supported Link Speeds to advertise in Recovery: a Downstream Port names no rate above the one that is
        equalized next (§4.2.4); 64 GT/s is reached from 32 GT/s."""
        nxt = self.next_rate()
        if self.dsp and nxt is not None and (nxt == R32G or self.p.rate == R2G5):
            return LinkSpeeds.UPTO_32G
        return self.cfg.link_speeds

    def _target(self) -> int | None:
        """The rate EQ TS2 of Recovery.RcvrCfg are about: 32 GT/s from 2.5 GT/s (bypass), 64 GT/s from 32 GT/s."""
        return {R2G5: R32G, R32G: R64G}.get(self.p.rate)

    def eq_ts2(self, lane: int) -> tuple[int, bool] | None:
        """(preset, precode request) for EQ TS2 in Recovery.RcvrCfg, None: standard TS2 (§4.2.7.4.4)."""
        t = self._target()
        if t is None or not self.p.dsc or not self.bypass or self.done[t] or self.top() < t:
            return None
        pre = self.cfg.eq_precode[t == R64G]
        if not self.dsp and not pre and not self.cfg.eq_usp_ts2:
            return None
        s = self.sent_pre[t]
        if lane not in s:
            pr = self.cfg.eq_partner_preset
            s[lane] = self.rng.randrange(11) if pr is None else pr
        return s[lane], pre

    def leave_rcvrcfg(self, target: int, lanes: list[int]) -> None:
        """Recovery.RcvrCfg -> Recovery.Speed after a successful negotiation (§4.2.7.4.4)."""
        self.start, self.given = False, {}
        if target == R2G5 or target == self.p.rate:
            return
        got = {}
        for i in lanes:
            last = list(islice(reversed(self.p.hist[i]), 8))
            if len(last) == 8 and all(ts.kind == 2 and ts.eq_ts == last[0].eq_ts for ts in last) and last[0].eq_ts:
                got[i] = last[0].eq_ts
                if not self.dsp and self.p.rate == R2G5 and top_rate(last[0].rate_id >> 1 & 0x1F) != R32G:
                    self.p._warn("EQ TS2 at 2.5 GT/s do not advertise 32 GT/s as the highest rate")
        sent = self.eq_ts2(lanes[0])
        need = self.bypass and not self.done[target]
        self.start = need and (self.dsp or bool(got))
        if need and not self.dsp and len(got) != len(lanes):
            self.p._warn(f"EQ TS2 received on {len(got)} of {len(lanes)} Lanes")
        self.given = {i: e[0] for i, e in got.items()}
        for i, e in got.items():
            self.tx_precode[target][i] = e[1]
        if sent is not None:
            self.rx_precode[target] = sent[1]

    def enter_rate(self, rate: int, lanes: list[int]) -> None:
        """The line rate changed: transmitter settings before the first bit (§4.2.7.4.1)."""
        self.bad_given = {}
        self.t_late: dict[int, float] = {}
        self.p.port.set_fs_lf(rate, self.fs, self.lf)
        for i in lanes:
            if self.start and self.given.get(i, 99) <= 10:
                pre = self.given[i]
            elif not self.start and i in self.cur[rate]:
                pre = None
            else:
                pre = 4 if rate == R32G else 0
                if self.start and i in self.given:
                    self.bad_given[i] = self.given[i]
            if pre is not None:
                self.cur[rate][i] = pre, preset_coef(rate, pre, self.fs)
            self.p.port.set_tx_eq(i, self.cur[rate][i][1])

    # ================================================================ phases
    def _set_phase(self, n: int) -> None:
        self.phase, self.t_phase = n, self.p.port.now()
        self.phases.append((self.p.rate, n))
        self.p.log.info("t=%s Recovery.Equalization phase %d at %s", self.p.t, n, NAME[self.p.rate])
        self.p._clear_hist()
        self.ts1 = False                # 64 GT/s: TS1 instead of TS0 from now on
        self.seen: dict[int, tuple] = {}
        self.todo: dict[int, tuple] = {}
        self.ans: dict[int, tuple] = {}
        self.req = {}
        self.finished = False
        if n == (3 if self.dsp else 2):
            self._plan()

    def enter(self) -> None:
        self.start = False
        self.done[self.p.rate] = True
        self.ext_ok = False
        self.p.stats["eq_runs"] += 1
        self._set_phase(1 if self.dsp else 0)

    def _all(self, n: int, pred) -> bool:
        return all(self.p._consec(i, n, pred) for i in self.p.cfg_lanes)

    def _ec(self, n: int, ec: int, kind: int | None = None) -> bool:
        return self._all(n, lambda ts: ts.eq is not None and ts.eq.ec == ec and ts.kind != 2 and (
            kind is None or ts.kind == kind))

    def _limit(self) -> str:
        r = self.p.rate == R64G
        return {(True, 1): "eq_24", (True, 2): ("eq_32", "eq_64")[r], (True, 3): ("eq_24", "eq_48")[r],
                (False, 0): "eq_12", (False, 1): "eq_12", (False, 2): ("eq_24", "eq_48")[r],
                (False, 3): ("eq_32", "eq_64")[r]}[(self.dsp, self.phase)]

    def step(self) -> str | None:
        """One look at the received TS; returns the next state, "lock" or "speed"."""
        n, hs64 = self.phase, self.p.rate == R64G
        k01 = 0 if hs64 else 1           # TS0 or TS1 in phases 0 and 1 (Table 4-51)
        nxt = None
        if self.dsp:
            if n == 1:
                if not self.ext_ok and self._all(2, lambda ts: ts.kind == k01 and not ts.eq.extend):
                    self.ext_ok = True
                if self._ec(2, 1, k01):
                    self._check_fslf()
                    nxt = 2
            elif n == 2:
                if hs64 and not self.ts1 and self._ec(2, 2, 0):
                    self.ts1 = True
                if self._ec(2, 3):
                    nxt = 3
                else:
                    self._respond(2)
            elif self._request() and self._all(2, lambda ts: ts.kind == 1 and not ts.eq.extend):
                return self._finish()
        elif n == 0:
            if self._all(2, lambda ts: ts.kind == k01 and ts.eq.ec == 1 and not (hs64 and ts.eq.extend)):
                self._check_fslf()
                nxt = 1
        elif n == 1:
            if self._ec(2, 2):
                nxt = 2
            elif self._ec(8, 0):
                return self._finish()
        elif n == 2:
            if self._request() and self._all(2, lambda ts: ts.kind == 1 and not ts.eq.extend):
                nxt = 3
        else:
            if hs64 and not self.ts1 and self._ec(2, 3, 1):
                self.ts1 = True
            if self._ec(2, 0, 1):
                return self._finish()
            self._respond(3)
        if nxt is not None:
            self._set_phase(nxt)
        elif self.p.port.now() - self.t_phase >= self.cfg.ticks(self._limit()):
            self.p.log.info("t=%s phase %d timeout", self.p.t, n)
            self.phases.append((self.p.rate, -1))
            return "speed"
        return None

    def _finish(self) -> str:
        self.after_eq = True
        self.p.log.info("t=%s equalization done at %s", self.p.t, NAME[self.p.rate])
        return "lock"

    def _check_fslf(self) -> None:
        """FS, LF and the starting preset in the TS of Phase 1."""
        rate = self.p.rate
        self.pfs, self.plf = 0, 0
        for i in self.p.cfg_lanes:
            e = self.p.hist[i][-1].eq
            self.pfs, self.plf = e.fs, e.lf
            if (e.fs, e.lf) != self.p.port.peer_fs_lf(rate):
                self.p._warn(f"lane {i}: FS/LF {e.fs}/{e.lf}, the transmitter has {self.p.port.peer_fs_lf(rate)}")
                return
            coef = self.p.port.peer_eq(i)[1]
            want = self.sent_pre[rate].get(i)
            if want is not None and want <= 10 and (e.preset != want or coef != preset_coef(rate, want, e.fs)):
                self.p._warn(f"lane {i}: starting preset {e.preset} with {coef}, asked for {want}")
            if want is not None and want > 10 and e.preset != want:
                # any setting may be used for a Reserved preset, but its number must be sent back (§4.2.4)
                self.p._warn(f"lane {i}: starting preset {e.preset} sent back, the Reserved {want} was given")
            if self.p.hist[i][-1].kind == 1 and e.coef[3] != coef[3]:
                self.p._warn(f"lane {i}: post-cursor {e.coef[3]} in Phase 1, the transmitter has {coef[3]}")

    # ---------------------------------------------------------------- answering
    @staticmethod
    def _key(e: EqInfo) -> tuple:
        return ("preset", e.preset) if e.use_preset else ("coef", e.coef)

    def _respond(self, ec: int) -> None:
        p, rate, now = self.p, self.p.rate, self.p.port.now()
        for i in p.cfg_lanes:
            h = p.hist[i]
            if len(h) >= 2 and all(ts.kind != 2 and ts.eq is not None and ts.eq.ec == ec and (self.dsp or ts.kind == 1)
                                   for ts in islice(reversed(h), 2)):
                key = self._key(h[-1].eq)
                if key == self._key(h[-2].eq) and key != self.seen.get(i):
                    self.seen[i] = key
                    kind, v = key
                    ok = v <= 10 and v not in self.cfg.eq_reject if kind == "preset" else \
                        coef_legal(v, self.fs, self.lf)
                    self.todo[i] = now + self.rng.uniform(0, 75), key, ok       # well inside 500 ns
                    self.t_late[i] = now + self.rng.uniform(75, 110)            # the new setting is on the pins
            if i in self.todo and now >= self.todo[i][0]:
                _, (kind, v), ok = self.todo.pop(i)
                pre, coef = self.cur[rate][i]
                self.answered.setdefault((rate, i), []).append(((kind, v), ok))
                if ok:
                    new = (v, preset_coef(rate, v, self.fs)) if kind == "preset" else (pre, v)
                    self.cur[rate][i] = new
                    p.port.set_tx_eq(i, new[1], self.t_late[i] - now)
                    self.ans[i] = (*new, False)
                else:
                    self.ans[i] = (v, coef, True) if kind == "preset" else (pre, v, True)

    # ---------------------------------------------------------------- requesting
    def _plan(self) -> None:
        """The same number of requests on every Lane, in a random order of its own."""
        rate, rng = self.p.rate, self.rng
        self.plan: dict[int, list[tuple]] = {}
        self.cand: dict[int, list[tuple]] = {}
        for i in self.p.cfg_lanes:
            reqs = [("preset", k) for k in rng.sample(range(11), self.cfg.eq_requests)]
            if self.cfg.eq_special:
                c = list(preset_coef(R32G, rng.choice([0, 1, 2, 3]), self.pfs))      # C+1 >= 3
                reqs.append(("coef", tuple(c)))
                bad = c[:]
                bad[2] -= 1                                                          # the sum is not FS
                reqs.append(("coef", tuple(bad)))
                reqs.append(("preset", rng.randrange(11, 16)))
            rng.shuffle(reqs)
            self.plan[i] = reqs
            self.cand[i] = []
        self.rate_of_plan = rate
        self._next_request()

    def _next_request(self) -> None:
        self.final = not any(self.plan.values())
        self.before = {i: self.p.port.peer_eq(i) for i in self.p.cfg_lanes}
        # hold the EIEOS off during some requests, never during the last one
        rst = not self.final and self.rng.random() < 0.5
        for i in self.p.cfg_lanes:
            if self.final:
                key, _ = max(self.cand[i], key=lambda c: c[1])
            else:
                key = self.plan[i].pop()
            self.req[i] = (key, rst)
            if key[0] == "preset":
                self.last_preset[(self.p.rate, i)] = key[1]
        self.t_req, self.n_sent, self.t_rx2 = self.p.port.now(), 0, None
        self.p._free_eieos(rst)

    def ts_made(self) -> None:
        """Called for every TS handed to the transmitter: time at which the second TS with the present request has
        arrived at the other end."""
        if self.req and self.t_rx2 is None:
            self.n_sent += 1
            if self.n_sent == 2:
                rate = self.p.rate
                self.t_rx2 = self.p.port.now() + (130 + STEP_BITS[rate]) / STEP_BITS[rate] * STEP_TICKS[rate]

    def _request(self) -> bool:
        if self.finished:
            return True
        now = self.p.port.now()
        if self.t_rx2 is None:
            return False
        ec = 3 if self.dsp else 2

        def match(ts: TrainingSet, key: tuple) -> bool:
            if ts.kind != 1 or ts.eq is None or ts.eq.ec != ec:
                return False
            return ts.eq.preset == key[1] if key[0] == "preset" else ts.eq.coef == key[1]

        ok = all(self.p._consec(i, 2, lambda ts, k=self.req[i][0]: match(ts, k)) for i in self.p.cfg_lanes)
        if now - self.t_rx2 < NS1000 + 50 or (not ok and now - self.t_req < self.cfg.eq_answer_ticks):
            return False
        for i in self.p.cfg_lanes:
            self._evaluate(i, match)
        if self.final:
            self.finished = True
            for i in self.p.cfg_lanes:
                key = self.req[i][0]
                self.best[(self.p.rate, i)] = key, self.p.port.fom(i)
            return True
        self._next_request()
        return False

    def _evaluate(self, i: int, match) -> None:
        p, rate = self.p, self.p.rate
        key = self.req[i][0]
        if not p._consec(i, 2, lambda ts: match(ts, key)):
            p._warn(f"lane {i}: no answer to {key}")
            return
        e = p.hist[i][-1].eq
        t, coef = p.port.peer_eq(i)
        legal = key[1] <= 10 if key[0] == "preset" else coef_legal(key[1], self.pfs, self.plf)
        self.log.append((rate, i, key, not e.reject, p.port.fom(i)))
        if e.reject == legal:
            p._warn(f"lane {i}: {key} {'rejected' if e.reject else 'accepted'}")
            return
        if not legal:
            if (t, coef) != self.before[i]:
                p._warn(f"lane {i}: transmitter changed to {coef} by the rejected request {key}")
            return
        want = preset_coef(rate, key[1], self.pfs) if key[0] == "preset" else key[1]
        if coef != want or e.coef != want:
            p._warn(f"lane {i}: {key} should give {want}; TS1 say {e.coef}, the transmitter has {coef}")
        if want != self.before[i][1] and t - self.t_rx2 - p.port.delay(i) > NS500:
            p._warn(f"lane {i}: {key} effective after {(t - self.t_rx2) * 4:.0f} ns")
        self.cand[i].append((key, p.port.fom(i)))

    # ================================================================ transmitted fields
    def ts_fields(self, i: int) -> tuple[int, EqInfo]:
        """(TS kind, fields) of lane i, Recovery at 32 and 64 GT/s, for states that send TS1 / TS0."""
        rate, n = self.p.rate, self.phase
        pre, coef = self.cur[rate][i]
        base = dict(preset=pre, coef=coef, precode=self.tx_precode[rate].get(i, False))
        if n < 0:
            return 1, EqInfo(**base)
        k0 = 0 if rate == R64G else 1
        if n < 2:
            base.update(fs=self.fs, lf=self.lf)
            if i in self.bad_given:                    # sent back in Phases 0 and 1 (§4.2.4)
                base.update(preset=self.bad_given[i], reject=n == 0)
            return k0, EqInfo(1 if n == 1 and (self.ext_ok or not self.dsp or k0) else 0, **base)
        if n == (3 if self.dsp else 2):
            (kind, v), rst = self.req[i]
            f = dict(preset=v, use_preset=True, coef=coef) if kind == "preset" else dict(preset=0, coef=v)
            return 1 if self.dsp else k0, EqInfo(n, rst, **{**base, **f})
        a = self.ans.get(i)
        if a:
            base.update(preset=a[0], coef=a[1], reject=a[2])
        if self.cfg.eq_mute:
            base.update(preset=15)                 # never the preset that was asked for
        return 1 if self.ts1 else k0, EqInfo(n, **base)

    # ================================================================ checks of the other Port in Recovery
    def check_ts1(self, i: int, ts: TrainingSet) -> None:
        """TS1 of Recovery with EC = 00b: Transmitter Precoding On, and the settings after an equalization."""
        e = ts.eq
        if e.precode != self.rx_precode[self.p.rate]:
            self.p._warn(f"lane {i}: Transmitter Precoding On = {e.precode}")
        if self.after_eq and e.ec == 0:
            coef = self.p.port.peer_eq(i)[1]
            if e.coef != coef:
                self.p._warn(f"lane {i}: TS1 after equalization say {e.coef}, the transmitter has {coef}")
