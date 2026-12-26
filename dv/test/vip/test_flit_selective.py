"""Selective Nak and Selective Replay (§4.2.3.4.2.1) of the VIP against itself, flit by flit: two FlitLinks joined
by two delay lines, without the Physical Layer.

test_one_lost        one lost Payload Flit costs exactly one replayed flit, and nothing is received twice
test_random          random errors at several rates, round trips, buffer sizes and both encodings; both ends choose
                     Standard or Selective Nak at random; every path of the receiver rules is reached
test_replay_start_lost  the first flit of a replay is lost where the jump back cannot be seen: no Selective Nak
test_rule2           a Standard Nak that follows a Selective Nak turns the waiting replay into a Standard Replay
test_replay_num      FLIT_REPLAY_NUM steps and rollover for both types and encodings (§4.2.3.4.2.1.7)
test_seq_timeout     Recovery after 256 (1b/1b: 512) flits in the Sequence Number Handshake Phase"""

from __future__ import annotations

import os
import random
from collections import Counter, deque

import pytest

from dv.vip.link.flitcheck import DL_STATES, FlitChecker
from dv.vip.link.flitlink import FlitLink, FlitLinkConfig, SELECTIVE, STANDARD
from refmodel.fields_gen import ReplayCmd

SEED = int(os.environ.get("SEED", "1"))


def _corrupt(rng, f):
    b = bytearray(f)
    for k in rng.sample(range(250), 4):
        b[k] ^= rng.randrange(1, 256)
    return bytes(b)


class Pair:
    def __init__(self, rng, cfg_a, cfg_b, delay=5, rate64=True, flit_ns=2.0):
        self.rng = rng
        self.x = [FlitLink(cfg_a, "a"), FlitLink(cfg_b, "b")]
        self.chk = [FlitChecker("a", dut_rules=False), FlitChecker("b", dut_rules=False)]
        self.line = [deque([None] * delay), deque([None] * delay)]
        self.lose = [None, None]        # per sender: fn(info) -> bool, the flit is damaged on the way
        self.info = [{}, {}]
        self.tx_log = [[], []]          # (payload, seq, cmd, replay) of every flit sent
        self.slot = 0
        for i, f in enumerate(self.x):
            f.rate64, f.flit_ns = rate64, flit_ns     # 2 ns: x16 at 64 GT/s
            f.tx_corrupt = lambda g, info, i=i: self._note(i, info)

    def _note(self, i, info):
        self.info[i] = info
        self.tx_log[i].append((info["payload"], info["seq"], info["cmd"], info["replay"]))

    def step(self):
        self.slot += 1
        for i, f in enumerate(self.x):
            l0 = self.slot > 6
            f.set_link(True, l0)
            normal, src = f.tx_phase == "NORMAL", len(f.sent_tlp_areas)
            dl = DL_STATES.index(f.dl)
            g = f.next_tx_flit()
            for t in f.sent_tlp_areas[src:]:
                self.chk[i].took_tlp(t)
            self.chk[i].check(g, in_l0=l0, dl_state=dl, normal_phase=normal)
            bad = l0 and self.lose[i] is not None and self.lose[i](self.info[i])
            self.line[i].append(_corrupt(self.rng, g) if bad else g)
        for i in (0, 1):
            g = self.line[1 - i].popleft()
            if g is not None:
                self.x[i].rx_flit(g)

    def run(self, n, slots=20_000):
        for _ in range(slots):
            self.step()
            if all(len(f.delivered) >= n for f in self.x):
                return
        raise AssertionError(f"stuck: {[(len(f.delivered), f.stats) for f in self.x]}")

    def check(self):
        a, b = self.x
        assert a.delivered == b.sent_tlp_areas[:len(a.delivered)] and b.delivered == a.sent_tlp_areas[:len(b.delivered)]
        for f, c in zip(self.x, self.chk):
            assert not f.errors and f.stats["protocol_errors"] == 0, (f.errors, f.stats)
            assert not c.errors, c.errors[:5]


def _fill(p, rng, n):
    for f in p.x:
        f.tlp_source.extend(rng.randbytes(236) for _ in range(n))


@pytest.mark.parametrize("busy", [True, False])
def test_one_lost(busy):
    """busy: more Payload Flits follow the lost one; else NOP Flits do."""
    rng = random.Random(SEED * 11 + busy)
    p = Pair(rng, FlitLinkConfig(), FlitLinkConfig(sel_nak=1.0), delay=10)
    p.x[0].tlp_source.extend(rng.randbytes(236) for _ in range(100 if busy else 40))
    lost = []

    def lose(info):
        if info["payload"] and not info["replay"] and info["seq"] == 40 and not lost:
            lost.append(info["seq"])
            return True
        return False
    p.lose[0] = lose
    n = 100 if busy else 40
    for _ in range(600):
        p.step()
    a, b = p.x
    p.check()
    assert lost and len(b.delivered) == n
    again = [s for pay, s, _, r in p.tx_log[0] if pay and r]
    assert again == [40], f"replayed {again}"
    assert b.stats["sel_done"] == 1 and b.stats["duplicates"] == 0 and b.stats["tx_sel_naks"] >= 3, b.stats
    assert (b.stats["stored"] > 5) == busy, b.stats
    assert a.stats["sel_replays"] == a.stats["replays"] == 1 and a.FLIT_REPLAY_NUM == 0, a.stats
    # no Standard Nak at any time
    assert all(c != ReplayCmd.STD_NAK for _, _, c, _ in p.tx_log[1])


def test_random():
    total = Counter()
    for k in range(24):
        rng = random.Random(SEED * 1000 + k)
        cfg = [FlitLinkConfig(sel_nak=rng.choice((0.5, 0.9, 1.0)), rx_retry_depth=rng.choice((4, 16, 64)),
                              max_unack=rng.choice((16, 64, 200)), replay_timeout=400, seed=rng.randrange(1 << 30))
               for _ in range(2)]
        p = Pair(rng, *cfg, delay=rng.randrange(1, 40), rate64=bool(k & 1),
                 flit_ns=rng.choice((2.0, 8.0, 32.0)))
        _fill(p, rng, 300)
        rate = rng.choice((0.005, 0.02, 0.06))
        p.lose = [lambda info: rng.random() < rate] * 2
        p.run(300)
        p.check()
        for f in p.x:
            total.update({s: f.stats[s] for s in ("sel_replays", "sel_done", "sel_lost", "stored", "overflows")})
            total["std_replays"] += f.stats["replays"] - f.stats["sel_replays"]
    print(dict(total))
    assert all(total[s] > 10 for s in ("sel_replays", "sel_done", "sel_lost", "stored", "overflows", "std_replays")), \
        total


def test_replay_start_lost():
    """Replays that start on the third Explicit flit of a group, and that flit is lost: the flits after it carry no
    number. Taken for new flits and stored under a Selective Nak, they would be delivered in the wrong place."""
    rng = random.Random(SEED * 77)
    p = Pair(rng, *(FlitLinkConfig(sel_nak=1.0, seed=i) for i in (1, 2)), delay=12)
    _fill(p, rng, 1000)
    lost = [0, 0]

    def lose(i, info):
        lost[i] += info["third"]
        return info["third"]
    p.lose = [lambda info, i=i: lose(i, info) for i in (0, 1)]
    for slot in range(1600):
        for i in (0, 1):
            p.x[i].late_nak |= slot % 60 == 30 * i
        p.step()
    p.check()
    assert min(lost) > 8 and all(f.stats["blind"] > 4 and len(f.delivered) > 600 for f in p.x), (lost, p.x[0].stats)


def _sender(n=8, rate64=True):
    """A FlitLink with n unacknowledged Payload Flits, in the Normal Flit Exchange Phase."""
    f = FlitLink(FlitLinkConfig(), "a")
    f.rate64, f.link_up, f.in_l0, f.dl, f.tx_phase, f.rx_phase = rate64, True, True, "DL_Active", "NORMAL", "NORMAL"
    f.tlp_source.extend(bytes([i]) * 236 for i in range(1, n + 1))
    while f.tlp_source:
        f.next_tx_flit()
    return f


def test_rule2():
    log = []
    f = _sender()
    f.tx_corrupt = lambda g, i: log.append((i["payload"], i["seq"], i["cmd"])) if i["payload"] else None
    f._rx_acknak(ReplayCmd.SEL_NAK, 3)
    assert f.REPLAY_SCHEDULED and f.REPLAY_SCHEDULED_TYPE == SELECTIVE and f.TX_REPLAY_FLIT_SEQ_NUM == 4
    f._rx_acknak(ReplayCmd.STD_NAK, 3)
    assert f.REPLAY_SCHEDULED_TYPE == STANDARD and f.TX_REPLAY_FLIT_SEQ_NUM == 4 and f.stats["sel_to_std"] == 1
    for _ in range(8):
        f.next_tx_flit()
    assert [s for _, s, _ in log] == [4, 5, 6, 7, 8]


@pytest.mark.parametrize("rate64", [False, True])
@pytest.mark.parametrize("kind", [ReplayCmd.STD_NAK, ReplayCmd.SEL_NAK])
def test_replay_num(kind, rate64):
    """The same Nak again and again: no progress. Replays before the rollover, from §4.2.3.4.2.1.7."""
    f = _sender(rate64=rate64)
    want = 7 if rate64 else 6 if kind == ReplayCmd.SEL_NAK else 3
    n = 0
    f._rx_acknak(kind, 3)
    while not f.recovery_req:
        n += 1
        for _ in range(40):                 # the replay, and the end of the Nak Ignore Window
            f.next_tx_flit()
            if f.recovery_req:
                break                       # the Port must enter Recovery (Rule 2): it sends no further flit here
        else:
            f._rx_acknak(kind, 3)
        assert n < 20
    assert f.stats["replays"] == want and f.stats["rollovers"] == 1, f.stats
    assert f.FLIT_REPLAY_NUM == 0
    # Rule 2 does not clear REPLAY_SCHEDULED, other than Rules 0 and 1: the replay is still due, and is the next thing sent
    assert f.REPLAY_SCHEDULED
    sent = [f.next_tx_flit() for _ in range(6)]
    assert f.stats["replays"] == want + 1 and not f.REPLAY_SCHEDULED and sent


@pytest.mark.parametrize("rate64", [False, True])
def test_seq_timeout(rate64):
    f = FlitLink(FlitLinkConfig(), "a")
    f.rate64 = rate64
    f.set_link(True, True)
    n = 0
    while not f.recovery_req:
        f.next_tx_flit()
        n += 1
        assert n < 600
    assert n == (512 if rate64 else 256)
