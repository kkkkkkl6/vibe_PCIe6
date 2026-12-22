"""VIP self-test without a simulator: two VIP link partners train against each other through the
channel model (Downstream Port on side a, Upstream Port on side b).

Covers the M4 "done when": L0 at 2.5 GT/s, x1 to x16, with lane skew, polarity inversion and
lane reversal; plus width mismatch, lane-reversal support combinations, Flit Mode negotiation
and the cases that must NOT train."""

from __future__ import annotations

import os
import random

import pytest

from dv.vip.link.channel import ChannelConfig, DirectPort, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.partner import CFG_COMPLETE, DETECT_ACTIVE, DETECT_QUIET, L0, POLLING_ACTIVE, LinkPartner
from dv.vip.link.sim import LinkPair

WIDTHS = (1, 2, 4, 8, 16)
SEED = int(os.environ.get("SEED", "1"))
L0_TICKS = 4000  # Symbol times of IDLE Flits checked after L0


def _pair(lanes_a, lanes_b, *, seed=SEED, impaired=True, reversal=None, dsp_kw=None, usp_kw=None, **ch_kw):
    print(f"SEED={seed} (rerun with SEED={seed})")
    rng = random.Random(seed * 1000 + lanes_a * 31 + lanes_b)
    if reversal is None:
        reversal = impaired and rng.random() < 0.5
    ch = ChannelConfig.random(lanes_a, lanes_b, rng, reversal=reversal, polarity=impaired,
                              max_skew_ui=50 if impaired else 0, **ch_kw)
    a = LinkConfig(Role.DOWNSTREAM, lanes_a, **(dsp_kw or {}))
    b = LinkConfig(Role.UPSTREAM, lanes_b, **(usp_kw or {}))
    return LinkPair.build(a, b, ch)


def _check_l0(p: LinkPair, width: int, flit: bool = True) -> None:
    for x in (p.a, p.b):
        assert x.state == L0 and x.link_up, x.state
        assert x.width == width, f"{x.cfg.name}: width {x.width}, expected {width}"
        assert x.flit_mode_enabled == flit
        assert not x.warnings, x.warnings
    p.check_lane_maps()
    # each inverted wire is seen and fixed exactly once by the receiver at its far end
    assert p.b.stats["polarity_flips"] == sum(w.invert for w in p.channel.wire_ab)
    assert p.a.stats["polarity_flips"] == sum(w.invert for w in p.channel.wire_ba)
    before = {x.cfg.name: x.stats["idle_flits_rx"] if flit else x.idle_rx_consec for x in (p.a, p.b)}
    p.run(L0_TICKS)
    for x in (p.a, p.b):
        assert x.state == L0
        assert x.stats["l0_errors"] == 0 and x.stats["flits_bad"] == 0, x.stats
        got = (x.stats["idle_flits_rx"] if flit else x.idle_rx_consec) - before[x.cfg.name]
        expect = L0_TICKS * width // 256 - 2 if flit else L0_TICKS - 100
        assert got >= expect, f"{x.cfg.name}: only {got} IDLE Flits / Idle symbols in L0"
    assert p.channel.underflows == 0


@pytest.mark.parametrize("impaired", [False, True], ids=["clean", "skew_pol_rev"])
@pytest.mark.parametrize("width", WIDTHS)
def test_train_to_l0(width, impaired):
    p = _pair(width, width, impaired=impaired)
    p.run_to_l0()
    _check_l0(p, width)
    if impaired and width > 1:
        assert any(p.a.delay) or any(p.b.delay), "skewed lanes should need deskew delays"


@pytest.mark.parametrize("width", (4, 16))
def test_train_reversed_lanes(width):
    p = _pair(width, width, reversal=True)
    p.run_to_l0()
    _check_l0(p, width)
    # side a lane 0 is wired to side b lane n-1: one of the two ends must have reversed its lanes
    assert p.a.logical[0] == width - 1 or p.b.logical[width - 1] == 0


@pytest.mark.parametrize("lanes_a,lanes_b,expect", [(16, 4, 4), (4, 16, 4), (8, 2, 2), (16, 1, 1)])
def test_width_mismatch(lanes_a, lanes_b, expect):
    """Fewer receivers on one side: Detect finds them twice (§4.2.7.1.2), the Link trains narrower."""
    p = _pair(lanes_a, lanes_b)
    p.run_to_l0()
    _check_l0(p, expect)


@pytest.mark.parametrize("dsp_rev,usp_rev", [(True, False), (False, True)])
def test_reversal_one_side(dsp_rev, usp_rev):
    """Either end may do the lane reversal (§4.2.7.3.2-3)."""
    p = _pair(8, 8, reversal=True, dsp_kw=dict(lane_reversal=dsp_rev), usp_kw=dict(lane_reversal=usp_rev))
    p.run_to_l0()
    _check_l0(p, 8)
    reversing = p.a if dsp_rev else p.b
    assert reversing.logical[0] == 7


def test_reversal_unsupported_does_not_train():
    """Reversed board and neither end can reverse: no Link; the LTSSM goes back to Detect."""
    p = _pair(4, 4, reversal=True, dsp_kw=dict(lane_reversal=False), usp_kw=dict(lane_reversal=False))
    p.run(60_000)
    assert p.a.state != L0 and p.b.state != L0
    assert any(new == DETECT_QUIET for t, new in p.a.history if t > 0), "expected a return to Detect"
    assert p.a.warnings


@pytest.mark.parametrize("flit_side", ["dsp", "usp"])
def test_no_flit_mode(flit_side):
    """One side does not advertise Flit Mode: both train in Non-Flit Mode and send Idle data."""
    off = dict(flit_mode=False)
    p = _pair(4, 4, dsp_kw=off if flit_side == "dsp" else None, usp_kw=off if flit_side == "usp" else None)
    p.run_to_l0()
    _check_l0(p, 4, flit=False)


@pytest.mark.parametrize("extra_ui", [80, 100, 150])
def test_skew_too_large_is_flagged(extra_ui):
    """Lane skew past what the receiver can deskew. TS COMs repeat every 16 Symbols, so 8+ Symbols
    of skew look like a smaller skew the other way and the deskew lines up the wrong TS2s (what
    real hardware would do too). The lanes then disagree on data and the VIP must report it."""
    p = _pair(4, 4, impaired=False)
    for w in p.channel.wire_ab[:2]:
        w.segs[0][3] += extra_ui  # extra delay on lanes 0 and 1, added before any data is sent
    p.run(40_000)
    assert any(new == CFG_COMPLETE for _, new in p.b.history)
    assert p.b.stats["lane_misaligned"] > 0
    assert p.b.state != L0 or p.b.stats["l0_errors"] > 0


def test_bit_errors_in_l0_are_reported():
    """Bit errors in L0 must show up in the VIP's error counters (the checker is not blind)."""
    p = _pair(4, 4, impaired=False)
    p.run_to_l0()
    for w in p.channel.wire_ab:
        w.ber = 2e-3
    p.run(8000)
    assert p.channel.bit_errors > 0
    assert p.b.stats["l0_errors"] > 0 or p.b.stats["flits_bad"] > 0 or p.b.stats["rx_os_errors"] > 0


def test_detect_no_partner():
    """Nothing connected: the LTSSM stays between Detect.Quiet and Detect.Active."""
    ch = LinkChannel(ChannelConfig(4, 0))
    a = LinkPartner(LinkConfig(Role.DOWNSTREAM, 4), DirectPort(ch, "a", 4))
    for _ in range(5000):
        a.tick()
    assert a.state in (DETECT_QUIET, DETECT_ACTIVE)
    assert sum(new == DETECT_ACTIVE for _, new in a.history) > 2
    assert all(new != POLLING_ACTIVE for _, new in a.history)
