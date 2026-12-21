"""Block tests of the MAC transmit and control blocks:

  p6_tx         every output bit is decoded by the VIP lane receiver (comma lock, 8b/10b with
                disparity check, Ordered Set parser, descrambler; dv/vip/link/lane.py) and compared
                with what the transmitter was told to send: TS1/TS2 fields (§4.2.5.1), SKP Ordered
                Sets every 1180-1538 Symbol times (§4.2.8.4), Electrical Idle on unused lanes, every
                flit byte in the right lane order (§4.2.3), Idle data (§4.2.1.2)
  p6_pipe_ctrl  PIPE handshakes against a PHY responder with random delays (PIPE §8.2, §8.3, §8.7)
  p6_ltssm      scripted partner: the full path to L0 with the transmitter settings expected in each
                state, every timeout path with its exact length (§4.2.7, FAST_SIM timers), partial
                receiver detection (§4.2.7.1.2), all-PAD exit (§4.2.7.3.2)
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from dv.common.runner import run_cocotb
from dv.vip.link.lane import LaneParser, LaneRx

NL = 4
M80 = (1 << 80) - 1
TX_EI, TX_TS1, TX_TS2, TX_FLIT, TX_IDLE = range(5)


# =============================================================================== p6_tx
@cocotb.test()
async def tx_decode(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("tick_i", "mode_i", "lane_on_i", "link_pad_i", "link_i", "lane_pad_i", "lane_num_i", "rate_id_i",
              "ctrl_i", "logical_i", "wlog2_i", "flit_i"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1

    rx = [LaneRx() for _ in range(NL)]
    ps = [LaneParser() for _ in range(NL)]
    taken: list[bytes] = []
    flit = rng.randbytes(256)
    cur = dict(mode=TX_EI, on=0, link=0, link_pad=0xF, lane_pad=0xF, lanes=[0] * NL, rate=0x2F, logical=list(range(NL)),
               w=4)
    lane_ev: list[list] = [[] for _ in range(NL)]    # per lane: ("TS", ts) / ("SKP", t) / ("D", byte, t)
    sym_t = [0] * NL
    errors = []

    async def tick():
        t = 0
        while True:
            await FallingEdge(dut.clk)
            dut.tick_i.value = t % 2 == 0
            t += 1

    async def feed_flits():
        """flit_take_o is combinational: sample it mid-cycle; the flit is taken at the next edge,
        and only then is the next one offered."""
        nonlocal flit
        while True:
            await FallingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.flit_take_o.value):
                taken.append(flit)
                await RisingEdge(dut.clk)
                flit = rng.randbytes(256)
                dut.flit_i.value = int.from_bytes(flit, "little")

    async def collect():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.tx_data_valid_o.value):
                data, ei = int(dut.tx_data_o.value), int(dut.tx_elec_idle_o.value)
                for l in range(NL):
                    e = (ei >> (4 * l)) & 0xF
                    valid = sum(((1 << 20) - 1) << (20 * k) for k in range(4) if not e >> k & 1)
                    for s in rx[l].push((data >> (80 * l)) & M80, valid, 80):
                        sym_t[l] += 1
                        for ev in ps[l].feed(s, sym_t[l]):
                            lane_ev[l].append(ev + (sym_t[l],))

    dut.flit_i.value = int.from_bytes(flit, "little")
    cocotb.start_soon(tick())
    cocotb.start_soon(collect())
    cocotb.start_soon(feed_flits())

    async def apply(**kw):
        cur.update(kw)
        await FallingEdge(dut.clk)
        dut.mode_i.value, dut.lane_on_i.value = cur["mode"], cur["on"]
        dut.link_i.value, dut.link_pad_i.value, dut.lane_pad_i.value = cur["link"], cur["link_pad"], cur["lane_pad"]
        dut.lane_num_i.value = sum(v << (8 * l) for l, v in enumerate(cur["lanes"]))
        dut.rate_id_i.value = cur["rate"]
        dut.logical_i.value = sum(v << (4 * l) for l, v in enumerate(cur["logical"]))
        dut.wlog2_i.value = cur["w"].bit_length() - 1

    # ---- phases: (settings, cycles); checks per phase below
    phases = [
        (dict(mode=TX_EI, on=0), 50),
        (dict(mode=TX_TS1, on=0xF, link_pad=0xF, lane_pad=0xF), 3000),
        (dict(mode=TX_TS2, on=0xF, link=5, link_pad=0x0, lane_pad=0x0, lanes=[3, 2, 1, 0]), 3000),
        (dict(mode=TX_FLIT, on=0xF, logical=[3, 2, 1, 0], w=4), 6000),
        (dict(mode=TX_TS1, on=0x3, link=5, link_pad=0x0, lane_pad=0x0, lanes=[0, 1, 0, 0]), 2000),
        (dict(mode=TX_FLIT, on=0x3, logical=[1, 0, 0, 0], w=2), 6000),
        (dict(mode=TX_TS1, on=0x1, link=5, link_pad=0x0, lane_pad=0x0, lanes=[0, 0, 0, 0]), 2000),
        (dict(mode=TX_FLIT, on=0x1, logical=[0, 0, 0, 0], w=1), 6000),
        (dict(mode=TX_IDLE, on=0xF, logical=[0, 1, 2, 3], w=4), 2000),
    ]
    marks = []
    for settings, cycles in phases:
        await apply(**settings)
        marks.append(([len(e) for e in lane_ev], len(taken), dict(cur), list(sym_t)))
        await ClockCycles(dut.clk, cycles)
    marks.append(([len(e) for e in lane_ev], len(taken), dict(cur), list(sym_t)))

    # ---- checks
    for l in range(NL):
        assert rx[l].code_errors == 0 and rx[l].disparity_errors == 0, \
            f"lane {l}: {rx[l].code_errors} code / {rx[l].disparity_errors} disparity errors"
    flits_checked = 0
    for pi, (settings, _) in enumerate(phases):
        start, end = marks[pi], marks[pi + 1]
        st = start[2]
        on = [l for l in range(NL) if st["on"] >> l & 1]
        for l in range(NL):
            evs = lane_ev[l][start[0][l]:end[0][l]]
            if l not in on:
                # changes take effect at the next unit boundary: skip the unit in progress (<= 256 symbols)
                late = [e for e in evs if e[0] in ("TS", "D") and e[-1] > start[3][l] + 300]
                assert not late, f"phase {pi}: lane {l} should be idle: {late[:3]}"
                continue
            ts = [e[1] for e in evs if e[0] == "TS"][2:]         # the first may still be the previous unit
            if st["mode"] in (TX_TS1, TX_TS2):
                assert len(ts) > 50, f"phase {pi} lane {l}: {len(ts)} TSs"
                for t in ts:
                    assert t.kind == (1 if st["mode"] == TX_TS1 else 2)
                    assert t.link == (None if st["link_pad"] >> l & 1 else st["link"])
                    assert t.lane == (None if st["lane_pad"] >> l & 1 else st["lanes"][l])
                    assert t.rate_id == st["rate"]
            skp = [e[-1] for e in evs if e[0] == "SKP"]
            for a, b in zip(skp, skp[1:]):
                gap = b - a
                assert gap <= 1538 + 8 and (gap >= 1180 or gap <= 8), f"phase {pi} lane {l}: SKP spacing {gap}"
            if st["mode"] == TX_IDLE:
                data = [e[1] for e in evs if e[0] == "D" and e[-1] > start[3][l] + 300]  # after the unit in progress
                assert len(data) > 500 and not any(data), f"phase {pi} lane {l}: Idle data not 00h"
        if st["mode"] == TX_FLIT:
            # rebuild flits from the lanes: byte k of a flit comes from logical lane k mod w
            w = st["w"]
            phys = {st["logical"][p]: p for p in on}
            per_lane = {}
            for p in on:
                seg, cur_seg = [], []
                for e in lane_ev[p][start[0][p]:end[0][p]]:
                    if e[0] == "D":
                        cur_seg.append(e[1])
                    elif e[0] in ("TS", "SKP"):
                        seg.append(cur_seg)
                        cur_seg = []
                seg.append(cur_seg)
                per_lane[p] = seg
            sent = taken[start[1]:end[1]]

            def rebuild(skip_first: bool) -> list[bytes]:
                lanes = {p: [b for s in (v[1:] if skip_first else v) for b in s] for p, v in per_lane.items()}
                nfl = min(len(v) for v in lanes.values()) // (256 // w)
                out = []
                for i in range(nfl):
                    f = bytearray(256)
                    for k in range(256):
                        f[k] = lanes[phys[k % w]][i * (256 // w) + k // w]
                    out.append(bytes(f))
                return out

            # the phase may start in the middle of the previous unit (its bytes come before the first
            # Ordered Set of the phase) or right on a boundary: one of the two readings must match exactly
            ok = [r for r in (rebuild(False), rebuild(True)) if r and r == sent[:len(r)]]
            assert ok, f"phase {pi}: flits on the wire differ from the flits taken"
            assert len(ok[0]) >= 20, f"phase {pi}: only {len(ok[0])} flits"
            flits_checked += len(ok[0])
    dut._log.info("checked %d flits, TS fields and SKP spacing on %d lanes", flits_checked, NL)


# =============================================================================== p6_pipe_ctrl
@cocotb.test()
async def pipe_ctrl_random(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    n = 2
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    dut.phy_status_i.value = 1
    dut.rx_status_i.value = 0
    dut.want_p0_i.value = 0
    dut.det_req_i.value = 0
    dut.rst_n.value = 0
    stats = dict(power=0, detect=0)
    state = dict(pd=2, pend=False, det=False, det_mask=0, want=0, reqs=0, done=0, cyc=0, reset_low=0)

    async def phy():
        """PIPE PHY side: PhyStatus after reset, after each PowerDown change, after receiver detect."""
        released = False
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            state["cyc"] += 1
            if not int(dut.pipe_reset_n_o.value):
                state["reset_low"] += int(dut.rst_n.value)  # count only after the system reset is released
                continue
            if not released:
                released = True
                await ClockCycles(dut.clk, rng.randint(1, 20))
                await FallingEdge(dut.clk)
                dut.phy_status_i.value = 0
                continue
            pd = int(dut.power_down_o.value)
            if pd != state["pd"]:
                assert not state["pend"], "PowerDown changed while a change was pending"
                assert not int(dut.tx_detect_rx_o.value), "PowerDown changed during receiver detection"
                state["pend"], state["pd"] = True, pd
                await ClockCycles(dut.clk, rng.randint(1, 10))
                await FallingEdge(dut.clk)
                dut.phy_status_i.value = 1
                state["pend"] = False   # the change is complete at the PCLK edge that sees PhyStatus
                await FallingEdge(dut.clk)
                dut.phy_status_i.value = 0
                stats["power"] += 1
            elif int(dut.tx_detect_rx_o.value) and not state["det"]:
                assert pd == 2 and not state["pend"], "TxDetectRx outside P1"
                state["det"] = True
                await ClockCycles(dut.clk, rng.randint(1, 10))
                assert int(dut.tx_detect_rx_o.value), "TxDetectRx dropped before PhyStatus"
                mask = rng.randrange(1 << n)
                state["det_mask"] = mask
                await FallingEdge(dut.clk)
                dut.phy_status_i.value = 1
                dut.rx_status_i.value = sum(3 << (3 * l) for l in range(n) if mask >> l & 1)
                await FallingEdge(dut.clk)
                dut.phy_status_i.value = 0
                dut.rx_status_i.value = 0
                state["det"] = False
                stats["detect"] += 1

    async def mon():
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.det_done_o.value):
                assert int(dut.det_mask_o.value) == state["det_mask"], "detected lanes differ from RxStatus"
                state["done"] += 1
            if int(dut.pwr_ok_o.value):
                assert int(dut.power_down_o.value) == (0 if state["want"] else 2) and not state["pend"], \
                    "pwr_ok without the requested PowerDown in effect"

    cocotb.start_soon(phy())
    cocotb.start_soon(mon())
    await ClockCycles(dut.clk, 3)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    while not int(dut.ready_o.value):
        await RisingEdge(dut.clk)
    assert state["reset_low"] >= 16, f"Reset# low for {state['reset_low']} PCLKs"
    for _ in range(300):
        await FallingEdge(dut.clk)
        r = rng.random()
        if r < 0.3:
            state["want"] = rng.randrange(2)
            dut.want_p0_i.value = state["want"]
        elif r < 0.5:
            dut.det_req_i.value = 1
            state["reqs"] += 1
            await FallingEdge(dut.clk)
            dut.det_req_i.value = 0
        await ClockCycles(dut.clk, rng.randint(1, 30))
    # finish in P1 so pending detections complete
    await FallingEdge(dut.clk)
    state["want"] = 0
    dut.want_p0_i.value = 0
    await ClockCycles(dut.clk, 400)
    assert stats["power"] > 20 and stats["detect"] > 5, stats
    assert state["done"] == stats["detect"] and state["done"] >= 1
    dut._log.info("%d PowerDown changes, %d detections (%d requests)", stats["power"], stats["detect"],
                  state["reqs"])


# =============================================================================== p6_ltssm
ST = ["DQ", "DA", "PA", "PC", "LWS", "LWA", "LNW", "LNA", "COMPLETE", "IDLE", "L0"]
T = dict(QUIET=125, PA=12_500, PC=25_000, LWS=12_500, CFG=2_500)  # FAST_SIM timeouts (PCLKs)
TIMEOUT = dict(PA=T["PA"], PC=T["PC"], LWS=T["LWS"], LWA=T["CFG"], LNW=T["CFG"], LNA=T["CFG"],
               COMPLETE=T["CFG"], IDLE=T["CFG"])
LINK = 7


def ts_pack(ts2, link, lane, rate=0x2F, ctrl=0):
    """ts_t: {ts2, link_pad, link, lane_pad, lane, rate_id, ctrl}; None = PAD."""
    lp, ln = link is None, lane is None
    return (ts2 << 34) | (lp << 33) | ((0xF7 if lp else link) << 25) | (ln << 24) | ((0xF7 if ln else lane) << 16) | \
           (rate << 8) | ctrl


class Partner:
    """A Downstream Port partner seen through the LTSSM's inputs, answering what the DUT (an Upstream
    Port) shows in each state. stop: state name after which the partner goes silent."""

    def __init__(self, dut, stop=None, pad_in_lwa=False):
        self.dut, self.stop, self.pad_in_lwa = dut, stop, pad_in_lwa
        self.silent = False

    def ts_for(self, st: str, lane: int):
        if self.silent:
            return None
        if st == "PA":
            return ts_pack(0, None, None)
        if st == "PC":
            return ts_pack(1, None, None)
        if st == "LWS":
            return ts_pack(0, LINK, None)
        if st == "LWA":
            return ts_pack(0, None, None) if self.pad_in_lwa else ts_pack(0, LINK, lane)
        if st in ("LNW", "LNA", "COMPLETE"):
            return ts_pack(1, LINK, lane)
        return None


async def ltssm_env(dut, partner: Partner, det_masks: list[int], log: list):
    """Runs the environment: PIPE handshakes, TS sent/received every 4 PCLKs, IDLE Flits."""
    k = 0
    det = list(det_masks)
    pwr_delay = 0
    while True:
        await FallingEdge(dut.clk)
        k += 1
        st = ST[int(dut.state_o.value)]
        log.append(st)
        if partner.stop and st == partner.stop:
            partner.silent = True
        # PIPE: power changes take 3 PCLKs; detection answers after 2
        want = int(dut.want_p0_o.value)
        pwr_delay = pwr_delay + 1 if want != getattr(partner, "p0", 0) else 0
        if pwr_delay >= 3:
            partner.p0 = want
            pwr_delay = 0
        dut.pwr_ok_i.value = int(getattr(partner, "p0", 0) == want)
        dut.det_done_i.value = 0
        if int(dut.det_req_o.value):
            partner.det_at = k + 2
        if getattr(partner, "det_at", None) == k:
            dut.det_done_i.value = 1
            dut.det_mask_i.value = det.pop(0) if len(det) > 1 else det[0]
            partner.det_at = None
        mode = int(dut.tx_mode_o.value)
        dut.ts_sent_i.value = int(mode in (TX_TS1, TX_TS2) and k % 4 == 0)
        dut.flit_sent_i.value = int(mode == TX_FLIT and k % 4 == 0)
        dut.rx_idle_i.value = 0 if st not in ("DQ", "DA") or partner.p0_seen() else 0xF
        dut.ts_valid_i.value = 0
        dut.idle_flit_i.value = 0
        if k % 4 == 2 and not partner.silent:
            tss = [partner.ts_for(st, l) for l in range(NL)]
            if tss[0] is not None:
                dut.ts_i.value = sum(t << (35 * l) for l, t in enumerate(tss))
                dut.ts_valid_i.value = 0xF
            if st in ("IDLE", "L0"):
                dut.idle_flit_i.value = 1
        dut.deskew_ok_i.value = int(st == "COMPLETE")


def _p0_seen(self):
    return getattr(self, "p0", 0) == 1


Partner.p0_seen = _p0_seen


async def ltssm_reset(dut):
    for s in ("phy_ready_i", "pwr_ok_i", "det_done_i", "det_mask_i", "rx_idle_i", "ts_valid_i", "ts_i",
              "deskew_ok_i", "idle_flit_i", "bad_flit_i", "idle_word_i", "ts_sent_i", "flit_sent_i", "idle_sent_i"):
        getattr(dut, s).value = 0
    dut.rx_idle_i.value = 0xF
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    dut.phy_ready_i.value = 1


def visits(log: list[str]) -> list[tuple[str, int]]:
    """(state, cycle it was entered)"""
    out = []
    for i, s in enumerate(log):
        if not out or out[-1][0] != s:
            out.append((s, i))
    return out


@cocotb.test()
async def ltssm_scenarios(dut):
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    expected_tx = dict(PA=(TX_TS1, 0xF, 0xF), PC=(TX_TS2, 0xF, 0xF), LWS=(TX_TS1, 0xF, 0xF),
                       LWA=(TX_TS1, 0x0, 0xF), LNW=(TX_TS1, 0x0, 0x0), LNA=(TX_TS1, 0x0, 0x0),
                       COMPLETE=(TX_TS2, 0x0, 0x0), IDLE=(TX_FLIT, None, None), L0=(TX_FLIT, None, None))
    # ---- 1. full path to L0, with the transmitter settings of each state
    await ltssm_reset(dut)
    log: list[str] = []
    p = Partner(dut)
    env = cocotb.start_soon(ltssm_env(dut, p, [0xF], log))
    seen_tx = {}
    for _ in range(40_000):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ps")
        st = ST[int(dut.state_o.value)]
        if st in expected_tx and int(dut.tx_mode_o.value) != TX_EI and st not in seen_tx:
            seen_tx[st] = (int(dut.tx_mode_o.value), int(dut.tx_link_pad_o.value), int(dut.tx_lane_pad_o.value),
                           int(dut.tx_link_o.value), int(dut.tx_lane_o.value))
        if st == "L0":
            await ClockCycles(dut.clk, 2)  # let the environment log the state
            break
    path = [s for s, _ in visits(log)]
    assert path == ST, f"path to L0: {path}"
    for st, (mode, lpad, npad) in expected_tx.items():
        got = seen_tx[st]
        assert got[0] == mode, f"{st}: tx mode {got[0]}, expected {mode}"
        if lpad is not None:
            assert got[1] == lpad and got[2] == npad, f"{st}: Link/Lane PAD {got[1]:x}/{got[2]:x}"
        if st in ("LWA", "LNW", "LNA", "COMPLETE"):
            assert got[3] == LINK, f"{st}: Link number {got[3]}"
        if st in ("LNW", "LNA", "COMPLETE"):
            assert [(got[4] >> (8 * l)) & 0xFF for l in range(NL)] == [0, 1, 2, 3], f"{st}: Lane numbers"
    assert int(dut.link_up_o.value) and int(dut.flit_mode_o.value) and int(dut.wlog2_o.value) == 2
    assert int(dut.cfg_mask_o.value) == 0xF
    env.kill()
    # ---- 2. every timeout: the partner goes silent in that state; the LTSSM must leave it for
    #         Detect after exactly the timeout (entry cycle + T + 1)
    for name, t in TIMEOUT.items():
        await ltssm_reset(dut)
        log = []
        env = cocotb.start_soon(ltssm_env(dut, Partner(dut, stop=name), [0xF], log))
        for _ in range(t + 30_000):
            await RisingEdge(dut.clk)
            v = visits(log)
            if len(v) >= 2 and v[-2][0] == name:
                break
        v = visits(log)
        names = [s for s, _ in v]
        i = names.index(name)
        assert names[i + 1] == "DQ", f"{name}: left for {names[i + 1]}, expected Detect.Quiet"
        dur = v[i + 1][1] - v[i][1]
        assert dur == t + 1, f"{name}: timeout after {dur} PCLKs, expected {t + 1}"
        env.kill()
    # ---- 3. partial receiver detection (§4.2.7.1.2): same lanes twice -> Polling on those lanes;
    #         different lanes the second time -> Detect.Quiet
    for masks, expect_poll in (([0b0011, 0b0011], True), ([0b0011, 0b0110], False)):
        await ltssm_reset(dut)
        log = []
        env = cocotb.start_soon(ltssm_env(dut, Partner(dut, stop="PA"), masks + [0], log))
        for _ in range(T["QUIET"] * 2 + 2000):
            await RisingEdge(dut.clk)
            if "PA" in log or log.count("DA") and visits(log)[-1][0] == "DQ" and len(visits(log)) > 2:
                break
        await Timer(1, unit="ps")
        names = [s for s, _ in visits(log)]
        if expect_poll:
            assert names[:3] == ["DQ", "DA", "PA"], f"partial detection, same lanes twice: {names}"
            assert int(dut.tx_on_o.value) == 0b0011, f"active lanes {int(dut.tx_on_o.value):04b}"
        else:
            assert "PA" not in names and names.count("DQ") >= 2, names
        env.kill()
    # ---- 4. all lanes receive TS1 with PAD Link and Lane in Linkwidth.Accept -> Detect
    await ltssm_reset(dut)
    log = []
    env = cocotb.start_soon(ltssm_env(dut, Partner(dut, pad_in_lwa=True), [0xF], log))
    for _ in range(20_000):
        await RisingEdge(dut.clk)
        v = visits(log)
        if len(v) >= 2 and v[-2][0] == "LWA":
            break
    v = visits(log)
    names = [s for s, _ in v]
    i = names.index("LWA")
    assert names[i + 1] == "DQ" and v[i + 1][1] - v[i][1] < 100, f"all-PAD in Linkwidth.Accept: {names}"
    env.kill()


# =============================================================================== pytest
def test_tx():
    run_cocotb(filelist="dv/test/mac_blocks/tx.f", toplevel="p6_tx", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="tx_decode", expect_tests=1)


def test_pipe_ctrl():
    run_cocotb(filelist="dv/test/mac_blocks/pipe_ctrl.f", toplevel="p6_pipe_ctrl", parameters={"NL": 2},
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="pipe_ctrl_random", expect_tests=1)


def test_ltssm():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_scenarios", expect_tests=1)
