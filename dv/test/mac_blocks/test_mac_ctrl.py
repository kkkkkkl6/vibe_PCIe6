"""Block tests of the MAC transmit and control blocks:

  p6_tx         every output bit is decoded by the VIP lane receiver (comma lock, 8b/10b with
                disparity check, Ordered Set parser, descrambler; dv/vip/link/lane.py) and compared
                with what the transmitter was told to send: TS1/TS2 fields (§4.2.5.1), SKP Ordered
                Sets every 1180-1538 Symbol times (§4.2.8.4), Electrical Idle on unused lanes, every
                flit byte in the right lane order (§4.2.3), Idle data (§4.2.1.2); Electrical Idle entered
                only through an EIOS, from every mode, for 20 ns or more (§4.2.5.3, Table 8-7)
  p6_pipe_ctrl  PIPE handshakes against a PHY responder with random delays (PIPE §8.2, §8.3, §8.4.1, §8.7)
  p6_ltssm      scripted partner: the full path to L0 with the transmitter settings expected in each
                state, every timeout path with its exact length (§4.2.7, FAST_SIM timers), partial
                receiver detection (§4.2.7.1.2), all-PAD exit (§4.2.7.3.2). Recovery and Hot Reset
                (M8): entry from L0 on a received TS1, when directed and on inferred Electrical Idle;
                the transmitter settings, Hot Reset bit and IDLE Flit Handshake pulse of each state;
                every Recovery timeout and where it leads (§4.2.7.4); Recovery.Idle -> Configuration
                on Lane PAD; Hot Reset entered from the TS2 Hot Reset bit (Flit Mode) and from two
                TS1 with it (Non-Flit Mode), held by the partner's TS1, left 2 ms after (§4.2.7.11).
                Speed change (M8): 2.5 -> 32 -> 64 GT/s asked for by either side, the way back when the
                new rate or the present rate does not work, every timeout of it (§4.2.7.4.1-4.2.7.4.5);
                rates a Downstream Port may advertise before equalization (§4.2.4)
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
from cocotb.utils import get_sim_time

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
              "ctrl_i", "logical_i", "wlog2_i", "flit_i", "eq_i", "eq_sym_i"):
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
    dut.tx_idle_i.value = 1
    dut.want_rate_i.value = 0
    dut.pclk_change_ok_i.value = 0
    dut.pclk_cur_i.value = 0
    dut.bus_idle_i.value = 1
    dut.cfg_ok_i.value = 0
    dut.rst_n.value = 0
    stats = dict(power=0, detect=0, rate=0, rate_p0=0)
    PCLK_OF = {0: 0, 4: 3, 5: 4}             # PCLK Rate for Rate 2.5 / 32 / 64 GT/s (phy_arch.md §4)
    state = dict(pd=2, pend=False, det=False, det_mask=0, want=0, reqs=0, done=0, cyc=0, reset_low=0,
                 rate=0, want_rate=0, rpend=False, cur=0)

    txi = dict(last=1, bus=1)                # tx_idle_i, bus_idle_i seen by the last clock edge

    async def transmitters():
        """Electrical Idle comes and goes at random: P0 may be left only while it lasts."""
        while True:
            await FallingEdge(dut.clk)
            v = int(rng.random() < 0.1)
            b = int(rng.random() < 0.5)
            dut.tx_idle_i.value, dut.bus_idle_i.value = v, b
            await RisingEdge(dut.clk)
            txi["last"], txi["bus"] = v, b

    cocotb.start_soon(transmitters())

    async def clock_gen():
        """PCLK generator: follows pclk_sel_o after a random time."""
        while True:
            await FallingEdge(dut.clk)
            sel = int(dut.pclk_sel_o.value)
            if sel != state["cur"]:
                await ClockCycles(dut.clk, rng.randint(1, 8))
                await FallingEdge(dut.clk)
                state["cur"] = sel
                dut.pclk_cur_i.value = sel

    cocotb.start_soon(clock_gen())

    async def rate_change(rate, before):
        """The PHY's part of a Rate change (PIPE §8.4.1), with the rules for the MAC."""
        def held(ack):
            assert int(dut.rate_o.value) == rate and int(dut.pclk_rate_o.value) == PCLK_OF[rate], "Rate not held"
            assert int(dut.power_down_o.value) == state["pd"], "PowerDown changed during a Rate change"
            assert not int(dut.tx_detect_rx_o.value), "receiver detection during a Rate change"
            assert int(dut.rx_standby_o.value) == (state["pd"] == 0), "RxStandby must be 1 in P0"
            assert int(dut.pclk_change_ack_o.value) == ack, f"PclkChangeAck is not {ack}"
            assert not int(dut.rate_ok_o.value), "rate_ok during a Rate change"

        async def wait(k, ack):
            for _ in range(k):
                await FallingEdge(dut.clk)
                held(ack)
        assert txi["last"], "Rate changed while a transmitter was not in Electrical Idle"
        assert txi["bus"], "Rate changed while the message bus was in use"
        assert before["stby"] or state["pd"] != 0, "Rate changed before RxStandby"
        assert not state["pend"], "Rate changed while a PowerDown change was pending"
        old = state["cur"]
        for _ in range(rng.randint(1, 10)):
            await wait(1, 0)
            assert int(dut.pclk_sel_o.value) == old, "PCLK moved before PclkChangeOk"
        dut.pclk_change_ok_i.value = 1
        n = 0
        while not int(dut.pclk_change_ack_o.value):
            await FallingEdge(dut.clk)
            held(int(dut.pclk_change_ack_o.value))       # it may rise in any clock
            n += 1
            assert n < 50, "no PclkChangeAck"
        assert state["cur"] == PCLK_OF[rate], "PclkChangeAck before PCLK runs at the new rate"
        await wait(rng.randint(1, 10), 1)
        dut.phy_status_i.value = 1
        await wait(1, 1)
        dut.phy_status_i.value = 0
        await wait(rng.randint(0, 3), 1)
        dut.pclk_change_ok_i.value = 0
        # the registers of the new rate are written before RxStandby ends (PIPE Table 7-6)
        for _ in range(rng.randint(1, 12)):
            await wait(1, 0)
            assert int(dut.cfg_req_o.value), "the PHY registers are not asked for"
        dut.cfg_ok_i.value = 1
        state["rpend"] = False
        await FallingEdge(dut.clk)
        dut.cfg_ok_i.value = 0
        assert not int(dut.pclk_change_ack_o.value) and not int(dut.rx_standby_o.value), "PclkChangeAck / RxStandby held"
        assert not int(dut.cfg_req_o.value), "cfg_req_o held"
        stats["rate"] += 1
        stats["rate_p0"] += state["pd"] == 0

    async def phy():
        """PIPE PHY side: PhyStatus after reset, after each PowerDown change, after receiver detect."""
        released = False
        while True:
            before = dict(stby=int(dut.rx_standby_o.value) if released else 0)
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
            if int(dut.rate_o.value) != state["rate"]:
                assert pd == state["pd"], "Rate and PowerDown changed together"
                state["rate"], state["rpend"] = int(dut.rate_o.value), True
                await rate_change(state["rate"], before)
            elif pd != state["pd"]:
                assert pd == 0 or txi["last"], "P0 left while a transmitter was not in Electrical Idle"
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
            if int(dut.rate_ok_o.value):
                assert int(dut.rate_o.value) == state["want_rate"] and not state["rpend"], \
                    "rate_ok without the requested Rate in effect"
            if int(dut.pwr_ok_o.value):
                assert not state["rpend"], "pwr_ok during a Rate change"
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
        elif 0.5 <= r < 0.75:
            state["want_rate"] = rng.choice((0, 4, 5))
            dut.want_rate_i.value = state["want_rate"]
            if rng.random() < 0.3:         # the request is changed or taken back at once
                await ClockCycles(dut.clk, rng.randint(1, 3))
                await FallingEdge(dut.clk)
                state["want_rate"] = rng.choice((0, 4, 5))
                dut.want_rate_i.value = state["want_rate"]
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
    await ClockCycles(dut.clk, 600)
    assert int(dut.rate_ok_o.value) and int(dut.pwr_ok_o.value), "a change did not finish"
    assert stats["power"] > 20 and stats["detect"] > 5 and stats["rate_p0"] > 5 and stats["rate"] > stats["rate_p0"], stats
    assert state["done"] == stats["detect"] and state["done"] >= 1
    dut._log.info("%d PowerDown changes, %d detections (%d requests), %d Rate changes (%d in P0)", stats["power"],
                  stats["detect"], state["reqs"], stats["rate"], stats["rate_p0"])


# =============================================================================== p6_ltssm
ST = ["DQ", "DA", "PA", "PC", "LWS", "LWA", "LNW", "LNA", "COMPLETE", "IDLE", "L0", "RL", "RC", "RI", "HR", "SP",
      "EQ", "L1", "L2"]
T = dict(QUIET=125, PA=12_500, PC=25_000, LWS=12_500, CFG=2_500,  # FAST_SIM timeouts (PCLKs)
         RL=12_500, RC=25_000, EI=1_000, EQ8=1_250)
TIMEOUT = dict(PA=T["PA"], PC=T["PC"], LWS=T["LWS"], LWA=T["CFG"], LNW=T["CFG"], LNA=T["CFG"],
               COMPLETE=T["CFG"])
LINK = 7


TS_W = 73                           # bits of ts_t


def ts_pack(ts2, link, lane, rate=0x2F, ctrl=0, eq_ts=0, ts0=0, ec=0, preset=0, prec=0):
    """ts_t: {ts0, eq_ts, req[4], eq[32], ts2, link_pad, link, lane_pad, lane, rate_id, ctrl}; None = PAD.
    eq: {ec[2], rst_cnt, use_pre, preset[4], c[21], reject, precode, ext}."""
    lp, ln = link is None, lane is None
    eq = ec << 30 | preset << 24 | prec << 1
    return ts0 << 72 | eq_ts << 71 | eq << 35 | (ts2 << 34) | (lp << 33) | ((0xF7 if lp else link) << 25) | (ln << 24) | ((0xF7 if ln else lane) << 16) | \
           (rate << 8) | ctrl


class Partner:
    """A Downstream Port partner seen through the LTSSM's inputs, answering what the DUT (an Upstream
    Port) shows in each state. stop: state name after which the partner goes silent."""

    def __init__(self, dut, stop=None, pad_in_lwa=False, rate=0x2F):
        self.dut, self.stop, self.pad_in_lwa = dut, stop, pad_in_lwa
        self.silent = False
        self.rate = rate          # TS symbol 4: bit 0 = Flit Mode Supported
        # Recovery / Hot Reset behavior (M8)
        self.l0_ts1 = False       # send TS1 in L0 (the partner entered Recovery)
        self.rl = "ts1"           # Recovery.RcvrLock: "ts1", "silent", "lane0" (one lane only)
        self.rc = "ts2"           # Recovery.RcvrCfg: "ts2", "ts1" (no progress), "hr_early" (10 TS2, then TS1, all
        #                           with the Hot Reset bit: the partner is in Hot Reset already)
        self.rc_n = 0             # ... TS sent there on lane 0
        self.rc_hr = False        # Hot Reset bit in the TS2 of Recovery.RcvrCfg
        self.ri = "flits"         # Recovery.Idle: "flits", "silent", "hr_ts1", "pad"
        self.hr_send = True       # Hot Reset: send TS1 with the Hot Reset bit
        self.ei = False           # all lanes electrically idle
        # speed change
        self.tx_lag = 0           # PCLKs from TX_EI to Electrical Idle on the wire
        self.dsp = False          # the DUT is a Downstream Port: this partner is an Upstream Port
        self.req = False          # ask for a speed change (speed_change = 1) until Recovery.Speed
        self.sp = "idle"          # Recovery.Speed: "idle", "quiet" (nothing, no idle detected), "ts" (goes on)
        self.dead: set[int] = set()  # Rates at which nothing of the partner is received in Recovery.RcvrLock
        self.enh = 0              # Enhanced Link Behavior Control sent in Configuration (Table 4-25)
        self.eqts = None          # Recovery.RcvrCfg with speed_change: EQ TS2 on "all" lanes or on "one"
        self.rl_eq = None         # Recovery.RcvrLock above 2.5 GT/s: "ec" (TS1 with EC = 01b) or "ts0"
        self.no_idle = False      # Configuration.Idle: sends nothing
        self.fix = None           # fix(state, lane, ts) -> another TS or None
        self.dk_delay = 0         # Recovery.RcvrCfg: lane-to-lane deskew done only after this many PCLKs

    def rid(self):
        """TS symbol 4 in Recovery; speed_change follows the DUT's or is asked for by the partner."""
        return self.rate | (int(self.req or int(self.dut.rate_id_o.value) >> 7) << 7)

    def ts_for(self, st: str, lane: int):
        if self.silent:
            return None
        if self.dsp and st in ("LWS", "LWA"):
            return ts_pack(0, LINK, None, self.rate)
        if self.dsp and st in ("LNW", "LNA"):
            return ts_pack(0, LINK, lane, self.rate)
        if st == "SP":
            return ts_pack(1, LINK, lane, self.rid()) if self.sp == "ts" else None
        if st == "PA":
            return ts_pack(0, None, None, self.rate)
        if st == "PC":
            return ts_pack(1, None, None, self.rate)
        if st == "L0":
            return ts_pack(0, LINK, lane, self.rid()) if self.l0_ts1 else None
        if st == "RL":
            if self.rl == "silent" or (self.rl == "lane0" and lane != 0) or self.is_dead(st):
                return None
            if self.rl_eq and getattr(self, "from_sp", False):
                return ts_pack(0, LINK, lane, self.rate, ts0=int(self.rl_eq == "ts0"), ec=int(self.rl_eq == "ec"))
            return ts_pack(0, LINK, lane, self.rid())
        if st == "RC" and self.eqts and self.rid() >> 7:
            if self.eqts == "one" and lane != 0:
                return ts_pack(0, LINK, lane, self.rid())
            return ts_pack(1, LINK, lane, self.rid(), eq_ts=1, preset=lane + 2, prec=lane & 1)
        if st == "RC":
            if self.rc == "idle" or (self.rc == "lane0" and lane != 0):
                return None
            if self.rc == "hr_early":
                self.rc_n += lane == 0
                return ts_pack(int(self.rc_n <= 10), LINK, lane, self.rid(), ctrl=1)
            return ts_pack(int(self.rc != "ts1"), LINK, lane, self.rid(), ctrl=int(self.rc_hr))
        if st == "RI":
            if self.ri == "hr_ts1":
                return ts_pack(0, LINK, lane, ctrl=1)
            if self.ri == "pad":
                return ts_pack(0, LINK, None)
            return None
        if st == "HR":
            return ts_pack(0, LINK, lane, ctrl=1) if self.hr_send else None
        if st == "LWS":
            return ts_pack(0, LINK, None, self.rate)
        if st == "LWA":
            return ts_pack(0, None, None) if self.pad_in_lwa else ts_pack(0, LINK, lane)
        if st in ("LNW", "LNA", "COMPLETE"):
            return ts_pack(1, LINK, lane, self.rate, ctrl=self.enh << 6)
        return None

    def is_dead(self, st):
        return st == "RL" and int(self.dut.want_rate_o.value) in self.dead


async def ltssm_env(dut, partner: Partner, det_masks: list[int], log: list, hs: list | None = None):
    """Runs the environment: PIPE handshakes, TS sent/received every 4 PCLKs, IDLE Flits / Idle data.
    hs collects (cycle, state) of every idle_hs_o pulse."""
    k = 0
    det = list(det_masks)
    pwr_delay = 0
    while True:
        await FallingEdge(dut.clk)
        k += 1
        st = ST[int(dut.state_o.value)]
        log.append(st)
        # PIPE: a rate change takes 12 PCLKs
        rate = int(dut.want_rate_o.value)
        if rate != getattr(partner, "eff", 0):
            partner.rate_t = getattr(partner, "rate_t", 0) + 1
            if partner.rate_t == 12:
                partner.eff, partner.rate_t = rate, 0
        dut.rate_ok_i.value = int(rate == getattr(partner, "eff", 0))
        # the transmitters are idle some time after the mode says so (EIOS, pipeline; here up to 40 PCLKs)
        partner.tx_ei = getattr(partner, "tx_ei", 0) + 1 if int(dut.tx_mode_o.value) == TX_EI else 0
        dut.tx_idle_i.value = int(partner.tx_ei > partner.tx_lag)
        n_st = len(log) - log.v[-1][1]           # clocks in this state
        if st in ("SP", "L0"):
            partner.from_sp = st == "SP"
        if st == "SP":
            partner.req = False
        if n_st > 250 and (partner.is_dead(st) or (st == "RC" and partner.rc == "lane0")):
            dut.ts_valid_i.value = dut.ts_sent_i.value = 0   # nothing more happens: wait for the timeout
            await dut.state_o.value_change
            continue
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
        if hs is not None and int(dut.idle_hs_o.value):
            hs.append((len(log) - 1, st))
        mode = int(dut.tx_mode_o.value)
        dut.ts_sent_i.value = int(mode in (TX_TS1, TX_TS2) and k % 4 == 0)
        dut.flit_sent_i.value = int(mode == TX_FLIT and k % 4 == 0)
        dut.idle_sent_i.value = int(mode == TX_IDLE and k % 4 == 0)
        gone = (st == "SP" and partner.sp == "idle" and n_st > 20) or (st == "RC" and partner.rc == "idle")
        dut.rx_idle_i.value = 0xF if partner.ei or gone else (0 if st not in ("DQ", "DA") or partner.p0_seen() else 0xF)
        dut.ts_valid_i.value = 0
        dut.idle_flit_i.value = 0
        dut.idle_word_i.value = 0
        if k % 4 == 2 and not partner.silent and not partner.ei:
            tss = [partner.ts_for(st, l) for l in range(NL)]
            if partner.fix is not None:
                tss = [partner.fix(st, l, t) for l, t in enumerate(tss)]
            mask = sum(1 << l for l, t in enumerate(tss) if t is not None)
            if mask:
                dut.ts_i.value = sum((t or 0) << (TS_W * l) for l, t in enumerate(tss))
                dut.ts_valid_i.value = mask
            elif (st in ("IDLE", "L0") and not partner.no_idle) or (st == "RI" and partner.ri == "flits"):
                flit = partner.rate & 1
                dut.idle_flit_i.value = flit
                dut.idle_word_i.value = 1 - flit
        if st == "RC" and (len(log) < 2 or log[-2] != "RC"):
            partner.rc_at = len(log)
        dk_rc = st == "RC" and len(log) - getattr(partner, "rc_at", 0) >= partner.dk_delay
        # deskew before the end of Recovery.RcvrCfg is a rule of 8b/10b only (§4.2.7.4.4): never done here above 2.5 GT/s
        dut.deskew_ok_i.value = int(st == "COMPLETE" or (dk_rc and rate == 0))


def _p0_seen(self):
    return getattr(self, "p0", 0) == 1


Partner.p0_seen = _p0_seen


async def ltssm_reset(dut):
    for s in ("phy_ready_i", "pwr_ok_i", "det_done_i", "det_mask_i", "rx_idle_i", "ts_valid_i", "ts_i",
              "deskew_ok_i", "idle_flit_i", "bad_flit_i", "idle_word_i", "ts_sent_i", "flit_sent_i", "idle_sent_i",
              "retrain_i", "hot_reset_req_i", "rx_eios_i", "speed_req_i", "eq_done_i", "eq_fail_i",
              "eq_mismatch_i", "frame_err_i", "ei_raw_i", "low_i", "wake_i", "ext_synch_i",
              "eios_ign_i"):
        getattr(dut, s).value = 0
    dut.rx_idle_i.value = 0xF
    dut.rate_ok_i.value = 1
    dut.rx_act_i.value = 0xF
    dut.tx_idle_i.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    dut.phy_ready_i.value = 1


class Log(list):
    """The state in every clock; v keeps the visits up to date, so that long logs are not read again and again."""

    def __init__(self):
        super().__init__()
        self.v: list[tuple[str, int]] = []

    def append(self, s: str) -> None:
        if not self.v or self.v[-1][0] != s:
            self.v.append((s, len(self)))
        super().append(s)


def visits(log: list[str]) -> list[tuple[str, int]]:
    """(state, cycle it was entered)"""
    if isinstance(log, Log):
        return list(log.v)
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
    log = Log()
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
    assert path == ST[:ST.index("L0") + 1], f"path to L0: {path}"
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
        log = Log()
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
        log = Log()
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
    log = Log()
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


async def _until(dut, log, cond, limit, what):
    for _ in range(limit):
        await RisingEdge(dut.clk)
        if cond():
            await Timer(1, unit="ps")
            return
    raise AssertionError(f"{what}: not reached in {limit} PCLKs; path {[s for s, _ in visits(log)][-12:]}")


async def _to_l0(dut, partner, log, hs=None):
    await ltssm_reset(dut)
    env = cocotb.start_soon(ltssm_env(dut, partner, [0xF], log, hs))
    await _until(dut, log, lambda: log and log[-1] == "L0", 40_000, "L0")
    return env


def _tx(dut):
    return (int(dut.tx_mode_o.value), int(dut.tx_link_pad_o.value), int(dut.tx_lane_pad_o.value),
            int(dut.tx_link_o.value), int(dut.tx_lane_o.value), int(dut.ctrl_o.value), int(dut.tx_on_o.value))


async def _path(dut, partner, det, done, limit=60_000) -> list[tuple[str, int]]:
    """The states from reset until done(visits); the visits."""
    await ltssm_reset(dut)
    log = Log()
    env = cocotb.start_soon(ltssm_env(dut, partner, det, log))
    await _until(dut, log, lambda: done(log.v), limit, "the end of the case")
    env.kill()
    return list(log.v)


@cocotb.test()
async def ltssm_retimer(dut):
    """Configuration.Complete at 2.5 GT/s (§4.2.7.3.5): Retimer Present and Two Retimers Present (TS2 symbol 5 bits 4 and 5) of
    any configured Lane go to Link Status 2; the eight TS2 must be identical in them; every training sets them again."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for bits in ((0, 0, 0, 0), (0, 0, 1, 0), (3, 3, 3, 3), (0, 0, 0, 0), (0, 3, 1, 0), (1, 1, 1, 1)):
        for change in (False, True):
            await ltssm_reset(dut)
            assert int(dut.retimer_o.value) == 0
            log, p, n = Log(), Partner(dut), [0]

            def fix(s, l, t):
                if s != "COMPLETE":
                    return t
                n[0] += l == 0
                # change: on Lane 1 another value in every seventh TS2, 10 times: never eight in a row until then
                b = bits[l] ^ (2 * (change and l == 1 and n[0] % 7 == 0 and n[0] <= 70))
                return ts_pack(1, LINK, l, p.rate, ctrl=b << 4)

            p.fix = fix
            env = cocotb.start_soon(ltssm_env(dut, p, [0xF], log))
            for _ in range(40_000):
                await RisingEdge(dut.clk)
                if log and log[-1] == "L0":
                    break
            assert log[-1] == "L0", log[-1]
            want = bits[0] | bits[1] | bits[2] | bits[3]
            assert int(dut.retimer_o.value) == want, (bits, change, int(dut.retimer_o.value))
            assert n[0] >= (78 if change else 8) and (change or n[0] < 40), (n, change)
            env.kill()


@cocotb.test()
async def ltssm_rare(dut):
    """Ways out of the training states that a normal partner never causes (Upstream Port)."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    up = ["DQ", "DA", "PA", "PC", "LWS", "LWA", "LNW", "LNA", "COMPLETE", "IDLE"]
    # ---- 1. no Idle data, twice: Recovery after the first time-out, once (idle_to_rlock_transitioned); there the TS on
    #         one Lane only lead to Configuration after 24 ms; Detect after the second time-out (§4.2.7.3.6, §4.2.7.4.1)
    p = Partner(dut)
    p.no_idle, p.rl = True, "lane0"
    v = await _path(dut, p, [0xF], lambda v: len(v) > 10 and v[-1][0] == "DQ")
    assert [s for s, _ in v] == up + ["RL"] + up[4:] + ["DQ"], v
    assert v[10][1] - v[9][1] == v[-1][1] - v[-2][1] == T["CFG"] + 1, v
    # ---- 2. no receiver on any Lane, then on all (§4.2.7.1.2)
    v = await _path(dut, Partner(dut, stop="PA"), [0, 0xF], lambda v: v[-1][0] == "PA")
    assert [s for s, _ in v] == ["DQ", "DA", "DQ", "DA", "PA"], v
    # ---- 3. two TS1 with PAD Link and Lane numbers on all Lanes in the Lanenum states: Detect
    for st in ("LNW", "LNA"):
        p = Partner(dut)
        p.fix = lambda s, l, t, st=st: ts_pack(0, None, None) if s == st else t
        v = await _path(dut, p, [0xF], lambda v: len(v) > 5 and v[-1][0] == "DQ")
        assert v[-2][0] == st and v[-1][1] - v[-2][1] < 100, v
    # ---- 4. Lane numbers that are not ours on two Lanes, in Lanenum.Accept: an Upstream Port cannot use them: Detect
    p = Partner(dut)
    p.fix = lambda s, l, t: ts_pack(1, LINK, l ^ 1, p.rate) if s in ("LNA", "COMPLETE") and l > 1 else t
    v = await _path(dut, p, [0xF], lambda v: len(v) > 5 and v[-1][0] == "DQ")
    assert v[-2][0] == "LNA", v
    # ---- 5. eight TS1 on one Lane only, but every Lane left Electrical Idle: Polling.Configuration after 24 ms, and a
    #         Link of the Lanes that answer (§4.2.7.2.1)
    p = Partner(dut)
    p.fix = lambda s, l, t: t if l == 0 else None
    v = await _path(dut, p, [0xF], lambda v: v[-1][0] == "L0")
    assert [s for s, _ in v] == up + ["L0"] and v[3][1] - v[2][1] == TIMEOUT["PA"] + 1, v
    assert int(dut.wlog2_o.value) == 0 and int(dut.cfg_mask_o.value) == 1, "not a x1 Link"


@cocotb.test()
async def ltssm_dsp_narrow(dut):
    """Downstream Port: Lanes 2 and 3 do not answer with their Lane numbers in Lanenum.Accept. The Port offers a narrower
    Link in Lanenum.Wait again and trains to x2 (§4.2.7.3.3.1)."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    p = Partner(dut)
    p.dsp = True
    p.fix = lambda s, l, t: ts_pack(0, LINK, None, p.rate) if s in ("LNW", "LNA") and l > 1 else \
        None if s in ("COMPLETE",) and l > 1 else t
    v = await _path(dut, p, [0xF], lambda v: v[-1][0] in ("L0", "DQ") and len(v) > 4)
    names = [s for s, _ in v]
    assert names[-1] == "L0" and names[4:].count("LNW") >= 2 and ("LNA", "LNW") in zip(names, names[1:]), " ".join(names)
    assert int(dut.wlog2_o.value) == 1 and int(dut.cfg_mask_o.value) == 0b0011, "not a x2 Link"


@cocotb.test()
async def ltssm_recovery(dut):
    """Recovery and Hot Reset (§4.2.7.4, §4.2.7.5, §4.2.7.11), FAST_SIM timers."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    lanes = [0, 1, 2, 3]

    def check_ts_tx(st, mode, ctrl):
        m, lp, npad, link, lane, c, on = _tx(dut)
        assert m == mode, f"{st}: tx mode {m}, expected {mode}"
        assert lp == 0 and npad == 0 and link == LINK, f"{st}: Link PAD {lp:x} Lane PAD {npad:x} Link {link}"
        assert [(lane >> (8 * l)) & 0xFF for l in range(NL)] == lanes, f"{st}: Lane numbers"
        assert c == ctrl, f"{st}: Training Control {c:#x}, expected {ctrl:#x}"
        assert on == 0xF, f"{st}: lanes on {on:x}"

    # ---- 1. partner enters Recovery: TS1 arrives in L0 -> RcvrLock -> RcvrCfg -> Idle -> L0,
    #         with the settings of each state; one IDLE Flit Handshake pulse per Idle substate
    log, hs = Log(), []
    p = Partner(dut)
    env = await _to_l0(dut, p, log, hs)
    assert [s for _, s in hs] == ["COMPLETE"], f"idle_hs pulses before L0: {hs}"
    n0 = len(log)
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "RL", 200, "Recovery.RcvrLock after a TS1 in L0")
    p.l0_ts1 = False
    check_ts_tx("RL", TX_TS1, 0)
    assert int(dut.link_up_o.value) == 1 and int(dut.hot_reset_o.value) == 0
    await _until(dut, log, lambda: log[-1] == "RC", 2_000, "Recovery.RcvrCfg")
    check_ts_tx("RC", TX_TS2, 0)
    await _until(dut, log, lambda: log[-1] == "RI", 2_000, "Recovery.Idle")
    assert int(dut.tx_mode_o.value) == TX_FLIT and int(dut.link_up_o.value) == 1
    await _until(dut, log, lambda: log[-1] == "L0", 2_000, "L0 after Recovery")
    path = [s for s, _ in visits(log[n0:])]
    assert path == ["L0", "RL", "RC", "RI", "L0"], f"Recovery path {path}"
    # §4.2.7.4.4 (8b/10b): lane-to-lane deskew done before Recovery.RcvrCfg is left; here it takes 600 PCLKs
    p.dk_delay = 600
    n0 = len(log)
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "RL", 200, "Recovery.RcvrLock (slow deskew)")
    p.l0_ts1 = False
    await _until(dut, log, lambda: log[-1] == "L0", 4_000, "L0 after Recovery with a slow deskew")
    v = visits(log[n0:])
    rc = [i for i, (st, _) in enumerate(v) if st == "RC"][0]
    assert v[rc + 1][1] - v[rc][1] >= 600, f"Recovery.RcvrCfg left before deskew was done: {v}"
    p.dk_delay = 0
    assert [s for _, s in hs] == ["COMPLETE", "RC"], f"idle_hs pulses: {hs}"
    # ---- 2. directed: retrain_i in L0 -> Recovery (and back to L0)
    n0 = len(log)
    dut.retrain_i.value = 1
    await RisingEdge(dut.clk)
    dut.retrain_i.value = 0
    await _until(dut, log, lambda: log[-1] == "L0" and "RL" in log[n0:], 4_000, "L0 after a directed Recovery")
    # Extended Synch: at least 1024 TS1 in Recovery.RcvrLock (§4.2.7.4.1); one TS every 4 PCLKs here
    dut.ext_synch_i.value = 1
    n0 = len(log)
    dut.retrain_i.value = 1
    await RisingEdge(dut.clk)
    dut.retrain_i.value = 0
    await _until(dut, log, lambda: log[-1] == "L0" and "RL" in log[n0:], 9_000, "L0 with Extended Synch")
    dut.ext_synch_i.value = 0
    v = visits(log[n0:])
    rl = [i for i, (st, _) in enumerate(v) if st == "RL"][0]
    # the count is of TS that started: the 1024th starts 1023 x 4 PCLKs after the first one
    assert 4092 <= v[rl + 1][1] - v[rl][1] <= 4110, f"Extended Synch: {v}"
    # ---- 3. Electrical Idle inferred on all configured lanes for 128 us (FAST_SIM: T_EI) -> Recovery
    n0 = len(log)
    p.ei = True
    await _until(dut, log, lambda: log[-1] == "RL", T["EI"] + 50, "Recovery on inferred Electrical Idle")
    v = visits(log[n0:])
    assert v[0][0] == "L0" and v[1][0] == "RL" and T["EI"] <= v[1][1] <= T["EI"] + 4, f"inferred EI after {v}"
    p.ei = False
    await _until(dut, log, lambda: log[-1] == "L0", 4_000, "L0 after inferred Electrical Idle")
    env.kill()

    # ---- 4. Recovery.RcvrLock timeouts (24 ms): partner silent -> Detect; partner sends TS1 with our
    #         numbers on one lane only (never eight on all lanes) -> Configuration.Linkwidth.Start
    for mode, nxt in (("silent", "DQ"), ("lane0", "LWS")):
        log = Log()
        p = Partner(dut)
        env = await _to_l0(dut, p, log)
        p.rl = mode
        dut.retrain_i.value = 1
        await RisingEdge(dut.clk)
        dut.retrain_i.value = 0
        await _until(dut, log, lambda: len(visits(log)) >= 2 and visits(log)[-2][0] == "RL", T["RL"] + 100,
                     f"Recovery.RcvrLock timeout ({mode})")
        v = visits(log)
        assert v[-1][0] == nxt and v[-1][1] - v[-2][1] == T["RL"] + 1, f"RcvrLock ({mode}) -> {v[-1]}, {v[-2]}"
        if nxt == "LWS":
            assert int(dut.link_up_o.value) == 1, "LinkUp must stay 1 on Recovery -> Configuration"
            assert int(dut.tx_on_o.value) == 0xF
            # the partner goes on with Configuration: the Link comes back to L0 with LinkUp held
            p.rl = "ts1"
            await _until(dut, log, lambda: log[-1] == "L0", 20_000, "L0 after Recovery -> Configuration")
            path = [s for s, _ in visits(log)]
            assert path[-7:] == ["LWS", "LWA", "LNW", "LNA", "COMPLETE", "IDLE", "L0"], path
        env.kill()

    # ---- 5. Recovery.RcvrCfg timeout (48 ms at 2.5 GT/s): partner keeps sending TS1 -> Detect
    log = Log()
    p = Partner(dut)
    env = await _to_l0(dut, p, log)
    p.rc = "ts1"
    p.l0_ts1 = True
    await _until(dut, log, lambda: len(visits(log)) >= 2 and visits(log)[-2][0] == "RC", T["RC"] + 20_000,
                 "Recovery.RcvrCfg timeout")
    v = visits(log)
    assert v[-1][0] == "DQ" and v[-1][1] - v[-2][1] == T["RC"] + 1, f"RcvrCfg timeout: {v[-3:]}"
    env.kill()

    # ---- 6. Idle substates time out (2 ms): first to Recovery.RcvrLock (idle_to_rlock_transitioned
    #         becomes FFh at 2.5 GT/s), the second time to Detect (§4.2.7.3.6, §4.2.7.4.5)
    log = Log()
    p = Partner(dut)
    p.ri = "silent"
    env = await _to_l0(dut, p, log)
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "RI", 4_000, "Recovery.Idle")
    p.l0_ts1 = False
    await _until(dut, log, lambda: log[-1] == "DQ", 3 * T["CFG"] + 4_000, "Detect after two Idle timeouts")
    v = visits(log)
    names = [s for s, _ in v]
    i = names.index("RI")
    assert names[i:i + 5] == ["RI", "RL", "RC", "RI", "DQ"], names[i:]
    assert v[i + 1][1] - v[i][1] == T["CFG"] + 1 and v[i + 4][1] - v[i + 3][1] == T["CFG"] + 1
    env.kill()
    # Configuration.Idle: the partner never sends IDLE Flits -> Recovery.RcvrLock after 2 ms
    log = Log()
    p = Partner(dut, stop="IDLE")
    await ltssm_reset(dut)
    env = cocotb.start_soon(ltssm_env(dut, p, [0xF], log))
    await _until(dut, log, lambda: len(visits(log)) >= 2 and visits(log)[-2][0] == "IDLE", 40_000,
                 "Configuration.Idle timeout")
    v = visits(log)
    assert v[-1][0] == "RL" and v[-1][1] - v[-2][1] == T["CFG"] + 1, f"Configuration.Idle timeout -> {v[-2:]}"
    env.kill()

    # ---- 7. Recovery.Idle -> Configuration: two TS1 with Lane number PAD
    log = Log()
    p = Partner(dut)
    p.ri = "pad"
    env = await _to_l0(dut, p, log)
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "LWS", 4_000, "Configuration from Recovery.Idle")
    assert [s for s, _ in visits(log)][-3:] == ["RC", "RI", "LWS"]
    assert int(dut.link_up_o.value) == 1
    env.kill()

    # ---- 8. Hot Reset, Flit Mode: Hot Reset bit in the TS2 of Recovery.RcvrCfg -> Recovery.Idle ->
    #         Hot Reset at once (no L0), LinkUp = 0, TS1 with the Hot Reset bit; the partner's TS1 hold
    #         it; 2 ms after they stop -> Detect
    log = Log()
    p = Partner(dut)
    p.rc_hr = True
    env = await _to_l0(dut, p, log)
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "HR", 4_000, "Hot Reset (Flit Mode)")
    assert [s for s, _ in visits(log)][-4:] == ["RL", "RC", "RI", "HR"]
    assert sum(1 for s in log if s == "RI") <= 2, "Recovery.Idle must go to Hot Reset at once"
    check_ts_tx("HR", TX_TS1, 1)
    assert int(dut.link_up_o.value) == 0 and int(dut.hot_reset_o.value) == 1
    await ClockCycles(dut.clk, 3 * T["CFG"])          # held by the partner's TS1 for 3 x 2 ms
    assert log[-1] == "HR", "Hot Reset must be held while TS1 with the Hot Reset bit arrive"
    n_stop = len(log)
    p.hr_send = False
    await _until(dut, log, lambda: log[-1] == "DQ", T["CFG"] + 100, "Detect after Hot Reset")
    dur = len(log) - 1 - n_stop
    assert T["CFG"] - 8 <= dur <= T["CFG"] + 4, f"Hot Reset left {dur} PCLKs after the last TS1"
    env.kill()

    # ---- 9. Hot Reset, Non-Flit Mode: two TS1 with the Hot Reset bit in Recovery.Idle
    log = Log()
    p = Partner(dut, rate=0x2E)        # no Flit Mode Supported
    p.ri = "hr_ts1"
    env = await _to_l0(dut, p, log)
    assert int(dut.flit_mode_o.value) == 0
    p.l0_ts1 = True
    await _until(dut, log, lambda: log[-1] == "HR", 4_000, "Hot Reset (Non-Flit Mode)")
    assert [s for s, _ in visits(log)][-2:] == ["RI", "HR"]
    check_ts_tx("HR", TX_TS1, 1)
    p.hr_send = False
    await _until(dut, log, lambda: log[-1] == "DQ", T["CFG"] + 200, "Detect after Hot Reset (Non-Flit)")
    env.kill()


class SpeedMon:
    """State and rate changes with their times (ns); TS2 and flits sent in each state visit."""

    def __init__(self, dut):
        self.dut = dut
        self.seq: list[dict] = []
        self.tasks = [cocotb.start_soon(f()) for f in (self.states, self.rates, self.sent)]
        self.moves: list[tuple] = []

    async def states(self):
        while True:
            await self.dut.state_o.value_change
            self.seq.append(dict(st=ST[int(self.dut.state_o.value)], t=get_sim_time("ns"), ts=0, sc=0, flits=0,
                                 rate=int(self.dut.want_rate_o.value), idle_t=None))

    async def rates(self):
        while True:
            await self.dut.want_rate_o.value_change
            assert int(self.dut.tx_idle_i.value) or self.dut.state_o.value.to_unsigned() == 0, \
                "rate changed while a transmitter was not in Electrical Idle"
            self.moves.append((get_sim_time("ns"), int(self.dut.want_rate_o.value), int(self.dut.state_o.value)))

    async def sent(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            if not self.seq:
                continue
            v = self.seq[-1]
            if v["st"] in ("RL", "RC") and int(d.ts_sent_i.value):
                v["ts"] += 1
                v["sc"] += int(d.rate_id_o.value) >> 7
            elif v["st"] == "RI" and int(d.flit_sent_i.value):
                v["flits"] += 1
            elif v["st"] == "SP":
                assert int(d.tx_mode_o.value) == TX_EI, "Recovery.Speed must be silent"
                if v["idle_t"] is None and int(d.rx_idle_i.value):
                    v["idle_t"] = get_sim_time("ns")

    def path(self, n0):
        return [v["st"] for v in self.seq[n0:]]

    def dur(self, i):
        return (self.seq[i + 1]["t"] - self.seq[i]["t"]) / 2       # PCLKs

    def stop(self):
        for t in self.tasks:
            t.cancel()


DIV = {0: 1, 4: 8, 5: 16}           # PCLKs in 16 ns at each Rate


async def _speed_start(dut, p):
    log = Log()
    mon = SpeedMon(dut)
    env = await _to_l0(dut, p, log)
    return log, mon, env


async def _change(dut, log, mon, start, end="L0", limit=60_000, min_len=2):
    """start() begins it; wait for the state `end`; returns the visits of this pass."""
    n0 = len(mon.seq)
    start()
    await _until(dut, log, lambda: len(mon.seq) >= n0 + min_len and mon.seq[-1]["st"] == end, limit, f"{end}")
    await Timer(1, unit="ps")
    return n0


@cocotb.test()
async def ltssm_speed(dut):
    """Speed change of an Upstream Port (§4.2.7.4), FAST_SIM timers."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    ok_path = ["RL", "RC", "SP", "RL", "RC", "RI", "L0"]

    def check_change(mon, n0, old, new):
        assert mon.path(n0) == ok_path, mon.path(n0)
        rl, rc, sp, rl2, rc2, ri, _ = range(n0, n0 + 7)
        need = 32 if old == 0 else 128
        assert need <= mon.seq[rc]["sc"] <= need + 20, f"{mon.seq[rc]['sc']} TS2 with speed_change = 1, need {need}"
        assert mon.seq[rl2]["sc"] == 0 and mon.seq[rc2]["sc"] == 0, "speed_change must be 0 after Recovery.Speed"
        t, rate, st = mon.moves[-1]
        assert rate == new and ST[st] == "SP", f"rate {rate} in {ST[st]}"
        assert t >= mon.seq[sp]["idle_t"], "rate changed before the receive lanes were idle"
        idle = (mon.seq[rl2]["t"] - t) / 2 - 12              # PCLKs at the new rate
        assert idle * 16 / DIV[new] >= 800, f"idle for {idle * 16 / DIV[new]} ns, need 800"
        assert idle * 16 / DIV[new] <= 1500, f"idle for {idle * 16 / DIV[new]} ns"
        assert mon.seq[ri]["flits"] >= (8 if new == 5 else 4), f"{mon.seq[ri]['flits']} IDLE Flits sent"

    # ---- 1. the partner asks for 32 GT/s, then for 64 GT/s. The transmitters go idle after the receivers
    clr: list[tuple[str, bool]] = []

    async def watch_clr():
        while True:
            await FallingEdge(dut.clk)
            await Timer(500, unit="ps")
            if int(dut.ts_cnt_clr_o.value):
                clr.append((ST[int(dut.state_o.value)], int(dut.ts_valid_i.value) != 0))
    watch = cocotb.start_soon(watch_clr())
    p = Partner(dut, rate=0x3F)
    p.tx_lag = 40
    log, mon, env = await _speed_start(dut, p)

    def ask():
        p.req = p.l0_ts1 = True

    async def drop():
        await _until(dut, log, lambda: log[-1] == "RL", 200, "RL")
        p.l0_ts1 = False
    for old, new, rid in ((0, 4, 0x3F), (4, 5, 0x2F)):
        p.rate = rid
        cocotb.start_soon(drop())
        n0 = await _change(dut, log, mon, ask)
        check_change(mon, n0, old, new)
        assert int(dut.want_rate_o.value) == new and int(dut.link_up_o.value) == 1
    # the count of 32 TS restarts with the first TS2 received in each of these states, once (§4.2.5.3)
    assert clr == [("COMPLETE", True)] + [("RC", True)] * 4, clr
    watch.cancel()
    # a Framing Error in L0 starts Recovery at once (§4.2.3.2)
    dut.frame_err_i.value = 1
    n0 = len(mon.seq)
    await ClockCycles(dut.clk, 1)
    dut.frame_err_i.value = 0
    await ClockCycles(dut.clk, 2)
    assert log[-1] == "RL", f"{log[-1]} after a Framing Error"
    await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0", 20_000, "L0")
    assert mon.path(n0) == ["RL", "RC", "RI", "L0"] and int(dut.want_rate_o.value) == 5, mon.path(n0)
    # ---- 2. the present rate fails: 64 -> 32 -> 2.5 GT/s, each after 24 ms (§4.2.7.4.1); idle 6 us or more.
    #         The second time the receive lanes show nothing: idle is inferred after 2000 / 16000 UI
    p.dead = {4, 5}
    p.sp = "quiet"

    def retrain():
        dut.retrain_i.value = 1
    n0 = await _change(dut, log, mon, retrain, end="RL", limit=20_000, min_len=1)
    dut.retrain_i.value = 0
    await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0", 700_000, "L0 at 2.5 GT/s")
    assert mon.path(n0) == ["RL", "SP", "RL", "SP", "RL", "RC", "RI", "L0"], mon.path(n0)
    assert [m[1] for m in mon.moves[-2:]] == [4, 0]
    for i, r, new, ui_ns in ((n0, 5, 4, 500), (n0 + 2, 4, 0, 500)):
        assert abs(mon.dur(i) - T["RL"] * DIV[r]) <= DIV[r] + 1, f"RcvrLock timeout after {mon.dur(i)} PCLKs"
        move = [m for m in mon.moves if m[0] > mon.seq[i + 1]["t"]][0]
        inferred = (move[0] - mon.seq[i + 1]["t"]) / 2 * 16 / DIV[r]
        assert ui_ns <= inferred <= ui_ns + 40, f"Electrical Idle inferred after {inferred} ns, need {ui_ns}"
        idle = ((mon.seq[i + 2]["t"] - move[0]) / 2 - 12) * 16 / DIV[new]
        assert 6000 <= idle <= 7000, f"idle for {idle} ns, need 6000"
    env.kill()
    mon.stop()

    # ---- 3. directed (speed_req_i): straight to the highest common rate; there the partner is not
    #         received: back to the rate at which Recovery was entered; the Link stays up
    for mode in ("dead", "idle"):
        p = Partner(dut)
        log, mon, env = await _speed_start(dut, p)
        if mode == "dead":
            p.dead = {5}

        def req():
            dut.speed_req_i.value = 1
        n0 = await _change(dut, log, mon, req, end="SP", min_len=3)
        dut.speed_req_i.value = 0
        assert mon.path(n0) == ["RL", "RC", "SP"]
        if mode == "idle":
            p.rc = "idle"                    # §4.2.7.4.4: idle and no TS2 received in Recovery.RcvrCfg
            await _until(dut, log, lambda: mon.path(n0)[-1] == "SP" and len(mon.path(n0)) > 3, 8_000, "SP again")
            p.rc = "ts2"
        await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0", 300_000, "L0 after the way back")
        exp = ["RL", "RC", "SP", "RL"] + (["RC"] if mode == "idle" else []) + ["SP", "RL", "RC", "RI", "L0"]
        assert mon.path(n0) == exp, (mode, mon.path(n0))
        assert [m[1] for m in mon.moves] == [5, 0] and int(dut.link_up_o.value) == 1
        env.kill()
        mon.stop()

    # ---- 4. no common rate above 2.5 GT/s that this controller can run: speed_req_i does nothing
    for rid in (0x03, 0x07, 0x0F, 0x1F):
        p = Partner(dut, rate=rid)
        log, mon, env = await _speed_start(dut, p)
        dut.speed_req_i.value = 1
        await ClockCycles(dut.clk, 300)
        assert log[-1] == "L0" and mon.seq[-1]["st"] == "L0" and not mon.moves, f"rates {rid:#x}: {mon.path(-3)}"
        dut.speed_req_i.value = 0
        env.kill()
        mon.stop()

    # ---- 5. Recovery.Speed: the partner never goes idle -> Detect after 48 ms, at 2.5 GT/s
    p = Partner(dut)
    p.sp = "ts"
    log, mon, env = await _speed_start(dut, p)
    dut.speed_req_i.value = 1
    await _until(dut, log, lambda: mon.seq[-1]["st"] == "DQ", 40_000, "Detect")
    dut.speed_req_i.value = 0
    assert mon.path(-4) == ["RL", "RC", "SP", "DQ"] and mon.dur(len(mon.seq) - 2) == T["RC"] + 1
    assert int(dut.want_rate_o.value) == 0 and int(dut.link_up_o.value) == 0 and not mon.moves
    env.kill()
    mon.stop()

    # ---- 6. Recovery.RcvrCfg timeout at 32 GT/s: Recovery.Idle, which may not go to L0 then (IDLE Flits
    #         arrive), but to Recovery.RcvrLock after 2 ms (§4.2.7.4.4, §4.2.7.4.5)
    p = Partner(dut, rate=0x3F)
    log, mon, env = await _speed_start(dut, p)
    await _change(dut, log, mon, lambda: setattr(dut.speed_req_i, "value", 1))
    dut.speed_req_i.value = 0
    p.rc = "lane0"
    n0 = await _change(dut, log, mon, retrain, end="RI", limit=300_000)
    dut.retrain_i.value = 0
    p.rc = "ts2"
    await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0", 60_000, "L0")
    assert mon.path(n0) == ["RL", "RC", "RI", "RL", "RC", "RI", "L0"], mon.path(n0)
    assert abs(mon.dur(n0 + 1) - T["RC"] * 8) <= 9 and abs(mon.dur(n0 + 2) - T["CFG"] * 8) <= 9
    assert int(dut.want_rate_o.value) == 4
    # ---- 7. Hot Reset at 32 GT/s ends in Detect at 2.5 GT/s (§4.2.7.11, §4.2.7.1.1)
    p.rc_hr, p.hr_send = True, False
    n0 = await _change(dut, log, mon, retrain, end="DQ", limit=40_000)
    dut.retrain_i.value = 0
    assert mon.path(n0) == ["RL", "RC", "RI", "HR", "DQ"], mon.path(n0)
    assert int(dut.want_rate_o.value) == 0, "Detect must be at 2.5 GT/s"
    env.kill()
    mon.stop()
    # ---- 8. the partner goes to Hot Reset after 10 TS2, before this port has sent its 16: the eight TS2 count
    #         as received (§4.2.7.4.4), and Recovery.Idle is passed without a flit
    p = Partner(dut)
    log, mon, env = await _speed_start(dut, p)
    await _change(dut, log, mon, lambda: setattr(dut.speed_req_i, "value", 1))
    dut.speed_req_i.value = 0
    p.rc = "hr_early"
    modes: list[int] = []

    async def idle_modes():
        while True:
            await FallingEdge(dut.clk)
            if ST[int(dut.state_o.value)] == "RI":
                modes.append(int(dut.tx_mode_o.value))
    watch = cocotb.start_soon(idle_modes())
    n0 = await _change(dut, log, mon, retrain, end="HR", limit=5_000)
    dut.retrain_i.value = 0
    watch.cancel()
    assert mon.path(n0) == ["RL", "RC", "RI", "HR"] and mon.seq[n0 + 1]["ts"] >= 16, mon.seq[n0:]
    assert modes and set(modes) == {TX_TS1}, f"sent in Recovery.Idle on the way to Hot Reset: {modes}"
    env.kill()
    mon.stop()


@cocotb.test()
async def ltssm_fixed_rate(dut):
    """SPEED_CHANGE = 0: a partner that asks for a speed change never gets the LTSSM off 2.5 GT/s."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    p = Partner(dut)
    log, mon, env = await _speed_start(dut, p)
    dut.speed_req_i.value = 1
    await ClockCycles(dut.clk, 200)
    assert log[-1] == "L0", "speed_req_i must do nothing"
    p.req = p.l0_ts1 = True
    await _until(dut, log, lambda: mon.seq[-1]["st"] == "DQ", T["RL"] + 200, "Detect")
    assert mon.path(-2) == ["RL", "DQ"] and "SP" not in log and not mon.moves, mon.path(-4)
    env.kill()
    mon.stop()


EQ_PATH = ["RL", "RC", "SP", "RL", "EQ", "RL", "RC", "RI", "L0"]


async def eq_block(dut, cycles, result="done"):
    """Plays p6_eq: ends Recovery.Equalization after `cycles` PCLKs."""
    while True:
        await FallingEdge(dut.clk)
        if ST[int(dut.state_o.value)] != "EQ":
            continue
        for _ in range(cycles):
            await FallingEdge(dut.clk)
            assert ST[int(dut.state_o.value)] == "EQ", "left Recovery.Equalization by itself"
            assert int(dut.tx_mode_o.value) == TX_TS1 and int(dut.tx_on_o.value) == 0xF
        sig = dut.eq_done_i if result == "done" else dut.eq_fail_i
        sig.value = 1
        await FallingEdge(dut.clk)
        sig.value = 0
        assert ST[int(dut.state_o.value)] == ("RL" if result == "done" else "SP"), "end of Recovery.Equalization"


@cocotb.test()
async def ltssm_eq(dut):
    """Recovery.Equalization of an Upstream Port (§4.2.7.4.1, §4.2.7.4.2, §4.2.7.4.4): entered after EQ TS2, or
    after TS1 with EC other than 00b, or after TS0; presets handed to p6_eq; the way back after a failure."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    takes: list[tuple] = []
    reqs: list[int] = []

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            await Timer(500, unit="ps")
            if int(dut.eq_take_o.value):
                takes.append((int(dut.eq_take64_o.value), int(dut.eq_take_v_o.value),
                              int(dut.eq_take_pre_o.value), int(dut.eq_take_prec_o.value)))
            if int(dut.eq_req_o.value):
                reqs.append(int(dut.want_rate_o.value))
    cocotb.start_soon(watch())

    async def run(p, eqts, rl_eq, result, moves, path, rate=0x3F):
        """one pass through Recovery with a speed change asked for by the partner"""
        p.rate, p.eqts, p.rl_eq = rate, eqts, rl_eq
        p.req = p.l0_ts1 = True
        eq = cocotb.start_soon(eq_block(dut, 200, result))
        n0, m0 = len(mon.seq), len(mon.moves)
        await _until(dut, log, lambda: log[-1] == "RL", 200, "RL")
        p.l0_ts1 = False
        if "EQ" in path:
            await _until(dut, log, lambda: mon.seq[-1]["st"] == "EQ", 60_000, "Recovery.Equalization")
        p.rl_eq = None
        await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0", 60_000, "L0")
        eq.cancel()
        assert mon.path(n0) == path, mon.path(n0)
        assert [m[1] for m in mon.moves[m0:]] == moves, mon.moves[m0:]
        return n0

    PRE = sum(l + 2 << 4 * l for l in range(NL))
    # ---- 1. EQ TS2 on all lanes, at 2.5 and then at 32 GT/s; after the second one the setting does not match
    p = Partner(dut)
    p.enh = 1
    log, mon, env = await _speed_start(dut, p)
    assert int(dut.byp_o.value) and not int(dut.noeq_o.value)
    n0 = await run(p, "all", None, "done", [4], EQ_PATH)
    assert mon.dur(n0 + 1) < 1000
    assert takes == [(0, 0xF, PRE, 0b1010)] and not reqs, (takes, reqs)
    dut.eq_mismatch_i.value = 1
    await run(p, "all", None, "done", [5], EQ_PATH, rate=0x2F)
    dut.eq_mismatch_i.value = 0
    assert takes[1:] == [(1, 0xF, PRE, 0b1010)] and set(reqs) == {5}, (takes, set(reqs))
    env.kill()
    mon.stop()
    # ---- 2. standard TS2: Recovery.Equalization follows from what the partner sends in Recovery.RcvrLock
    takes.clear()
    p = Partner(dut)
    p.enh = 1
    log, mon, env = await _speed_start(dut, p)
    await run(p, None, "ec", "done", [4], EQ_PATH)
    await run(p, None, "ts0", "done", [5], EQ_PATH, rate=0x2F)
    assert not takes, takes
    env.kill()
    mon.stop()
    # ---- 3. EQ TS2 on one lane only: accepted after 1 ms. 4. a timeout in equalization: back to 2.5 GT/s
    p = Partner(dut)
    p.enh = 1
    log, mon, env = await _speed_start(dut, p)
    n0 = await run(p, "one", None, "fail", [4, 0], ["RL", "RC", "SP", "RL", "EQ", "SP", "RL", "RC", "RI", "L0"])
    assert T["EQ8"] <= mon.dur(n0 + 1) <= T["EQ8"] + 300, f"Recovery.RcvrCfg took {mon.dur(n0 + 1)} PCLKs"
    assert [t[:2] for t in takes] == [(0, 1)], takes
    env.kill()
    mon.stop()


@cocotb.test()
async def ltssm_dsp_speed(dut):
    """Downstream Port: it advertises no more than the rate that needs equalization (§4.2.4), and 64 GT/s
    equalization starts from 32 GT/s (Table 4-22): 2.5 -> 32 -> (equalization at 32 done) -> 64 GT/s."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    p = Partner(dut)
    p.dsp, p.enh = True, 1
    done = cocotb.start_soon(eq_block(dut, 300))
    log, mon, env = await _speed_start(dut, p)
    seen: list[tuple[str, int]] = []

    async def adv():
        while True:
            await RisingEdge(dut.clk)
            if ST[int(dut.state_o.value)] in ("RL", "RC") and int(dut.ts_sent_i.value):
                seen.append((int(dut.want_rate_o.value), int(dut.rate_id_o.value) & 0x7F))
    cocotb.start_soon(adv())
    n0 = len(mon.seq)
    dut.speed_req_i.value = 1
    await ClockCycles(dut.clk, 1)
    await Timer(1, unit="ps")
    assert int(dut.eq_block_o.value), "DLLPs are not blocked before equalization"
    # speed_req_i is still 1: L0 at 32 GT/s is left at once for the second change
    await _until(dut, log, lambda: len(mon.seq) == n0 + 9, 10_000, "L0 at 32 GT/s")
    assert mon.path(n0)[:9] == EQ_PATH and [m[1] for m in mon.moves] == [4], mon.path(n0)
    assert list(dict.fromkeys(seen)) == [(0, 0x3F), (4, 0x3F)], f"advertised {set(seen)}"
    assert int(dut.eq_block_o.value), "DLLPs are not blocked before equalization at 64 GT/s"
    seen.clear()
    n0 += 9
    await _until(dut, log, lambda: len(mon.seq) == n0 + 9, 40_000, "L0 at 64 GT/s")
    assert mon.path(n0) == EQ_PATH and mon.moves[-1][1] == 5, mon.path(n0)
    assert list(dict.fromkeys(seen)) == [(4, 0x2F), (5, 0x2F)], f"{mon.moves}, advertised {set(seen)}"
    assert not int(dut.eq_block_o.value), "DLLPs still blocked after equalization at 64 GT/s"
    await ClockCycles(dut.clk, 300)
    assert mon.seq[-1]["st"] == "L0", "left L0 at the highest rate"
    done.cancel()
    env.kill()
    mon.stop()


@cocotb.test()
async def tx_eios(dut):
    """Electrical Idle is entered through one EIOS (Table 4-31) and four idle symbol times, on the Lanes
    that were sending, also when lane_on_i is cleared together with the mode; it lasts at least 20 ns
    (TTX-IDLE-MIN, Table 8-7), also when the mode leaves TX_EI at once."""
    rng = random.Random(cocotb.RANDOM_SEED)
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())
    for s in ("tick_i", "mode_i", "lane_on_i", "link_i", "lane_num_i", "rate_id_i", "ctrl_i", "wlog2_i", "flit_i",
              "eq_i", "eq_sym_i"):
        getattr(dut, s).value = 0
    dut.link_pad_i.value = dut.lane_pad_i.value = 0xF
    dut.logical_i.value = 0x3210
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    words: list[tuple[int, int]] = []         # (data, TxElecIdle) of every word

    async def run(mode, on, ticks):
        for _ in range(ticks):
            for t in (1, 0):
                await FallingEdge(dut.clk)
                if int(dut.tx_data_valid_o.value):
                    words.append((int(dut.tx_data_o.value), int(dut.tx_elec_idle_o.value)))
                dut.tick_i.value = t
                dut.mode_i.value, dut.lane_on_i.value = mode, on

    entries = after_skp = 0
    U_SKP = 1                                 # p6_tx, unit_t
    for mode in (TX_TS1, TX_TS2, TX_IDLE, TX_FLIT) * 6:
        on, w = rng.choice(((0xF, 4), (0x3, 2), (0x1, 1)))
        dut.wlog2_i.value = w.bit_length() - 1
        dut.flit_i.value = rng.getrandbits(2048)
        await run(TX_EI, 0, 60)               # the case before is over
        words.clear()
        await run(mode, on, 40 + rng.randrange(40))
        await run(TX_EI, 0, 60)
        await run(mode, on, 40 + rng.randrange(40))
        if (entries // 4) % 2:                # Electrical Idle is asked for while a SKP goes out
            for _ in range(500):
                await run(mode, on, 1)
                if int(dut.unit_q.value) == U_SKP:
                    after_skp += 1
                    break
        blip = 40                             # leave TX_EI again as soon as the EIOS is out
        while blip:
            await run(TX_EI, 0, 1)
            blip -= 1
            if words[-1][1] & 0xF == 0xC or int(dut.tx_elec_idle_o.value) & 0xF == 0xC:
                break
        await run(mode, on, 20)
        for l in range(NL):
            ei = [(e >> (4 * l)) & 0xF for _, e in words]
            if not on >> l & 1:
                assert set(ei) == {0xF}, f"lane {l} is not on, TxElecIdle {set(ei)}"
                continue
            starts = [i for i in range(1, len(ei)) if ei[i] and not ei[i - 1]]
            assert len(starts) == 2, f"mode {mode} lane {l}: {len(starts)} idle periods"
            for i in starts:
                assert ei[i] == 0xC and ei[i + 1] == 0xF, f"mode {mode} lane {l}: TxElecIdle {ei[i:i + 3]}"
                rx, ps = LaneRx(), LaneParser()
                ev = []
                for d, e in words[max(0, i - 6):i + 2]:
                    valid = sum(((1 << 20) - 1) << (20 * k) for k in range(4) if not (e >> (4 * l) + k) & 1)
                    for s in rx.push((d >> (80 * l)) & M80, valid, 80):
                        ev += ps.feed(s, 0)
                assert ev[-1] == ("EIOS",), f"mode {mode} lane {l}: {ev[-3:]} before Electrical Idle"
                entries += 1
    assert entries > 40 and after_skp > 4, (entries, after_skp)


@cocotb.test()
async def ltssm_low(dut):
    """L1 and L2 (§4.2.7.5, §4.2.7.7, §4.2.7.8) at 2.5 and at 64 GT/s."""
    cocotb.start_soon(Clock(dut.clk, 2, unit="ns").start())

    async def eios(lanes=0b0100):
        await FallingEdge(dut.clk)
        dut.rx_eios_i.value = lanes
        await FallingEdge(dut.clk)
        dut.rx_eios_i.value = 0

    for top in (0, 5):
        p = Partner(dut, rate=0x2F if top else 0x03)
        p.tx_lag = 30
        div = DIV[top]                                        # PCLKs in 16 ns
        log, mon, env = await _speed_start(dut, p)
        if top:
            dut.speed_req_i.value = 1
            await _until(dut, log, lambda: mon.seq[-1]["st"] == "L0" and int(dut.want_rate_o.value) == top, 60_000, "64 GT/s")
            dut.speed_req_i.value = 0

        async def back(what):
            await _until(dut, log, lambda: log[-1] == "L0", 4_000 * div, what)

        async def enter(bit):
            """Our EIOS first (Upstream Port), the partner's later."""
            dut.low_i.value = bit
            await ClockCycles(dut.clk, 2)
            await Timer(1, unit="ps")
            assert int(dut.tx_mode_o.value) == TX_EI and log[-1] == "L0"
            await ClockCycles(dut.clk, 60)
            assert log[-1] == "L0", "left L0 without an EIOS of the partner"
            await eios()
            await _until(dut, log, lambda: log[-1] in ("L1", "L2"), 60, "L1 or L2")
            dut.low_i.value = 0
        # ---- 1. L1, left by wake_i; not before 64 ns. PowerDown P1, LinkUp kept, same rate
        n0 = len(log)
        await enter(1)
        p.ei = True
        dut.ei_raw_i.value = 0xF
        dut.wake_i.value = 1
        await _until(dut, log, lambda: log[-1] == "RL", 40 * div, "Recovery by wake_i")
        dut.wake_i.value = 0
        v = visits(log[n0:])
        assert [x for x, _ in v][-3:] == ["L0", "L1", "RL"] and v[-1][1] - v[-2][1] >= 3 * div, v
        assert int(dut.link_up_o.value) and int(dut.want_rate_o.value) == top
        # 64 GT/s: an EIEOSQ is four EIEOS after L1 too (§4.2.5.3)
        assert int(dut.eieos4_o.value) == (top == 5)
        dut.ei_raw_i.value = 0
        p.ei = False
        await back("L0 after L1")
        # ---- 2. L1, left by an exit from Electrical Idle on one lane; before all lanes were idle it is not an exit
        await enter(1)
        dut.ei_raw_i.value = 0b1011
        await ClockCycles(dut.clk, 20 * div)
        assert log[-1] == "L1", "a lane that is not idle yet was taken as an exit"
        dut.ei_raw_i.value = 0xF
        await ClockCycles(dut.clk, 100 * div)
        assert log[-1] == "L1" and int(dut.want_p0_o.value) == 0 and int(dut.tx_mode_o.value) == TX_EI
        dut.ei_raw_i.value = 0b0111
        await _until(dut, log, lambda: log[-1] == "RL", 40, "Recovery by an exit from Electrical Idle")
        dut.ei_raw_i.value = 0
        await back("L0 after L1")
        # ---- 3. a lane never idles (the partner came back at once): after 1 us it counts as an exit
        await enter(1)
        await _until(dut, log, lambda: log[-1] == "RL", 80 * div, "Recovery with lanes that are never idle")
        await back("L0 after L1")
        # ---- 4. an EIOS nobody asked for: Recovery
        await eios()
        await _until(dut, log, lambda: log[-1] == "RL", 20, "Recovery after an EIOS without direction")
        await back("L0")
        # ---- 5. the partner goes to Recovery instead of L1
        dut.low_i.value = 1
        await ClockCycles(dut.clk, 60)
        p.l0_ts1 = True
        await _until(dut, log, lambda: log[-1] == "RL", 40, "Recovery during the entry to L1")
        dut.low_i.value, p.l0_ts1 = 0, False
        await back("L0")
        # ---- 6. L2: wake_i does nothing, an exit from Electrical Idle leads to Detect, LinkUp = 0, 2.5 GT/s
        await enter(2)
        dut.ei_raw_i.value = 0xF
        dut.wake_i.value = 1
        await ClockCycles(dut.clk, 100 * div)
        assert log[-1] == "L2" and int(dut.want_p0_o.value) == 0, log[-1]
        dut.wake_i.value = 0
        dut.ei_raw_i.value = 0xE
        await _until(dut, log, lambda: log[-1] == "DQ", 40, "Detect after L2")
        assert int(dut.link_up_o.value) == 0 and int(dut.want_rate_o.value) == 0
        env.kill()
        mon.stop()


# =============================================================================== pytest
def test_tx():
    run_cocotb(filelist="dv/test/mac_blocks/tx.f", toplevel="p6_tx", parameters={"NL": NL},
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="tx_decode", expect_tests=1)


def test_tx_eios():
    run_cocotb(filelist="dv/test/mac_blocks/tx.f", toplevel="p6_tx", parameters={"NL": NL}, build_name="p6_tx_eios",
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="tx_eios", expect_tests=1)


def test_pipe_ctrl():
    run_cocotb(filelist="dv/test/mac_blocks/pipe_ctrl.f", toplevel="p6_pipe_ctrl", parameters={"NL": 2},
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="pipe_ctrl_random", expect_tests=1)


def test_ltssm():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_scenarios", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_retimer():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_retimer", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_speed():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_speed", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_eq():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1, "EQ_CTRL": 1}, build_name="p6_ltssm_eq",
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="ltssm_eq", expect_tests=1,
               defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_dsp_speed():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1, "IS_DSP": 1, "LINK_NUM": LINK, "EQ_CTRL": 1},
               test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_dsp_speed", build_name="p6_ltssm_dsp", expect_tests=1,
               defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_fixed_rate():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1, "SPEED_CHANGE": 0},
               test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_fixed_rate", build_name="p6_ltssm_fixed", expect_tests=1,
               defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_low():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_low", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_rare():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_rare", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_dsp_narrow():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1, "IS_DSP": 1, "LINK_NUM": LINK, "EQ_CTRL": 1},
               test_module="dv.test.mac_blocks.test_mac_ctrl", testcase="ltssm_dsp_narrow", build_name="p6_ltssm_dsp",
               expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])


def test_ltssm_recovery():
    run_cocotb(filelist="dv/test/mac_blocks/ltssm.f", toplevel="p6_ltssm",
               parameters={"NL": NL, "FAST_SIM": 1}, test_module="dv.test.mac_blocks.test_mac_ctrl",
               testcase="ltssm_recovery", expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])
