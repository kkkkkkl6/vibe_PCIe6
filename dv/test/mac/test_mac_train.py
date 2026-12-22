"""M5: the RTL MAC (p6_mac) trains against the VIP over PIPE.

    p6_mac (DUT, MAC side) ──PIPE──▶ PIPE PHY agent ── link channel ── VIP link partner
                                     (+ PIPE monitor)  skew, polarity,  (the other port)
                                                       lane reversal

Each test checks: both ends in L0 at the expected width and mode; Lane numbers agree across every
wire; one polarity fix per inverted wire on both ends; error-free IDLE Flits in L0 in both
directions; no PIPE rule broken; every LTSSM state of the path visited (FSM state coverage).

M8 cases add an action once L0 is reached: Recovery started by the VIP (TS1 in L0) or by the DUT
(retrain input), or a Hot Reset directed by whichever end is the Downstream Port. Both ends must
pass Recovery.RcvrLock / RcvrCfg / Idle (and Hot Reset, Detect, a new training) and come back to
L0 with the same checks (§4.2.7.4, §4.2.7.11).

Speed cases: the DUT (speed_req) or the VIP starts a change from 2.5 GT/s to 32 or 64 GT/s with No Equalization
Needed; the partner advertises up to that rate. Both ends must take the path of §4.2.7.4 once and run error-free
IDLE Flits at the new rate; then the action, if any, is done at that rate. Lane skew is up to 5 ns (Table 8-11).
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
import pyuvm
from cocotb.triggers import ClockCycles, RisingEdge
from pyuvm import ConfigDB, uvm_env, uvm_test

from dv.common.runner import run_cocotb
from dv.vip.link.channel import ChannelConfig, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.partner import HOT_RESET, IDLE_FLIT, L0, RCV_CFG, RCV_IDLE, RCV_LOCK
from dv.vip.link.rates import R2G5, R32G, R64G
from dv.vip.pipe.agents import LinkPartnerComp, PipePhyAgent
from dv.vip.pipe.pclk import start_pclk
from dv.vip.pipe.pipe_if import PipeIf
from refmodel.fields_gen import LinkSpeeds

MAX_CYCLES = 80_000
L0_CYCLES = 1_500

# p6_mac_pkg::ltssm_t
STATES = ["Detect.Quiet", "Detect.Active", "Polling.Active", "Polling.Configuration",
          "Configuration.Linkwidth.Start", "Configuration.Linkwidth.Accept", "Configuration.Lanenum.Wait",
          "Configuration.Lanenum.Accept", "Configuration.Complete", "Configuration.Idle", "L0",
          "Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Idle", "Hot Reset", "Recovery.Speed"]
ST_L0 = STATES.index("L0")
TRAIN_STATES = set(range(ST_L0 + 1))
RCV_STATES = {STATES.index(s) for s in ("Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Idle")}
ST_HR = STATES.index("Hot Reset")
RATE = {32: R32G, 64: R64G}
UP_PATH = ["Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Speed", "Recovery.RcvrLock", "Recovery.RcvrCfg",
           "Recovery.Idle", "L0"]


class MacEnv(uvm_env):
    def build_phase(self):
        c = ConfigDB().get(self, "", "test_cfg")
        rng = random.Random(c["seed"])
        imp = c["impaired"]
        self.channel = LinkChannel(ChannelConfig.random(c["lanes"], c["vip_lanes"], rng, reversal=c["reversal"],
                                                        polarity=imp,
                                                        max_skew_ui=(12 if c["speed"] else 50) if imp else 0))
        self.pif = PipeIf(cocotb.top, c["lanes"])
        ConfigDB().set(self, "*", "pipe_if", self.pif)
        ConfigDB().set(self, "*", "channel", self.channel)
        vip_role = Role.UPSTREAM if c["dut_dsp"] else Role.DOWNSTREAM
        ConfigDB().set(self, "vip", "link_cfg", LinkConfig(vip_role, c["vip_lanes"], name="vip",
                                                           flit_mode=c["vip_flit"],
                                                           enh_link=c["vip_enh"],
                                                           link_speeds=LinkSpeeds.UPTO_32G if c["speed"] == 32
                                                           else LinkSpeeds.UPTO_64G,
                                                           lane_reversal=c["vip_reversal"]))
        self.phy_agent = PipePhyAgent("phy_agent", self)
        self.vip = LinkPartnerComp("vip", self)


@pyuvm.test()
class MacTrain(uvm_test):
    def build_phase(self):
        self.cfg = json.loads(os.environ["MAC_TEST_CFG"])
        self.logger.info("test config (seed included; rerun with SEED=n): %s", self.cfg)
        ConfigDB().set(None, "*", "test_cfg", self.cfg)
        self.env = MacEnv("env", self)
        self.visited: list[int] = []
        self.transitions: set[tuple[int, int]] = set()
        self.dut_bad = self.dut_misalign = self.dut_to_detect_l0 = 0

    async def _watch(self):
        dut = cocotb.top
        prev = None
        while True:
            await RisingEdge(dut.pclk)
            st = int(dut.ltssm_state.value)
            if st != prev:
                if prev is not None:
                    self.transitions.add((prev, st))
                self.visited.append(st)
                prev = st
            if self.in_l0_check:
                self.dut_bad += int(dut.rx_flit_cut.value)
                self.dut_misalign += int(dut.rx_misalign.value)

    async def run_phase(self):
        self.raise_objection()
        dut = cocotb.top
        self.in_l0_check = False
        start_pclk(dut)
        dut.speed_req.value = 0
        cocotb.start_soon(self._watch())
        dut.rst_n.value = 0
        dut.tx_flit.value = int.from_bytes(IDLE_FLIT, "little")  # MAC alone: send IDLE Flits in L0
        await ClockCycles(dut.pclk, 5)
        dut.rst_n.value = 1
        vip = self.env.vip.partner
        expect_l0 = self.cfg["expect_l0"]
        for _ in range(MAX_CYCLES // 100):
            await ClockCycles(dut.pclk, 100)
            if expect_l0 and int(dut.ltssm_state.value) == ST_L0 and vip.state == L0:
                break
        self.logger.info("DUT %s x%d, VIP %s x%d; DUT path %s", STATES[int(dut.ltssm_state.value)],
                         int(dut.link_width.value), vip.state, vip.width, [STATES[s] for s in self.visited[:14]])
        self.logger.info("VIP path %s", vip.history)
        if self.cfg["speed"]:
            await self._speed(vip)
        act = self.cfg.get("action")
        if act and expect_l0:
            await self._action(act, vip)
        if act == "burst":
            await ClockCycles(dut.pclk, 200)
            assert self.after[0] == "Recovery.RcvrLock" and vip.stats["recoveries"] >= 2, self.after
            vip.stats.update(l0_errors=0, flits_bad=0)
        self.l0_flits_before = vip.stats["idle_flits_rx"]
        self.in_l0_check = True
        await ClockCycles(dut.pclk, L0_CYCLES)
        self.drop_objection()

    async def _both_l0(self, vip, n0: int):
        for _ in range(MAX_CYCLES // 100):
            await ClockCycles(cocotb.top.pclk, 100)
            if self.visited[-1] == ST_L0 and vip.state == L0 and len(self.visited) > n0:
                break

    async def _speed(self, vip):
        dut = cocotb.top
        n0, v0 = len(self.visited), len(vip.history)
        if self.cfg["starter"] == "dut":
            dut.speed_req.value = 1
        else:
            vip.change_speed()
        if not self.cfg["expect_speed"]:
            await ClockCycles(dut.pclk, 1000)
            assert len(self.visited) == n0, "a speed change was started without No Equalization Needed"
            return
        await self._both_l0(vip, n0)
        dut.speed_req.value = 0
        self.eieos = {i: (r.first_group, r.max_ts1_run, r.max_ts_run) for i, r in vip.hs_rx.items()}
        self.up = [STATES[s] for s in self.visited[n0:]]
        self.logger.info("speed change: DUT rate %d, path %s; VIP %s", int(dut.rate.value), self.up, vip.history[v0:])
        self.logger.info("VIP stats %s", vip.stats)

    async def _action(self, act: str, vip):
        """M8: Recovery or Hot Reset from L0, then back to L0."""
        dut = cocotb.top
        n0 = len(self.visited)
        self.logger.info("action: %s", act)
        if act == "vip_retrain":
            vip.retrain()
        elif act == "dut_retrain":
            dut.retrain.value = 1
            await ClockCycles(dut.pclk, 1)
            dut.retrain.value = 0
        elif act == "hot_reset":
            # the Downstream Port is directed to Hot Reset and lets go once it is there (§4.2.7.11)
            if self.cfg["dut_dsp"]:
                dut.hot_reset_req.value = 1
                while int(dut.ltssm_state.value) != ST_HR:
                    await ClockCycles(dut.pclk, 1)
                dut.hot_reset_req.value = 0
            else:
                vip.set_hot_reset(True)
                while vip.state != HOT_RESET:
                    await ClockCycles(dut.pclk, 1)
                vip.set_hot_reset(False)
        elif act == "burst":
            # errors towards the DUT only, longer than a Data Stream interval: a Framing Error must start Recovery
            wires = self.env.channel.wire_ba
            for w in wires:
                w.ber = 0.2
            await ClockCycles(dut.pclk, 1800)
            for w in wires:
                w.ber = 0.0
        await self._both_l0(vip, n0)
        self.after = [STATES[s] for s in self.visited[n0:]]
        self.logger.info("DUT path after %s: %s; VIP %s, %s", act, self.after, vip.history[-8:], vip.stats)

    def check_phase(self):
        c = self.cfg
        dut = cocotb.top
        vip = self.env.vip.partner
        ch = self.env.channel
        mon = self.env.phy_agent.monitor.mon
        phy = self.env.phy_agent.driver.model
        assert not mon.errors, f"PIPE rules broken by the DUT: {mon.errors[:5]}"
        assert not phy.errors, phy.errors
        assert ch.underflows == 0
        if not c["expect_l0"]:
            assert int(dut.ltssm_state.value) != ST_L0 and vip.state != L0
            assert self.visited.count(0) > 1, "the DUT should have gone back to Detect"
            return
        width = c["expect_width"]
        act = c.get("action")
        # Hot Reset ends the speed: the Link trains again at 2.5 GT/s (§4.2.7.1.1)
        final = RATE[c["speed"]] if c["speed"] and c["expect_speed"] and act != "hot_reset" else R2G5
        assert int(dut.rate.value) == final == vip.rate, (int(dut.rate.value), vip.rate)
        assert int(dut.ltssm_state.value) == ST_L0 and int(dut.link_up.value) == 1
        assert vip.state == L0, f"VIP in {vip.state}: {vip.warnings}"
        assert int(dut.link_width.value) == width == vip.width
        assert int(dut.flit_mode.value) == int(c["vip_flit"]) == int(vip.flit_mode_enabled)
        assert not vip.warnings, vip.warnings
        # Lane numbers agree across each wire (DUT = channel side a)
        cfg_mask = int(dut.lanes_configured.value)
        logical = int(dut.lane_logical.value)
        dut_map = {l: (logical >> (4 * l)) & 0xF for l in range(c["lanes"]) if cfg_mask >> l & 1}
        assert dut_map.keys() == {l for l in range(c["lanes"]) if ch.b_lane(l) in vip.logical}
        for l, lg in dut_map.items():
            assert vip.logical[ch.b_lane(l)] == lg, f"wire {l}: DUT lane {lg}, VIP lane {vip.logical[ch.b_lane(l)]}"
        # polarity: the DUT fixes the wires inverted towards it, the VIP the others
        inv = int(dut.rx_inverted.value)
        for w in range(ch.cfg.n_wires):
            assert (inv >> w & 1) == ch.wire_ba[w].invert, f"DUT lane {w} polarity"
        assert vip.stats["polarity_flips"] == sum(w.invert for w in ch.wire_ab)
        # error-free data in L0, both directions
        assert vip.stats["l0_errors"] == 0 and vip.stats["flits_bad"] == 0, vip.stats
        assert self.dut_bad == 0 and self.dut_misalign == 0, (self.dut_bad, self.dut_misalign)
        if c["vip_flit"]:
            got = vip.stats["idle_flits_rx"] - self.l0_flits_before
            per_pclk = 4 if final == R2G5 else 8                       # symbols per lane and PCLK
            assert got >= L0_CYCLES * per_pclk * width // 256 // 2, f"VIP got only {got} IDLE Flits in L0"
        speed = c["speed"] and c["expect_speed"]
        if speed:
            assert self.up == UP_PATH, f"DUT path of the speed change: {self.up}"
            assert vip.stats["speed_changes"] == 1                          # through Recovery.Speed
            for i, (group, ts1, run) in self.eieos.items():               # §4.2.5.3
                assert group == {32: 2, 64: 4}[c["speed"]] and ts1 <= 32 and run <= 63, (i, group, ts1, run)
            assert (vip.stats["framing_errors"] == 0 or act == "burst") and vip.stats["eios_rx"] >= width, vip.stats
            assert phy.rate_changes == (2 if act == "hot_reset" else 1)     # and back to 2.5 GT/s in Detect
        # FSM state coverage: every state on the way to L0, and the Recovery / Hot Reset states of the action
        want = set(TRAIN_STATES)
        if speed:
            want |= RCV_STATES | {STATES.index("Recovery.Speed")}
        if act:
            want |= RCV_STATES
            rcv = ["Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Idle"]
            assert self.after[:3] == rcv, f"DUT path after {act}: {self.after}"
            for t in ((L0, RCV_LOCK), (RCV_LOCK, RCV_CFG), (RCV_CFG, RCV_IDLE)):
                assert t in vip.transitions, f"VIP transition {t} not taken"
            if act == "burst":
                assert self.after[-1] == "L0", self.after
            elif act == "hot_reset":
                want.add(ST_HR)
                assert self.after[3:5] == ["Hot Reset", "Detect.Quiet"] and self.after[-1] == "L0", self.after
                assert (RCV_IDLE, HOT_RESET) in vip.transitions and vip.stats["hot_resets"] == 1
            else:
                assert self.after == rcv + ["L0"], self.after
                assert vip.stats["recoveries"] == 1 + bool(c["speed"])
        assert set(self.visited) == want, \
            f"states not visited: {[STATES[s] for s in want - set(self.visited)]}, " \
            f"unexpected: {[STATES[s] for s in set(self.visited) - want]}"
        self.logger.info("DUT LTSSM transitions: %s",
                         sorted(f"{STATES[a]} -> {STATES[b]}" for a, b in self.transitions))


# ---------------------------------------------------------------------------- pytest
def _case(lanes, dut_dsp=False, impaired=True, reversal=False, vip_lanes=None, vip_flit=True,
          dut_reversal=True, vip_reversal=True, expect_l0=True, expect_width=None, action=None, speed=0,
          starter="dut", vip_enh=2, expect_speed=True):
    return dict(lanes=lanes, vip_lanes=vip_lanes or lanes, dut_dsp=dut_dsp, impaired=impaired, reversal=reversal,
                vip_flit=vip_flit, dut_reversal=dut_reversal, vip_reversal=vip_reversal, expect_l0=expect_l0,
                expect_width=expect_width or min(lanes, vip_lanes or lanes), action=action, speed=speed,
                starter=starter, vip_enh=vip_enh, expect_speed=expect_speed)


CASES = {
    "x1_usp": _case(1),
    "x4_usp_rev": _case(4, reversal=True),
    "x16_usp_rev": _case(16, reversal=True),
    "x16_usp_clean": _case(16, impaired=False),
    "x4_dsp_rev": _case(4, dut_dsp=True, reversal=True),
    "x16_dsp": _case(16, dut_dsp=True),
    "x8_usp_vip_x4": _case(8, vip_lanes=4),
    "x4_usp_nonflit": _case(4, vip_flit=False),
    "x4_usp_rev_vip_no_rev": _case(4, reversal=True, vip_reversal=False),
    "x4_usp_rev_none": _case(4, reversal=True, vip_reversal=False, dut_reversal=False, expect_l0=False),
    # M8: Recovery and Hot Reset
    "x4_usp_rcv_vip": _case(4, reversal=True, action="vip_retrain"),
    "x16_usp_rcv_dut": _case(16, action="dut_retrain"),
    "x4_dsp_rcv_dut": _case(4, dut_dsp=True, reversal=True, action="dut_retrain"),
    "x1_usp_rcv_nonflit": _case(1, vip_flit=False, action="vip_retrain"),
    "x4_usp_hot_reset": _case(4, action="hot_reset"),
    "x4_dsp_hot_reset": _case(4, dut_dsp=True, action="hot_reset"),
    "x4_usp_hot_reset_nonflit": _case(4, vip_flit=False, action="hot_reset"),
    # M8: 32 and 64 GT/s without equalization
    "x1_usp_64g": _case(1, speed=64),
    "x4_usp_64g_vip": _case(4, speed=64, starter="vip", reversal=True, action="dut_retrain"),
    "x4_dsp_64g": _case(4, dut_dsp=True, speed=64, action="vip_retrain"),
    "x16_usp_64g": _case(16, speed=64, reversal=True),
    "x1_dsp_32g_vip": _case(1, dut_dsp=True, speed=32, starter="vip"),
    "x4_usp_32g": _case(4, speed=32, reversal=True, action="vip_retrain"),
    "x16_usp_32g_vip": _case(16, speed=32, starter="vip"),
    "x4_usp_64g_burst": _case(4, speed=64, action="burst"),
    "x4_usp_32g_burst": _case(4, speed=32, action="burst"),
    "x1_usp_noeq_refused": _case(1, speed=64, vip_enh=0, expect_speed=False),
    "x4_dsp_64g_hot_reset": _case(4, dut_dsp=True, speed=64, action="hot_reset"),
    "x4_usp_32g_hot_reset": _case(4, speed=32, action="hot_reset"),
    "x4_usp_64g_hot_reset": _case(4, speed=64, action="hot_reset"),
}


@pytest.mark.parametrize("name", list(CASES))
def test_mac_train(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "11")) * 1000 + len(name))
    params = {"NUM_LANES": c["lanes"], "IS_DSP": int(c["dut_dsp"]), "LANE_REVERSAL": int(c["dut_reversal"]),
              "FAST_SIM": 1}
    build = "p6_mac_x{}_{}{}".format(c["lanes"], "dsp" if c["dut_dsp"] else "usp", "" if c["dut_reversal"] else "_norev")
    run_cocotb(filelist="rtl/ctrl/mac/p6_mac.f", toplevel="p6_mac", test_module="dv.test.mac.test_mac_train",
               parameters=params, build_name=build, testcase="MacTrain",
               extra_env={"MAC_TEST_CFG": json.dumps(c)}, expect_tests=1, defines={"P6_CHECKS": 1},
               build_args=["--assert"])
