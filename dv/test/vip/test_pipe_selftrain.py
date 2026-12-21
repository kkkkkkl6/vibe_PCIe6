"""VIP self-test over a real PIPE interface (Verilator + cocotb + pyuvm).

    near partner ──PIPE (MAC side)──▶ tb_vip_pipe ◀──PIPE (PHY side)── PIPE PHY agent
    (PipeMacComp)                                                         │
                                                                     link channel
                                                                          │
                                                                    far partner (LinkPartnerComp)

The near partner stands where the RTL controller goes in M5. Passing here means the PIPE PHY
agent, the channel and the far partner are ready for the DUT.
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
import pyuvm
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles
from pyuvm import ConfigDB, uvm_env, uvm_subscriber, uvm_test

from dv.common.runner import run_cocotb
from dv.vip.link.channel import ChannelConfig, LinkChannel
from dv.vip.link.config import LinkConfig, Role
from dv.vip.link.partner import L0
from dv.vip.pipe.agents import LinkPartnerComp, PipeMacComp, PipePhyAgent
from dv.vip.pipe.pipe_if import PipeIf

PCLK_NS = 16            # 62.5 MHz at 2.5 GT/s
MAX_CYCLES = 60_000
L0_CYCLES = 1_000       # PCLKs of IDLE Flits checked after both ends reach L0


class PipeEventLog(uvm_subscriber):
    def build_phase(self):
        self.events = []

    def write(self, ev):
        self.events.append(ev)


class VipPipeEnv(uvm_env):
    def build_phase(self):
        c = ConfigDB().get(self, "", "test_cfg")
        lanes = c["lanes"]
        rng = random.Random(c["seed"])
        imp = c["impaired"]
        self.channel = LinkChannel(ChannelConfig.random(lanes, lanes, rng, reversal=c["reversal"], polarity=imp,
                                                        max_skew_ui=50 if imp else 0))
        self.pif = PipeIf(cocotb.top, lanes)
        ConfigDB().set(self, "*", "pipe_if", self.pif)
        ConfigDB().set(self, "*", "channel", self.channel)
        near = Role(c["near"])
        far = Role.UPSTREAM if near == Role.DOWNSTREAM else Role.DOWNSTREAM
        ConfigDB().set(self, "near", "link_cfg", LinkConfig(near, lanes, name="near"))
        ConfigDB().set(self, "far", "link_cfg", LinkConfig(far, lanes, name="far"))
        self.phy_agent = PipePhyAgent("phy_agent", self)
        self.near = PipeMacComp("near", self)
        self.far = LinkPartnerComp("far", self)
        self.log_sub = PipeEventLog("pipe_log", self)

    def connect_phase(self):
        self.phy_agent.monitor.ap.connect(self.log_sub.analysis_export)


@pyuvm.test()
class VipPipeSelfTrain(uvm_test):
    def build_phase(self):
        self.cfg = json.loads(os.environ["VIP_PIPE_CFG"])
        self.logger.info("test config (seed included; rerun with SEED=n): %s", self.cfg)
        ConfigDB().set(None, "*", "test_cfg", self.cfg)
        self.env = VipPipeEnv("env", self)

    async def run_phase(self):
        self.raise_objection()
        pclk = cocotb.top.pclk
        cocotb.start_soon(Clock(pclk, PCLK_NS, unit="ns").start())
        near, far = self.env.near.partner, self.env.far.partner
        for _ in range(MAX_CYCLES // 100):
            await ClockCycles(pclk, 100)
            if near.state == L0 and far.state == L0:
                break
        self.logger.info("near: %s x%d, far: %s x%d, history near %s", near.state, near.width, far.state,
                         far.width, near.history)
        await ClockCycles(pclk, L0_CYCLES)
        self.drop_objection()

    def check_phase(self):
        lanes = self.cfg["lanes"]
        near, far = self.env.near.partner, self.env.far.partner
        ch = self.env.channel
        for p in (near, far):
            assert p.state == L0, f"{p.cfg.name} in {p.state}: {p.warnings}"
            assert p.width == lanes and p.flit_mode_enabled
            assert not p.warnings, p.warnings
            assert p.stats["l0_errors"] == 0 and p.stats["flits_bad"] == 0, p.stats
            assert p.stats["idle_flits_rx"] > L0_CYCLES * 4 * lanes // 256 // 2, p.stats
        # near is on channel side a (behind the PHY), far on side b
        for pa, lg in near.logical.items():
            assert far.logical[ch.b_lane(pa)] == lg, "lane numbering differs across a wire"
        assert far.stats["polarity_flips"] == sum(w.invert for w in ch.wire_ab)
        assert near.stats["polarity_flips"] == sum(w.invert for w in ch.wire_ba)
        assert ch.underflows == 0
        mon = self.env.phy_agent.monitor.mon
        phy = self.env.phy_agent.driver.model
        assert not mon.errors, mon.errors
        assert not phy.errors, phy.errors
        kinds = [e.kind for e in self.env.log_sub.events]
        for k in ("phy_ready", "detect_req", "detect_done", "power_req", "power_done"):
            assert k in kinds, f"no {k} event on PIPE"
        det = next(e.info for e in self.env.log_sub.events if e.kind == "detect_done")
        assert det == [True] * lanes
        assert mon.tx_words > 0


# ---------------------------------------------------------------------------- pytest
CASES = [
    # lanes, near-end role, impairments, lane reversal
    (1, "USP", True, False),
    (4, "USP", True, True),
    (16, "USP", True, True),
    (4, "DSP", True, False),
    (8, "USP", False, False),
]


@pytest.mark.parametrize("lanes,near,impaired,reversal", CASES)
def test_pipe_selftrain(lanes, near, impaired, reversal):
    cfg = dict(lanes=lanes, near=near, impaired=impaired, reversal=reversal,
               seed=int(os.environ.get("SEED", "7")) * 100 + lanes)
    run_cocotb(filelist="dv/test/vip/tb.f", toplevel="tb_vip_pipe",
               test_module="dv.test.vip.test_pipe_selftrain", parameters={"NUM_LANES": lanes},
               build_name=f"tb_vip_pipe_x{lanes}", testcase="VipPipeSelfTrain",
               extra_env={"VIP_PIPE_CFG": json.dumps(cfg)}, expect_tests=1)
