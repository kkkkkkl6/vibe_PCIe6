"""M6: the RTL link core (p6_link = MAC + flit retry + DLL) against the VIP over PIPE.

    p6_link (DUT) ──PIPE──▶ PIPE PHY agent ── link channel ── VIP link partner + VIP FlitLink

Checks: DL_Active on both ends (Feature Exchange and FC init done), Feature and InitFC values each
side recorded match what the other advertised, and every Payload Flit sent by one side arrives at
the other exactly once and in order, also when flits are corrupted on purpose (the error
injection is on flit bytes before scrambling, so framing is not disturbed):
  * 1 bad byte per flit: the FEC corrects it, no replay needed
  * several bad bytes: CRC fails, the receiver Naks, the sender replays
  * nothing valid in either direction for a while: no Ack or Nak comes back, the replay timeout
    fires
M8 adds Recovery while Payload Flits flow:
  * directed on either end (VIP retrain(), DUT retrain_req), with or without flit errors
  * nothing valid in one direction: the sender replays until FLIT_REPLAY_NUM rolls over, which must
    put that Port into Recovery (§4.2.3.4.2.1.7); the far end follows on the TS1 it receives
After Recovery both ends pass the IDLE Flit and Sequence Number Handshake phases again
(§4.2.3.4.2.1.1) and every Payload Flit still arrives exactly once and in order.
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
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from dv.vip.pipe.agents import LinkPartnerComp, PipePhyAgent
from dv.vip.pipe.pclk import start_pclk
from dv.vip.pipe.pipe_if import PipeIf
from refmodel import fields

MAX_CYCLES = 120_000
DUT_SHARED_FC = {"P": (32, 256), "NP": (32, 4), "CPL": (32, 256)}   # p6_dll defaults
DUT_FEATURES = 0x000001


class LinkEnv(uvm_env):
    def build_phase(self):
        c = ConfigDB().get(self, "", "test_cfg")
        rng = random.Random(c["seed"])
        self.channel = LinkChannel(ChannelConfig.random(c["lanes"], c["lanes"], rng, reversal=c["reversal"],
                                                        polarity=True, max_skew_ui=50))
        self.pif = PipeIf(cocotb.top, c["lanes"])
        ConfigDB().set(self, "*", "pipe_if", self.pif)
        ConfigDB().set(self, "*", "channel", self.channel)
        role = Role.UPSTREAM if c["dut_dsp"] else Role.DOWNSTREAM
        ConfigDB().set(self, "vip", "link_cfg", LinkConfig(role, c["lanes"], name="vip"))
        self.phy_agent = PipePhyAgent("phy_agent", self)
        self.vip = LinkPartnerComp("vip", self)


@pyuvm.test()
class LinkDll(uvm_test):
    def build_phase(self):
        self.cfg = json.loads(os.environ["LINK_TEST_CFG"])
        self.logger.info("test config (seed included; rerun with SEED=n): %s", self.cfg)
        ConfigDB().set(None, "*", "test_cfg", self.cfg)
        self.env = LinkEnv("env", self)
        self.rng = random.Random(self.cfg["seed"] + 1)

    def connect_phase(self):
        c = self.cfg
        self.fl = FlitLink(FlitLinkConfig(), name="vip")
        self.env.vip.partner.flit_link = self.fl
        n = c["flits"]
        self.dut_tx = [self.rng.randbytes(236) for _ in range(n)]
        for _ in range(n):
            self.fl.tlp_source.append(self.rng.randbytes(236))
        self.dut_rx: list[bytes] = []
        self.ev = dict(replay=0, timeout=0, nak_tx=0, rx_invalid=0, protocol_err=0, rollover=0, seq_tmo=0,
                       flit_cut=0)
        self.blackout = False
        self.oneway = None          # "to_dut" / "from_dut": every flit that way is corrupted
        self.dut_recoveries = 0
        self.early_rollover: list[int] = []
        mode = c["errors"]
        p = c.get("rate", 0.05)

        def corrupt(f: bytes, nbytes: int) -> bytes:
            b = bytearray(f)
            for k in self.rng.sample(range(242), nbytes):
                b[k] ^= self.rng.randrange(1, 256)
            return bytes(b)

        def to_dut(f, info):           # VIP -> DUT: the DUT must Nak, the VIP replays
            if self.blackout or self.oneway == "to_dut":
                return corrupt(f, 8)
            if mode == "fec" and self.rng.random() < 0.5:
                return _one_byte(f, self.rng)
            if mode in ("crc", "both") and self.rng.random() < p:
                return corrupt(f, 4)
            return None

        def from_dut(f):               # DUT -> VIP: the VIP Naks, the DUT replays
            if self.blackout or self.oneway == "from_dut":
                return corrupt(f, 8)
            if mode == "fec" and self.rng.random() < 0.5:
                return _one_byte(f, self.rng)
            if mode == "both" and self.rng.random() < p:
                return corrupt(f, 4)
            return None

        self.fl.tx_corrupt = to_dut
        self.fl.rx_corrupt = from_dut

    async def _feed(self):
        dut = cocotb.top
        i = 0
        dut.tx_tlp_valid.value = 0
        while i < len(self.dut_tx):
            dut.tx_tlp.value = int.from_bytes(self.dut_tx[i], "little")
            dut.tx_tlp_valid.value = 1
            await RisingEdge(dut.pclk)
            if int(dut.tx_tlp_ready.value):
                i += 1
        dut.tx_tlp_valid.value = 0

    async def _watch(self):
        dut = cocotb.top
        prev = 0
        acked, replays = None, 0     # DUT replays since the VIP last accepted a new Payload Flit
        while True:
            await RisingEdge(dut.pclk)
            st = int(dut.ltssm_state.value)
            if prev == 10 and st == 11:          # L0 -> Recovery.RcvrLock
                self.dut_recoveries += 1
                self.oneway = None               # the one-way error burst ends when Recovery starts
            prev = st
            if self.fl.TX_ACKNAK_FLIT_SEQ_NUM != acked:
                acked, replays = self.fl.TX_ACKNAK_FLIT_SEQ_NUM, 0
            replays += int(dut.ev_replay.value)
            if int(dut.ev_rollover.value):       # FLIT_REPLAY_NUM +2 per replay, rollover at 110b (§4.2.3.4.2.1.7)
                if replays < 3:
                    self.early_rollover.append(replays)
                replays = 0
            if int(dut.rx_tlp_valid.value):
                self.dut_rx.append(int(dut.rx_tlp.value).to_bytes(236, "little"))
            for k in self.ev:
                self.ev[k] += int(getattr(dut, "ev_" + k).value)

    async def run_phase(self):
        self.raise_objection()
        dut = cocotb.top
        start_pclk(dut)
        dut.speed_req.value = 0
        dut.rst_n.value = 0
        dut.tx_tlp_valid.value = 0
        dut.tx_tlp.value = 0
        dut.retrain_req.value = 0
        dut.hot_reset_req.value = 0
        await ClockCycles(dut.pclk, 5)
        dut.rst_n.value = 1
        cocotb.start_soon(self._watch())
        cocotb.start_soon(self._feed())
        n = self.cfg["flits"]
        blackout_done = not self.cfg.get("blackout")
        actions_left = list(self.cfg["actions"])
        for _ in range(MAX_CYCLES // 100):
            await ClockCycles(dut.pclk, 100)
            if not blackout_done and int(dut.dl_state.value) == 4 and len(self.fl.delivered) > n // 4:
                self.blackout = True              # nothing valid gets through, either way
                await ClockCycles(dut.pclk, self.cfg["blackout"])
                self.blackout = False
                blackout_done = True
            # M8: Recovery while traffic flows (at 1/4, 2/4, ... of the flits)
            k = len(actions_left)
            if k and len(self.fl.delivered) > n * (len(self.cfg["actions"]) - k + 1) // (len(self.cfg["actions"]) + 1) \
                    and int(dut.ltssm_state.value) == 10 and self.fl.tx_phase == "NORMAL":
                act = actions_left.pop(0)
                self.logger.info("action %s at %d VIP-delivered flits", act, len(self.fl.delivered))
                if act == "vip_retrain":
                    self.env.vip.partner.retrain()
                elif act == "dut_retrain":
                    dut.retrain_req.value = 1
                    await RisingEdge(dut.pclk)
                    dut.retrain_req.value = 0
                else:                             # "to_dut" / "from_dut": REPLAY_NUM rollover
                    self.oneway = act
            if len(self.dut_rx) >= n and len(self.fl.delivered) >= n:
                break
        await ClockCycles(dut.pclk, 200)
        self.logger.info("DUT DL %d phase %d, VIP %s; DUT events %s; VIP stats %s", int(dut.dl_state.value),
                         int(dut.flit_phase.value), self.fl.dl, self.ev, self.fl.stats)
        self.drop_objection()

    def check_phase(self):
        c = self.cfg
        dut = cocotb.top
        fl = self.fl
        mon = self.env.phy_agent.monitor.mon
        assert not mon.errors, mon.errors[:5]
        assert int(dut.ltssm_state.value) == 10 and fl.dl == DL_ACTIVE
        assert int(dut.dl_state.value) == 4 and int(dut.dl_up.value) == 1, "DUT not DL_Active"
        assert int(dut.flit_phase.value) == 2 and fl.tx_phase == "NORMAL"
        # Feature Exchange: each side recorded the other's Local Data Link Feature Supported
        assert int(dut.remote_feature_valid.value) and int(dut.remote_feature.value) == fl.cfg.feature_support
        assert fl.remote_feature == DUT_FEATURES
        # FC init: values recorded = values advertised (dedicated Zero, shared as configured)
        rfc = int(dut.remote_fc.value)
        for i in range(6):
            kind, shared = FC_TYPES[i % 3], i >= 3
            v = fields.unpack("dllp_fc", (rfc >> (32 * i)) & 0xFFFFFFFF)
            exp = fl.cfg.init_fc(kind, shared)
            assert (v["hdr_scale"], v["hdr_fc"], v["data_scale"], v["data_fc"]) == \
                (exp.hdr_scale, exp.hdr_fc, exp.data_scale, exp.data_fc), f"DUT recorded {kind} shared={shared}: {v}"
            assert v["shared"] == int(shared) and v["fc_kind"] in (4 + i % 3, 0xC + i % 3)
            got = fl.remote_fc[(kind, shared)]
            hdr, data = DUT_SHARED_FC[kind] if shared else (0, 0)   # scale 01b on all of them
            want = (1, hdr, 1, data)
            assert (got.hdr_scale, got.hdr_fc, got.data_scale, got.data_fc) == want, f"VIP recorded {kind} {got}"
        # every Payload Flit exactly once, in order, both ways
        n = c["flits"]
        assert self.dut_rx == fl.sent_tlp_areas[:len(self.dut_rx)] and len(self.dut_rx) == n, \
            f"DUT received {len(self.dut_rx)} of {n} (or out of order)"
        assert fl.delivered == self.dut_tx, f"VIP received {len(fl.delivered)} of {n} (or out of order)"
        assert not fl.errors, fl.errors
        # Recovery: each one cuts at most one flit on each side (TS1 arrive in the middle of a flit)
        acts = c["actions"]
        vip = self.env.vip.partner
        # Random CRC errors can also hit three replays in a row: a REPLAY_NUM rollover, and the Port must enter
        # Recovery (§4.2.3.4.2.1.7). Never without that, and never without random errors.
        more = [self.ev["rollover"] - acts.count("from_dut"), fl.stats["rollovers"] - acts.count("to_dut")]
        assert not self.early_rollover, f"DUT rollover after {self.early_rollover} replays without progress"
        assert min(more) >= 0 and (more == [0, 0] or c["errors"] in ("crc", "both")), (self.ev, fl.stats)
        n_rec = self.dut_recoveries
        assert len(acts) + max(more) <= n_rec <= len(acts) + sum(more), (n_rec, more, acts)
        assert vip.stats["recoveries"] == n_rec, (n_rec, vip.stats)
        assert self.ev["flit_cut"] <= n_rec and vip.stats["flit_cut"] <= n_rec, (self.ev, vip.stats)
        assert fl.stats["idle_handshakes"] == 1 + n_rec, fl.stats
        assert self.ev["protocol_err"] == 0 and self.ev["seq_tmo"] == 0, self.ev
        # the error paths were really used
        e = c["errors"]
        # no injected errors and no Recovery: nothing may be replayed (a Recovery cuts a flit in flight,
        # which the receiver Naks, so replays are expected there)
        if e == "none" and not c.get("blackout") and not acts:
            assert self.ev["replay"] == 0 and fl.stats["replays"] == 0 and self.ev["rx_invalid"] == 0
        if e == "fec":
            assert self.ev["rx_invalid"] == 0 and fl.stats["rx_invalid"] == 0 and self.ev["replay"] == 0
        if e in ("crc", "both"):
            assert self.ev["rx_invalid"] > 0 and self.ev["nak_tx"] > 0 and fl.stats["replays"] > 0
        if e == "both":
            assert fl.stats["rx_invalid"] > 0 and fl.stats["tx_naks"] > 0 and self.ev["replay"] > 0
        if c.get("blackout"):
            assert self.ev["timeout"] > 0, "DUT replay timeout did not fire"


def _one_byte(f: bytes, rng: random.Random) -> bytes:
    """One bad byte in flit bytes 0..249 (data or CRC): the FEC corrects it."""
    b = bytearray(f)
    k = rng.randrange(250)
    b[k] ^= rng.randrange(1, 256)
    return bytes(b)


# ---------------------------------------------------------------------------- pytest
def _case(lanes, dut_dsp=False, reversal=True, errors="none", flits=150, actions=(), **kw):
    return dict(lanes=lanes, dut_dsp=dut_dsp, reversal=reversal, errors=errors, flits=flits, actions=list(actions),
                **kw)


CASES = {
    "x1_clean": _case(1, errors="none", flits=60),
    "x4_clean": _case(4, errors="none"),
    "x16_clean": _case(16, errors="none", flits=300),
    "x4_fec": _case(4, errors="fec"),
    "x4_crc_to_dut": _case(4, errors="crc", rate=0.1),
    "x16_crc_both": _case(16, errors="both", rate=0.08, flits=300),
    "x4_dsp_both": _case(4, dut_dsp=True, errors="both", rate=0.08),
    "x4_timeout": _case(4, errors="none", blackout=2500, timeout=128),
    # M8: Recovery while Payload Flits flow
    "x4_rcv_vip": _case(4, actions=["vip_retrain"]),
    "x4_rcv_dut": _case(4, actions=["dut_retrain"]),
    "x4_dsp_rcv_dut": _case(4, dut_dsp=True, actions=["dut_retrain"]),
    "x16_rcv_errors": _case(16, errors="both", rate=0.08, flits=300, actions=["vip_retrain", "dut_retrain"]),
    "x4_rollover_dut": _case(4, actions=["from_dut"]),
    "x4_rollover_vip": _case(4, actions=["to_dut"]),
}


@pytest.mark.parametrize("name", list(CASES))
def test_link_dll(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "5")) * 1000 + len(name))
    rto = c.get("timeout", 1500)
    params = {"NUM_LANES": c["lanes"], "IS_DSP": int(c["dut_dsp"]), "FAST_SIM": 1, "REPLAY_TIMEOUT": rto,
              "EQ_CTRL": 2}                  # No Equalization Needed: the Link stays at 2.5 GT/s
    build = "p6_link_x{}_{}_rto{}".format(c["lanes"], "dsp" if c["dut_dsp"] else "usp", rto)
    run_cocotb(filelist="rtl/ctrl/top/p6_link.f", toplevel="p6_link", test_module="dv.test.link.test_link_dll",
               parameters=params, build_name=build, testcase="LinkDll", extra_env={"LINK_TEST_CFG": json.dumps(c)},
               expect_tests=1, defines={"P6_CHECKS": 1}, build_args=["--assert"])
