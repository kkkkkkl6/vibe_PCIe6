"""Block test of the flit layer + Data Link Layer (p6_flit_link + p6_dll) against the VIP FlitLink,
flit by flit, without the MAC and PHY.

Every flit the DUT sends goes through the VIP flit checker (dv/vip/link/flitcheck.py: CRC, fields,
handshake pattern, numbers, TLP bytes per number, DLLP order) and then to the VIP FlitLink, which
answers like a link partner. The scoreboard compares the TLP areas in both directions.
Cases: clean runs long enough for Flit Sequence Numbers to wrap 1023 -> 1 several times, corrupted
flits both ways (Nak + replay), a blackout (replay timeout), and Physical LinkUp dropping in the
middle of traffic (DL_Inactive, everything restarts from the defaults).
M8: Recovery in the middle of traffic, with and without flit errors: no flits for a while
(Recovery.RcvrLock / RcvrCfg), then idle_hs (the LTSSM enters Recovery.Idle): both sides go back to
the IDLE Flit Handshake Phase, exchange IDLE Flits, and resume in L0 with the Sequence Number
Handshake (§4.2.3.4.2.1.1-2). The checker sees every flit; nothing is lost or repeated.
Sequence Number Handshake timeout: no valid flit reaches the DUT after L0, so it stays in that phase;
it must ask for Recovery right after its 256th flit in the phase (§4.2.3.4.2.1.2, 8b/10b).
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb
from dv.vip.link.flitcheck import FlitChecker
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from refmodel import fields

SLOT = 6  # PCLKs between flits (the DUT needs 2 to build the next one)


def _corrupt(rng: random.Random, f: bytes, nbytes: int) -> bytes:
    b = bytearray(f)
    for k in rng.sample(range(250), nbytes):
        b[k] ^= rng.randrange(1, 256)
    return bytes(b)


class Env:
    def __init__(self, dut, cfg: dict):
        self.dut, self.cfg = dut, cfg
        self.rng = random.Random(cfg["seed"])
        self.vip = FlitLink(FlitLinkConfig(replay_timeout=cfg.get("rto", 1500)), name="vip")
        self.chk = FlitChecker("dut")
        self.epoch = 0
        self.dut_in: list[list[bytes]] = [[]]       # areas the DUT took, per epoch
        self.dut_out: list[list[bytes]] = [[]]      # areas the DUT delivered, per epoch
        self.vip_sent_mark = [0]                    # index into vip.sent_tlp_areas where an epoch starts
        self.vip_deliv_mark = [0]
        self.link_up = 1
        self.in_l0 = 0
        self.blackout = False
        self.to_dut_off = False                     # every VIP -> DUT flit corrupted
        self.ev = dict(replay=0, timeout=0, nak_tx=0, rx_invalid=0, protocol_err=0, rollover=0, seq_tmo=0)
        rate = cfg.get("rate", 0.0)
        self.vip.tx_corrupt = lambda f, i: (_corrupt(self.rng, f, 8) if self.blackout or self.to_dut_off else
                                            _corrupt(self.rng, f, 4) if self.rng.random() < rate else None)
        self.vip.rx_corrupt = lambda f: (_corrupt(self.rng, f, 8) if self.blackout else
                                         _corrupt(self.rng, f, 4) if self.rng.random() < rate else None)

    def new_area(self) -> bytes:
        return self.rng.randbytes(236)


async def _feed(env: Env, n: int):
    """Offer TLP areas to the DUT; one is taken on each tx_tlp_ready pulse."""
    dut = env.dut
    area = env.new_area()
    sent = 0
    while True:
        dut.tx_tlp.value = int.from_bytes(area, "little")
        dut.tx_tlp_valid.value = int(sent < n)
        await RisingEdge(dut.clk)
        if int(dut.tx_tlp_ready.value) and sent < n:
            env.dut_in[env.epoch].append(area)
            env.chk.took_tlp(area)
            sent += 1
            area = env.new_area()


async def _watch(env: Env):
    dut = env.dut
    while True:
        await RisingEdge(dut.clk)
        if int(dut.rx_tlp_valid.value):
            env.dut_out[env.epoch].append(int(dut.rx_tlp.value).to_bytes(236, "little"))
        for k in env.ev:
            env.ev[k] += int(getattr(dut, "ev_" + k).value)


@cocotb.test()
async def flit_dll(dut):
    cfg = json.loads(os.environ["FLIT_DLL_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    env = Env(dut, cfg)
    n = cfg["flits"]
    cocotb.start_soon(Clock(dut.clk, 4, unit="ns").start())
    for s in ("link_up", "in_l0", "idle_hs", "tx_take", "rx_flit_valid", "tx_tlp_valid"):
        getattr(dut, s).value = 0
    dut.rx_flit.value = 0
    dut.tx_tlp.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    cocotb.start_soon(_watch(env))
    cocotb.start_soon(_feed(env, n * (2 if cfg.get("drop") else 1)))
    built = dict(dl=0, l0=False, normal=False)   # what the flit now on tx_flit was built with
    slot = 0
    drop_at = cfg.get("drop")
    blackout_at = cfg.get("blackout")
    l0_slot = 8
    rcv_slots = list(cfg.get("recover", ()))
    recoveries = 0
    seq_taken, tmo_at = 0, None                       # DUT flits taken in the Sequence Number Handshake
    env.to_dut_off = bool(cfg.get("seq_block"))
    for _ in range(cfg["max_slots"]):
        slot += 1
        if rcv_slots and slot == rcv_slots[0]:
            # Recovery: L0 left, no flits while TS1 / TS2 are exchanged, then Recovery.Idle (idle_hs)
            rcv_slots.pop(0)
            recoveries += 1
            env.in_l0 = 0
            await FallingEdge(dut.clk)
            dut.in_l0.value = 0
            env.vip.set_link(True, False)
            await ClockCycles(dut.clk, 20 * SLOT)
            await FallingEdge(dut.clk)
            dut.idle_hs.value = 1
            env.vip.enter_idle_handshake()
            await FallingEdge(dut.clk)
            dut.idle_hs.value = 0
            assert int(dut.flit_phase.value) == 0, "DUT not back in the IDLE Flit Handshake Phase"
            built = dict(dl=int(dut.dl_state.value), l0=False, normal=False)
            l0_slot = slot + 6
        if drop_at and slot == drop_at:                        # Physical LinkUp = 0 in the middle of traffic
            env.link_up = 0
            await FallingEdge(dut.clk)
            dut.link_up.value = 0
            env.vip.set_link(False, False)
            await ClockCycles(dut.clk, 3)
            assert int(dut.dl_state.value) == 0 and int(dut.flit_phase.value) == 0, "DUT not back in DL_Inactive"
            env.chk.reset()
            env.epoch += 1
            env.dut_in.append([])
            env.dut_out.append([])
            env.vip_sent_mark.append(len(env.vip.sent_tlp_areas))
            env.vip_deliv_mark.append(len(env.vip.delivered))
            env.vip.tlp_source.clear()
            env.link_up, env.in_l0, l0_slot = 1, 0, slot + 8
            built = dict(dl=0, l0=False, normal=False)
        if blackout_at:
            env.blackout = blackout_at <= slot < blackout_at + cfg["blackout_len"]
        if slot == l0_slot:
            env.in_l0 = 1                                     # the LTSSM entered L0 (§4.2.3.4.2.1.1)
        await FallingEdge(dut.clk)
        dut.link_up.value = env.link_up
        dut.in_l0.value = env.in_l0
        env.vip.set_link(bool(env.link_up), bool(env.in_l0))
        # DUT -> VIP: the flit on tx_flit is taken now
        f = int(dut.tx_flit.value).to_bytes(256, "little")
        env.chk.check(f, in_l0=built["l0"], dl_state=built["dl"], normal_phase=built["normal"])
        if built["l0"] and not built["normal"]:
            seq_taken += 1
        env.vip.rx_flit(f)
        dut.tx_take.value = 1
        # VIP -> DUT
        dut.rx_flit.value = int.from_bytes(env.vip.next_tx_flit(), "little")
        dut.rx_flit_valid.value = 1
        await FallingEdge(dut.clk)
        dut.tx_take.value = 0
        dut.rx_flit_valid.value = 0
        # what the next flit is being built with (state right after the take)
        built = dict(dl=int(dut.dl_state.value), l0=int(dut.flit_phase.value) != 0,
                     normal=int(dut.flit_phase.value) == 2)
        if len(env.vip.tlp_source) < 4 and len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1] < n:
            env.vip.tlp_source.append(env.new_area())
        await ClockCycles(dut.clk, SLOT - 2)
        if env.ev["seq_tmo"] and tmo_at is None:
            tmo_at = seq_taken
        if env.to_dut_off and seq_taken >= cfg["seq_block"]:
            env.to_dut_off = False
        vip_sent = len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1]
        vip_got = len(env.vip.delivered) - env.vip_deliv_mark[-1]
        done_in = len(env.dut_out[-1]) >= vip_sent >= n and vip_got >= len(env.dut_in[-1]) >= n
        if done_in and (not drop_at or env.epoch >= 1):
            break
    await ClockCycles(dut.clk, 10)
    dut._log.info("DUT events %s; VIP stats %s; checker %s", env.ev, env.vip.stats, env.chk.counts)

    # ---- checks
    assert not env.chk.errors, env.chk.errors[:8]
    assert not env.vip.errors, env.vip.errors
    assert int(dut.dl_state.value) == 4 and env.vip.dl == DL_ACTIVE
    assert int(dut.flit_phase.value) == 2 and env.vip.tx_phase == "NORMAL"
    assert env.ev["protocol_err"] == 0 and env.ev["rollover"] == 0, env.ev
    if cfg.get("seq_block"):
        # one request, right after the 256th flit sent in the phase
        assert env.ev["seq_tmo"] == 1 and tmo_at == 256, (env.ev, tmo_at)
    else:
        assert env.ev["seq_tmo"] == 0, env.ev
    assert recoveries == len(cfg.get("recover", ())) and env.vip.stats["idle_handshakes"] == recoveries, \
        (recoveries, env.vip.stats)
    # FC values recorded by the DUT = values the VIP advertised
    rfc = int(dut.remote_fc.value)
    for i in range(6):
        v = fields.unpack("dllp_fc", (rfc >> (32 * i)) & 0xFFFFFFFF)
        e = env.vip.cfg.init_fc(FC_TYPES[i % 3], i >= 3)
        assert (v["hdr_scale"], v["hdr_fc"], v["data_scale"], v["data_fc"]) == \
            (e.hdr_scale, e.hdr_fc, e.data_scale, e.data_fc), f"InitFC {i}: {v}"
    # scoreboard per epoch: the last epoch complete and in order; an epoch cut by a link drop is a
    # prefix (what was in flight is lost with DL_Inactive, §3.2.1)
    for e in range(env.epoch + 1):
        vs = env.vip.sent_tlp_areas[env.vip_sent_mark[e]:(env.vip_sent_mark[e + 1] if e < env.epoch else None)]
        vd = env.vip.delivered[env.vip_deliv_mark[e]:(env.vip_deliv_mark[e + 1] if e < env.epoch else None)]
        got, din = env.dut_out[e], env.dut_in[e]
        assert got == vs[:len(got)], f"epoch {e}: DUT received flits out of order or changed"
        assert vd == din[:len(vd)], f"epoch {e}: VIP received flits out of order or changed"
        if e == env.epoch:
            assert len(got) == len(vs) >= n and len(vd) == len(din) >= n, \
                f"epoch {e}: DUT got {len(got)}/{len(vs)}, VIP got {len(vd)}/{len(din)}"
    nums = env.chk.counts["payload_new"]
    if cfg.get("wrap"):
        assert nums > 1023 * cfg["wrap"], f"only {nums} Payload Flits: sequence numbers did not wrap {cfg['wrap']}x"
    if cfg.get("rate"):
        assert env.ev["replay"] > 0 and env.ev["nak_tx"] > 0 and env.vip.stats["replays"] > 0, (env.ev, env.vip.stats)
    else:
        assert env.ev["replay"] == 0 or blackout_at or drop_at
    if blackout_at:
        assert env.ev["timeout"] > 0 and env.vip.stats["replay_timeouts"] > 0, (env.ev, env.vip.stats)


CASES = {
    "wrap_clean": dict(flits=2200, wrap=2, max_slots=12_000),
    "wrap_errors": dict(flits=1100, wrap=1, rate=0.04, max_slots=12_000),
    "timeout": dict(flits=300, blackout=200, blackout_len=96, max_slots=6_000, rto=64),
    "link_drop": dict(flits=300, drop=250, max_slots=6_000),
    "recovery": dict(flits=400, recover=[120, 260, 270, 420], max_slots=6_000),
    "recovery_errors": dict(flits=600, rate=0.04, recover=[150, 300, 450], max_slots=8_000),
    "seq_timeout": dict(flits=100, seq_block=300, max_slots=4_000),
}


@pytest.mark.parametrize("name", list(CASES))
def test_flit_dll(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "3")) * 100 + len(name))
    rto = c.get("rto", 1500)
    run_cocotb(filelist="dv/test/flit_dll/tb.f", toplevel="tb_flit_dll", test_module="dv.test.flit_dll.test_flit_dll",
               parameters={"DEPTH": 16, "REPLAY_TIMEOUT": rto}, build_name=f"tb_flit_dll_rto{rto}",
               extra_env={"FLIT_DLL_CFG": json.dumps(c)}, expect_tests=1)
