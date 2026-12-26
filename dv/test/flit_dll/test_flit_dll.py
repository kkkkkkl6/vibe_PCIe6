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
it must ask for Recovery right after its 256th flit in the phase (1b/1b: 512th) (§4.2.3.4.2.1.2).
Selective Nak (cases sel_*): both ends send Selective and Standard Naks. sel_one: one lost flit each way costs exactly
one replayed flit each way and no Standard Nak. The others: random errors, small RX Retry Buffers, a reader that
stalls, delay = flits in flight each way, Recovery and link drop with a Selective Nak outstanding. sel_third: the VIP
starts replays on the third Explicit flit of a group and that flit is lost. sel_rollover / std_rollover: number of
replays before the REPLAY_NUM rollover (§4.2.3.4.2.1.7).
tail_lost: the last Payload Flit is lost without a trace (Recovery), only NOP Flits follow: their number asks for a Nak
(bad_nop_sequence_number, §4.2.3.4.2.1.5), long before the replay timeout. bad_acks: Acks and Naks with numbers that are
too old or were never sent: ignored, a Data Link Protocol Error each (§4.2.3.4.2.1.3). fi2_*: no InitFC2 reaches the DUT in
FC_INIT2: an UpdateFC DLLP or a TLP must end it (§3.4.1). After a link drop the VIP advertises other credits.
rollover_replay*: the Recovery after a REPLAY_NUM rollover. Flit Replay Transmit Rule 2 leaves REPLAY_SCHEDULED at 1b
(§4.2.3.4.2.1.7), so the first flit after the IDLE Flit Handshake is the replay, before any Nak can come.
bad_nop: all is sent and acknowledged, one NOP Flit arrives damaged, and Recovery comes right after it. Nothing is missing, so
no Nak may be sent: the number check is for NOP Flits, and an IDLE Flit is none (§4.2.3.4, §4.2.3.4.2.1.5). A Nak would stay
until the next Payload Flit and keep the Sequence Number Handshake from ending. bad_last: the damaged flit was the last
Payload Flit; it must be asked for and replayed.
"""

from __future__ import annotations

import json
import os
import random
from collections import deque

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from dv.common.runner import run_cocotb
from dv.cov import func
from dv.vip.link.flitcheck import FlitChecker
from dv.vip.link.flitlink import DL_ACTIVE, FC_TYPES, FlitLink, FlitLinkConfig
from refmodel import fields as fieldmodel
from refmodel import flit as flitmodel
from refmodel.fields_gen import DllpFcKind, ReplayCmd
from refmodel import fields

SLOT = 6  # PCLKs between flits (the DUT needs 2 to build the next one)
RATES = {2.5: 0, 32: 4, 64: 5}      # PIPE Rate codes


def _corrupt(rng: random.Random, f: bytes, nbytes: int) -> bytes:
    b = bytearray(f)
    for k in rng.sample(range(250), nbytes):
        b[k] ^= rng.randrange(1, 256)
    return bytes(b)


class Env:
    def __init__(self, dut, cfg: dict):
        self.dut, self.cfg = dut, cfg
        self.rng = random.Random(cfg["seed"])
        self.vip = FlitLink(FlitLinkConfig(replay_timeout=cfg.get("rto", 1500), sel_nak=cfg.get("sel", 0.0),
                                           rx_retry_depth=cfg.get("vip_depth", 16), seed=cfg["seed"],
                                           shared_fc=self.credits()), name="vip")
        self.vip.rate64 = cfg.get("gt", 2.5) == 64
        self.vip.flit_ns = {2.5: 96.0, 32: 12.0, 64: 6.0}[cfg.get("gt", 2.5)]     # SLOT PCLKs
        self.lost: dict[str, list[int]] = {"to_dut": [], "from_dut": []}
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
        self.ev = dict(replay=0, timeout=0, nak_tx=0, rx_invalid=0, protocol_err=0, rollover=0, seq_tmo=0,
                       sel_nak=0, sel_replay=0)
        rate = cfg.get("rate", 0.0)
        self.last_pay = 0                           # flits since the last Payload Flit of the VIP
        self.bad_acks = self.last_ack = 0
        self.fi2_lost = 0
        self.vip.tx_corrupt = lambda f, i: self._bad_ack(f, i) or (
            _corrupt(self.rng, f, 8) if self.blackout or self.to_dut_off or self._hide_init2() else
            _corrupt(self.rng, f, 4) if self.rng.random() < rate or self._pick("to_dut", i["payload"], i["seq"]) or
            self._third(i) else None)
        self.thirds = 0
        self.wire = {w: deque([None] * cfg.get("delay", 0)) for w in self.lost}      # flits in flight
        self.damage = lambda f: (
            _corrupt(self.rng, f, 8) if self.blackout else
            _corrupt(self.rng, f, 4) if self.rng.random() < rate or
            self._pick("from_dut", self.chk.prior_payload, self.chk.last_seq) else f)

    def credits(self) -> dict:
        return {k: (self.rng.choice([0, self.rng.randint(1, 127)]), self.rng.choice([0, self.rng.randint(1, 2047)]))
                for k in ("P", "NP", "CPL")}

    def _hide_nak(self) -> bool:
        """rollover: the replay that will roll REPLAY_NUM over is scheduled; no other Nak may schedule it again."""
        u = self.dut.u_flit
        return "rollover" in self.cfg.get("recover", ()) and int(u.RS_q.value) and \
            int(u.REPLAY_NUM_q.value) >= (7 if self.cfg.get("gt") == 64 else 6)

    def _hide_init2(self) -> bool:
        """fi2: every flit is lost while the VIP still sends InitFC2."""
        hide = bool(self.cfg.get("fi2")) and self.vip.dl != DL_ACTIVE and int(self.dut.dl_state.value) == 3
        self.fi2_lost += hide
        return hide

    def _bad_ack(self, f: bytes, i: dict) -> bytes | None:
        """bad_acks: the number of an Ack or Nak is changed to one that cannot be right; the CRC fits."""
        self.last_pay = 0 if i["payload"] else self.last_pay + 1
        if not self.cfg.get("bad_acks") or i["cmd"] == ReplayCmd.EXPLICIT_SEQ:
            return None
        if self.rng.random() > 0.05 or int(self.dut.flit_phase.value) != 2 or len(self.dut_in[-1]) < 40:
            self.last_ack = fieldmodel.unpack("dlp", f[236:242])["seq_num"]
            return None
        dlp = fieldmodel.unpack("dlp", f[236:242])
        # at most 16 flits are open: a little older than the last Ack (delay = 0: the DUT has it), or far away
        off = self.rng.choice([-self.rng.randint(1, 14), -self.rng.randint(20, 500), self.rng.randint(20, 500)])
        dlp["seq_num"] = (self.last_ack - 1 + off) % 1023 + 1
        dlp["replay_cmd"] = self.rng.choice([ReplayCmd.ACK, ReplayCmd.STD_NAK, ReplayCmd.SEL_NAK])
        self.bad_acks += 1
        return flitmodel.build(f[:236], dlp)

    def travel(self, way: str, f: bytes) -> bytes | None:
        """A flit enters the wire; the one that leaves it now."""
        self.wire[way].append(f)
        return self.wire[way].popleft()

    def cut(self) -> None:
        """The Link left L0: what was in flight is lost."""
        for q in self.wire.values():
            for k in range(len(q)):
                q[k] = None

    def _pick(self, way: str, payload: bool, seq: int) -> bool:
        """lose=n: the Payload Flit numbered n is damaged, the first time ("always": every time)."""
        if not payload or seq != self.cfg.get("lose") or (self.lost[way] and not self.cfg.get("always")):
            return False
        if "rollover" in self.cfg.get("recover", ()) and self.ev["rollover"]:
            return False                            # from now on it gets through
        if self.cfg.get("lose_way", way) != way:
            return False
        self.lost[way].append(seq)
        return True

    def _third(self, i: dict) -> bool:
        """third: a VIP replay that starts on the third Explicit flit of a group loses that flit."""
        hit = bool(self.cfg.get("third")) and i["third"]
        self.thirds += hit
        return hit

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
        if int(dut.rx_tlp_valid.value) and int(dut.rx_tlp_ready.value):
            env.dut_out[env.epoch].append(int(dut.rx_tlp.value).to_bytes(236, "little"))
        for k in env.ev:
            env.ev[k] += int(getattr(dut, "ev_" + k).value)


async def _reader(env: Env):
    """The Transaction Layer takes flits at once, or (stall) now and then waits."""
    dut, p = env.dut, env.cfg.get("stall", 0.0)
    dut.rx_tlp_ready.value = 1
    while p:
        await FallingEdge(dut.clk)
        if env.rng.random() < p:
            dut.rx_tlp_ready.value = 0
            await ClockCycles(dut.clk, env.rng.randrange(1, 30))
            await FallingEdge(dut.clk)
            dut.rx_tlp_ready.value = 1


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
    dut.rate.value = RATES[cfg.get("gt", 2.5)]
    dut.rx_tlp_ready.value = 1
    dut.tx_tlp.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    cocotb.start_soon(_watch(env))
    cocotb.start_soon(_reader(env))
    cocotb.start_soon(_feed(env, n * (2 if cfg.get("drop") else 1)))
    built = dict(dl=0, l0=False, normal=False)   # what the flit now on tx_flit was built with
    slot = 0
    drop_at = cfg.get("drop")
    drop_dl = list(cfg.get("drop_dl", ()))            # LinkUp = 0 when the DUT reaches these DL states, one after the other
    blackout_at = cfg.get("blackout")
    l0_slot = 8
    rcv_slots = list(cfg.get("recover", ()))
    bad_done = False
    recoveries, first = 0, None                       # first flit of the DUT after the first Recovery
    seq_taken, tmo_at = 0, None                       # DUT flits taken in the Sequence Number Handshake
    env.to_dut_off = bool(cfg.get("seq_block"))
    if cfg.get("fi2") == "update":                    # UpdateFC in every flit once the VIP is in DL_Active
        env.vip.dllp_active = lambda: env.vip._dllp_fc(DllpFcKind.UPDATEFC_P, True, env.vip.cfg.init_fc("P", True))
    for _ in range(cfg["max_slots"]):
        slot += 1
        sent = len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1]
        if rcv_slots and (slot == rcv_slots[0] or (rcv_slots[0] == "tail" and sent == n and env.last_pay <= 1) or
                          (rcv_slots[0] == "rollover" and env.ev["rollover"]) or (rcv_slots[0] == "bad" and bad_done)):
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
            env.cut()
            await FallingEdge(dut.clk)
            dut.idle_hs.value = 0
            assert int(dut.flit_phase.value) == 0, "DUT not back in the IDLE Flit Handshake Phase"
            built = dict(dl=int(dut.dl_state.value), l0=False, normal=False)
            l0_slot = slot + 6
        now = int(dut.dl_state.value)
        if (drop_at and slot == drop_at) or (drop_dl and now == drop_dl[0]):       # Physical LinkUp = 0 in the middle of traffic
            if drop_dl:
                drop_dl.pop(0)
            env.link_up = 0
            await FallingEdge(dut.clk)
            dut.link_up.value = 0
            env.vip.set_link(False, False)
            env.cut()
            await ClockCycles(dut.clk, 3)
            assert int(dut.dl_state.value) == 0 and int(dut.flit_phase.value) == 0, "DUT not back in DL_Inactive"
            env.chk.reset()
            env.epoch += 1
            env.vip.cfg.shared_fc = env.credits()             # another partner, or the same one set up again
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
        env.chk.short_nak_ok = env.ev["timeout"] > 0
        env.chk.check(f, in_l0=built["l0"], dl_state=built["dl"], normal_phase=built["normal"])
        if built["l0"] and not built["normal"]:
            seq_taken += 1
            if recoveries and first is None:
                dlp = fieldmodel.unpack("dlp", f[236:242])
                first = (dlp["replay_cmd"], dlp["flit_usage"], dlp["seq_num"])
        f = env.travel("from_dut", env.damage(f))
        if f is not None:
            env.vip.rx_flit(f)
        dut.tx_take.value = 1
        # VIP -> DUT
        if cfg.get("vip_depth2"):      # buffer full / not full: both ends of a Selective Nak
            env.vip.cfg.rx_retry_depth = cfg["vip_depth2" if slot // 50 % 2 else "vip_depth"]
        if cfg.get("third") and slot % cfg["third"] == 0:
            env.vip.late_nak = True
        f = env.travel("to_dut", env.vip.next_tx_flit())
        if cfg.get("bad") and not bad_done and f is not None and sent + (cfg["bad"] == "payload") >= n:
            pay = fieldmodel.unpack("dlp", f[236:242])["flit_usage"]
            if (pay and len(env.vip.sent_tlp_areas) == n) if cfg["bad"] == "payload" else env.last_pay >= 40:
                f, bad_done = _corrupt(env.rng, f, 8), True
        if f is not None and env._hide_nak():
            f = _corrupt(env.rng, f, 8)
        dut.rx_flit.value = int.from_bytes(f or b"", "little")
        dut.rx_flit_valid.value = int(f is not None)
        await FallingEdge(dut.clk)
        dut.tx_take.value = 0
        dut.rx_flit_valid.value = 0
        # what the next flit is being built with (state right after the take)
        built = dict(dl=int(dut.dl_state.value), l0=int(dut.flit_phase.value) != 0,
                     normal=int(dut.flit_phase.value) == 2)
        # nop: the VIP often has nothing to send, so NOP Flits come between its Payload Flits
        if len(env.vip.tlp_source) < (1 if cfg.get("nop") or "tail" in cfg.get("recover", ()) or cfg.get("bad") else 4) and env.rng.random() >= cfg.get("nop", 0.0) and \
                len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1] < n and \
                not (cfg.get("fi2") == "update" and now != 4) and \
                not (rcv_slots and rcv_slots[0] == "tail" and env.last_pay < 12 and
                     len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1] == n - 1):
            env.vip.tlp_source.append(env.new_area())
        await ClockCycles(dut.clk, SLOT - 2)
        if env.ev["seq_tmo"] and tmo_at is None:
            tmo_at = seq_taken
        if env.to_dut_off and seq_taken >= cfg["seq_block"]:
            env.to_dut_off = False
        vip_sent = len(env.vip.sent_tlp_areas) - env.vip_sent_mark[-1]
        vip_got = len(env.vip.delivered) - env.vip_deliv_mark[-1]
        done_in = len(env.dut_out[-1]) >= vip_sent >= n and vip_got >= len(env.dut_in[-1]) >= n
        if cfg.get("rollover"):
            if env.ev["rollover"]:
                break
        elif done_in and not (rcv_slots and isinstance(rcv_slots[0], str)) and (not cfg.get("recover") or (now == 4 and int(dut.flit_phase.value) == 2 and
                                                     env.vip.tx_phase == "NORMAL")) and (not drop_at or env.epoch >= 1) and not drop_dl:
            break
    await ClockCycles(dut.clk, 10 + 60 * bool(cfg.get("stall")))
    dut._log.info("DUT events %s; VIP stats %s; checker %s", env.ev, env.vip.stats, env.chk.counts)

    # ---- checks
    roll = "rollover" in cfg.get("recover", ())
    assert not env.chk.errors, env.chk.errors[:8]
    assert not env.vip.errors, env.vip.errors
    if cfg.get("rollover"):
        # the same Payload Flit lost every time: so many replays, then the rollover
        assert env.ev["rollover"] == 1 and env.ev["replay"] == cfg["rollover"], env.ev
        # (a Selective Nak becomes a Standard Nak when the replayed flit is lost too: Nak Schedule 6)
        assert env.ev["sel_replay"] == (1 if cfg["sel"] else 0) and env.ev["timeout"] == 0, env.ev
        return
    assert int(dut.dl_state.value) == 4 and env.vip.dl == DL_ACTIVE
    assert int(dut.flit_phase.value) == 2 and env.vip.tx_phase == "NORMAL"
    assert env.ev["protocol_err"] == env.bad_acks and env.ev["rollover"] == int(roll), (env.ev, env.bad_acks)
    if roll:
        assert first == (ReplayCmd.EXPLICIT_SEQ, 1, cfg["lose"]), f"first flit after the Recovery {first}: not the replay"
    assert env.bad_acks >= 8 or not cfg.get("bad_acks")
    assert env.fi2_lost > 0 or not cfg.get("fi2")
    if "tail" in cfg.get("recover", ()):
        assert env.vip.stats["replays"] >= 1 and env.vip.stats["replay_timeouts"] == 0 and env.ev["nak_tx"] > 0, \
            (env.vip.stats, env.ev)
    if cfg.get("seq_block"):
        # one request, right after the 256th flit sent in the phase
        func.hit("flit", "dut_seq_timeout")
        assert env.ev["seq_tmo"] == 1 and tmo_at == (512 if cfg.get("gt") == 64 else 256), (env.ev, tmo_at)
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
    s = env.vip.stats
    if cfg.get("lose") and not roll:
        # Selective both ways: exactly the lost flit again, nothing received twice, no Standard Nak
        assert env.lost == {"to_dut": [cfg["lose"]], "from_dut": [cfg["lose"]]}, env.lost
        assert env.ev["replay"] == env.ev["sel_replay"] == 1 and env.chk.counts["payload_replayed"] == 1, env.ev
        assert env.ev["sel_nak"] == 1 and env.chk.counts["naks"] == env.chk.counts["sel_naks"] >= 3, env.chk.counts
        assert s["tx_replayed"] == s["sel_replays"] == s["sel_done"] == 1 and s["duplicates"] == 0, s
        assert s["rx_sel_naks"] == s["rx_naks"] >= 3 and s["stored"] > 0, s
    elif cfg.get("third"):
        assert env.thirds > 8, env.thirds
    elif cfg.get("sel"):
        need = dict(sel_nak=env.ev["sel_nak"], sel_replay=env.ev["sel_replay"], done=s["sel_done"],
                    vip_sel=s["sel_replays"], stored=s["stored"])
        if cfg.get("wrap"):
            need |= dict(std=env.ev["replay"] - env.ev["sel_replay"], vip_std=s["replays"] - s["sel_replays"])
        if cfg.get("vip_depth"):
            need |= dict(overflows=s["overflows"])
        assert min(need.values()) >= 2, f"{need}: {env.ev} {s}"
    else:
        assert env.ev["sel_replay"] == 0, env.ev
    if cfg.get("rate"):
        assert env.ev["replay"] > 0 and env.ev["nak_tx"] > 0 and env.vip.stats["replays"] > 0, (env.ev, env.vip.stats)
    else:
        assert env.ev["replay"] == 0 or blackout_at or drop_at or cfg.get("lose") or "tail" in cfg.get("recover", ()) or roll
    if cfg.get("bad"):
        assert bad_done and (env.ev["nak_tx"] > 0) == (cfg["bad"] == "payload"), env.ev
    if blackout_at:
        assert env.ev["timeout"] > 0 and env.vip.stats["replay_timeouts"] > 0, (env.ev, env.vip.stats)


CASES = {
    "wrap_clean": dict(flits=2200, wrap=2, max_slots=12_000),
    "wrap_errors": dict(flits=1100, wrap=1, rate=0.04, max_slots=12_000),
    "timeout": dict(flits=300, blackout=200, blackout_len=96, max_slots=6_000, rto=64),
    "link_drop": dict(flits=300, drop=250, max_slots=6_000),
    "link_drop_init": dict(flits=60, drop_dl=[1, 2, 3, 2, 3], max_slots=3_000),      # Feature, FC_INIT1, FC_INIT2
    "tail_lost": dict(flits=60, recover=["tail"], delay=5, max_slots=4_000),
    "bad_nop": dict(flits=60, bad="nop", recover=["bad"], max_slots=3_000),
    "bad_nop_64g": dict(flits=60, bad="nop", recover=["bad"], gt=64, max_slots=3_000),
    "bad_last": dict(flits=60, bad="payload", recover=["bad"], max_slots=3_000),
    "bad_acks": dict(flits=900, bad_acks=1, max_slots=6_000),
    "fi2_update": dict(flits=40, fi2="update", max_slots=2_000),
    "fi2_tlp": dict(flits=40, fi2="tlp", max_slots=2_000),
    "recovery": dict(flits=400, recover=[120, 260, 270, 420], max_slots=6_000),
    "recovery_errors": dict(flits=600, rate=0.04, recover=[150, 300, 450], max_slots=8_000),
    "seq_timeout": dict(flits=100, seq_block=300, max_slots=4_000),
    "seq_timeout_64g": dict(flits=100, seq_block=560, max_slots=4_000, gt=64),
    "sel_one": dict(flits=120, lose=50, sel=1.0, gt=64, delay=6, max_slots=3_000),
    "sel_nop": dict(flits=120, lose=50, sel=1.0, gt=64, delay=6, nop=0.5, max_slots=3_000),
    "sel_errors": dict(flits=1100, wrap=1, rate=0.03, sel=0.7, gt=64, delay=4, max_slots=12_000),
    "sel_errors_32g": dict(flits=500, rate=0.05, sel=0.7, gt=32, max_slots=12_000),
    "sel_stall": dict(flits=2500, rate=0.03, sel=0.7, gt=64, delay=5, stall=0.03, vip_depth=4, vip_depth2=16, depth=4, max_slots=30_000),
    "sel_third": dict(flits=900, sel=1.0, gt=64, delay=11, third=60, max_slots=6_000),
    "sel_third_lossy": dict(flits=900, rate=0.12, sel=1.0, gt=64, delay=12, third=60, max_slots=20_000),
    "sel_recovery": dict(flits=600, rate=0.03, sel=0.8, gt=64, delay=5, recover=[150, 300, 450, 600], max_slots=8_000),
    "sel_drop": dict(flits=900, rate=0.03, sel=0.8, gt=64, delay=5, drop=250, max_slots=15_000),
    "sel_rollover": dict(flits=300, lose=50, lose_way="from_dut", always=True, sel=1.0, gt=32, rollover=4,
                         max_slots=3_000),
    "sel_rollover_64g": dict(flits=300, lose=50, lose_way="from_dut", always=True, sel=1.0, gt=64, rollover=7,
                             max_slots=3_000),
    "std_rollover_64g": dict(flits=300, lose=50, lose_way="from_dut", always=True, sel=0.0, gt=64, rollover=7,
                             max_slots=3_000),
    "rollover_replay": dict(flits=200, lose=50, lose_way="from_dut", always=True, delay=6, recover=["rollover"], max_slots=4_000),
    "rollover_replay_64g": dict(flits=200, lose=50, lose_way="from_dut", always=True, delay=6, gt=64, recover=["rollover"],
                                max_slots=4_000),
    "std_rollover": dict(flits=300, lose=50, lose_way="from_dut", always=True, sel=0.0, rollover=3, max_slots=3_000),
}


@pytest.mark.parametrize("name", list(CASES))
def test_flit_dll(name):
    c = dict(CASES[name], seed=int(os.environ.get("SEED", "3")) * 100 + len(name))
    rto, rxd = c.get("rto", 1500), c.get("depth", 16)
    run_cocotb(filelist="dv/test/flit_dll/tb.f", toplevel="tb_flit_dll", test_module="dv.test.flit_dll.test_flit_dll",
               parameters={"DEPTH": 16, "REPLAY_TIMEOUT": rto, "RX_DEPTH": rxd},
               build_name=f"tb_flit_dll_rto{rto}_rx{rxd}",
               extra_env={"FLIT_DLL_CFG": json.dumps(c)}, expect_tests=1)
