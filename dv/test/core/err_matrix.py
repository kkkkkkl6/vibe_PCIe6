"""Error matrix of the Endpoint core over the link (docs/design/err_arch.md §3, §4).

Each error is really made on the link by the VIP. For each one and each setting of the registers: the AER registers,
Device Status and the logged header are read over the link and compared with refmodel/aer.py (Figure 6-2), and the
Root Complex must receive exactly the message the model asks for, from the Endpoint's Requester ID.
"""

from __future__ import annotations

from cocotb.triggers import ClockCycles, RisingEdge

from dv.vip.link.lane import DEC_TX
from dv.vip.tl.rc import CPL_SC, CPL_UR, Request
from refmodel import fields
from refmodel import flit as flitmodel
from refmodel import tlp as tlpmod
from refmodel.aer import ANFE, Aer
from refmodel.fields_gen import ReplayCmd

AER_CAP = 0x100
CODES = {0x30: "COR", 0x31: "NONFATAL", 0x33: "FATAL"}
ALL = dict(cere=True, nere=True, fere=True, urre=True)
# settings: enables, bits masked ("e": the error itself), severity changed, Advisory Non-Fatal masked
SETTINGS = {
    "all_off": dict(en={}),
    "report": dict(en=ALL, anfe=False),
    "masked": dict(en=ALL, anfe=False, mask=True),
    "other_severity": dict(en=ALL, anfe=False, swap=True),
    "serr_only": dict(en=dict(serr=True), anfe=False),
}


def _ep(t: tlpmod.Tlp) -> bytes:
    b = bytearray(t.to_bytes())
    b[6] |= 0x80                                   # EP: byte 6 bit 7
    return bytes(b)


def _dws(b: bytes) -> list[int]:
    d0 = fields.unpack("tlp_dw0", b[:4])
    n = fields.tlp_type_info(d0["tlp_type"])["hdr_dw"] + tlpmod.ohc_dw(d0["ohc"])
    return [int.from_bytes(b[4 * i:4 * i + 4], "big") for i in range(n)]


class ErrMatrix:
    def __init__(self, test) -> None:
        self.t, self.rc, self.fl = test, test.rc, test.fl
        self.results: dict[str, list] = {}
        self.uncorrupted = (self.fl.tx_corrupt, self.fl.rx_corrupt)

    # ---- errors made by one TLP: (bytes, uncorrectable status bit, advisory case, completion status expected)
    def tlp_errors(self) -> dict:
        rc, rid = self.rc, self.rc.cfg.rid
        bar2 = rc.enum["bars"][1]
        last = max(rc.enum["bars"], key=lambda b: b["base"] * (not b["is64"]))         # the highest 32-bit BAR
        base, end, mps = bar2["base"], last["base"] + last["size"], rc.enum["mps"]
        fn1 = (rc.cfg.ep_bus << 8) | 1
        return {
            "malformed_payload": (tlpmod.mem_write(base, bytes(mps + 64), requester_id=rid).to_bytes(), 18, False, None),
            "malformed_msg_tc": (tlpmod.message(0x00, route=3, requester_id=rid, tc=1).to_bytes(), 18, False, None),
            "ur_write": (tlpmod.mem_write(end, bytes(8), requester_id=rid).to_bytes(), 20, False, None),
            "ur_write64": (tlpmod.mem_write(0x77_0000_0000, bytes(8), requester_id=rid, first_be=0xE,
                                            last_be=0x7).to_bytes(), 20, False, None),
            "ur_msg": (tlpmod.message(0x7E, route=4, requester_id=rid, dw2=0x1234, dw3=0xABCD).to_bytes(), 20, False, None),
            # Reserved Types of FC Type PR and CPL, 3 DW without data (Table 2-5, §2.2.1.2)
            "ur_rsvd_type": (bytes([0x08, 0, 0, 0]) + bytes(range(1, 9)), 20, False, None),
            "unexp_rsvd_type": (bytes([0x0C, 0, 0, 0]) + bytes(range(1, 9)), 16, True, None),
            "ur_read": ("mrd", end, 20, True, CPL_UR),
            "ur_cfg_fn1": ("cfgrd", (fn1, 0), 20, True, CPL_UR),
            "poisoned_write": (_ep(tlpmod.mem_write(base + 0x40, bytes(16), requester_id=rid)), 12, False, None),
            "poisoned_cfgwr": ("cfgwr_ep", ((rc.cfg.ep_bus << 8), 0x3C >> 2), 12, False, CPL_UR),
        }

    # ---- sequences on the Root Complex
    def _program(self, m: Aer):
        rc = self.rc
        yield rc.cfg_wr(AER_CAP + 0x08, m.unc_mask)
        yield rc.cfg_wr(AER_CAP + 0x0C, m.unc_severity)
        yield rc.cfg_wr(AER_CAP + 0x14, m.cor_mask)
        old = (yield rc.cfg_rd(0x58)).dw & 0xF0          # Max_Payload_Size is in the same byte
        yield rc.cfg_wr(0x58, old | m.cere | m.nere << 1 | m.fere << 2 | m.urre << 3, be=0x1)
        yield rc.cfg_wr(0x04, 0x6 | m.serr << 8, be=0x3)

    def _compare(self, m: Aer, what: str):
        rc = self.rc
        rd = {}
        for name, off in (("unc", 0x104), ("cor", 0x110), ("dev", 0x58), ("ctl", 0x118)):
            rd[name] = (yield rc.cfg_rd(off)).dw
        assert rd["unc"] == m.unc_status, f"{what}: Uncorrectable Error Status {rd['unc']:08x}, model {m.unc_status:08x}"
        assert rd["cor"] == m.cor_status, f"{what}: Correctable Error Status {rd['cor']:08x}, model {m.cor_status:08x}"
        assert rd["dev"] >> 16 & 0xF == m.dev_status, f"{what}: Device Status {rd['dev']:08x}, model {m.dev_status:x}"
        assert rd["ctl"] & 0x1F == m.fep, f"{what}: First Error Pointer {rd['ctl'] & 0x1F}, model {m.fep}"
        if m.fep_valid:
            assert rd["ctl"] >> 18 & 1 and rd["ctl"] >> 19 & 0x1F == len(m.header), f"{what}: {rd['ctl']:08x}"
            log = []
            for i in range(len(m.header)):
                log.append((yield rc.cfg_rd(0x11C + 4 * i if i < 4 else 0x138 + 4 * (i - 4))).dw)
            assert log == m.header, f"{what}: header log {[hex(x) for x in log]}, sent {[hex(x) for x in m.header]}"
        # software clears everything it found
        yield rc.cfg_wr(0x104, rd["unc"])
        yield rc.cfg_wr(0x110, rd["cor"])
        yield rc.cfg_wr(0x58, 0xF << 16, be=0x4)
        m.clear(rd["unc"], rd["cor"], 0xF)
        for off, v in ((0x104, 0), (0x110, 0)):
            r = yield rc.cfg_rd(off)
            assert r.dw == v, f"{what}: {off:03x}h not cleared: {r.dw:08x}"

    @staticmethod
    def _model(s: dict, bit: int, cor: bool) -> Aer:
        m = Aer(**s["en"])
        if not s.get("anfe", True):
            m.cor_mask &= ~(1 << ANFE)
        if s.get("mask"):
            if cor:
                m.cor_mask |= 1 << bit
            else:
                m.unc_mask |= 1 << bit
        if s.get("swap"):
            m.unc_severity ^= 1 << bit
        return m

    def _tlp_case(self, name: str, spec: tuple, m: Aer):
        rc = self.rc
        yield from self._program(m)
        if isinstance(spec[0], bytes):
            raw, bit, adv, _ = spec
            rc.tl.send(raw)
            self.expect = m.error(bit, adv, _dws(raw))
        else:
            kind, addr, bit, adv, st = spec
            n0 = len(rc.tl.queued_log)
            if kind == "cfgwr_ep":                      # the same request, poisoned on its way into the queue
                send = rc.tl.send
                rc.tl.send = lambda t: send(_ep(t))
                r = rc.issue(Request("cfgwr", addr, data=b"\x5a\0\0\0", first_be=0x1))
                rc.tl.send = send
            else:
                r = rc.issue(Request(kind, addr))
            raw = rc.tl.queued_log[n0]
            self.expect = m.error(bit, adv, _dws(raw))
            yield r
            assert r.status == st, f"{name}: completion status {r.status}, expected {st}"
        r = yield rc.cfg_rd(0x3C)                      # Non-Posted: processed after the bad TLP
        assert r.status == CPL_SC and r.dw & 0xFF == 0, f"{name}: Interrupt Line {r.dw:08x} (a poisoned write was done)"

    # ---- errors of completions: the application reads host memory
    async def _cpl_error(self, kind: str, m: Aer, bit: int) -> None:
        t, rc, app = self.t, self.rc, self.t.app
        await t._run_seq(self._program(m), 400_000)
        seen: list[bytes] = []

        def hook(b: bytes) -> bytes | None:
            b = bytearray(b)
            if kind == "poisoned_cpl":
                b[6] |= 0x80
            elif kind == "cpl_wrong_tag":                       # Tag bit 0 (byte 7)
                b[7] ^= 1
            elif kind == "cpl_wrong_tc":
                b[1] ^= 0x20
            seen.append(bytes(b))
            return None if kind == "cpl_timeout" else bytes(b)
        rc.cpl_hook = hook
        n_to = len(app.timeouts)
        r = app.read(0x40_0100, 4, tag=0x42)
        await self._until(lambda: seen, kind)
        rc.cpl_hook = None
        if kind == "poisoned_cpl":                              # passed on with ep = 1
            await self._until(lambda: r["status"] == 0, kind)
            assert r["poisoned"] and len(r["data"]) == 16, r
        elif kind == "cpl_timeout":
            r2 = await t._pending_bit()
            assert r2, "Transactions Pending is 0 with a read outstanding"
            await self._until(lambda: len(app.timeouts) > n_to, kind)
            assert app.timeouts[-1] == 0x42 and not app.reads
        else:                                                   # dropped; the right one still completes the read
            await ClockCycles(t.dut.pclk, 600)
            assert r["status"] is None, f"{kind}: a completion that does not match reached the application"
            good = bytearray(seen[0])
            good[7] ^= kind == "cpl_wrong_tag"
            good[1] ^= 0x20 * (kind == "cpl_wrong_tc")
            rc.tl.send(bytes(good))
            await self._until(lambda: r["status"] == 0, kind)
        assert not await t._pending_bit(), "Transactions Pending is 1 with nothing outstanding"
        if kind == "cpl_timeout":
            self.expect = m.error(bit)
        else:
            self.expect = m.error(bit, True, _dws(seen[0]))

    # ---- errors of the link: made by changing flits
    def _edit_flits(self, fn, count: int = 1):
        """fn(dlp) -> changed DLP fields or None, for the next `count` flits it accepts."""
        left = [count]

        def edit(f: bytes, info: dict):
            if not left[0]:
                return None
            chk = flitmodel.check(f)
            d = fn(dict(chk.dlp))
            if d is None:
                return None
            left[0] -= 1
            return flitmodel.build(chk.tlp_bytes, d)
        self.fl.tx_corrupt = edit
        return left

    async def _link_error(self, kind: str) -> None:
        t, dut = self.t, self.t.dut
        n0 = dict(t.ev)
        if kind == "dl_protocol":                       # an Ack for a flit that was never sent (§4.2.3.4.2.1.3)
            def bad_ack(d):
                if d["replay_cmd"] != ReplayCmd.ACK:
                    return None
                d["seq_num"] = (d["seq_num"] + 300) % 1023 + 1
                return d
            left = self._edit_flits(bad_ack)
            await self._until(lambda: not left[0] and t.ev["protocol_err"] > n0["protocol_err"], kind)
        elif kind == "fc_protocol":                     # an UpdateFC with another scale than InitFC (§2.6.1)
            def bad_scale(d):
                v = d["dllp_payload"]
                if d["dllp_payload_type"] or v >> 28 not in (0x8, 0x9, 0xA):
                    return None
                fc = fields.unpack("dllp_fc", v)
                if not fc["hdr_scale"]:
                    return None                         # an infinite type
                fc["hdr_scale"] ^= 3
                d["dllp_payload"] = fields.pack("dllp_fc", fc)
                return d
            left = self._edit_flits(bad_scale)
            await self._until(lambda: not left[0] and t.ev["fc_err"] > n0["fc_err"], kind)
        else:                                           # the DUT needs an unacknowledged Payload Flit
            bad = lambda f: bytes(x ^ 0x5A if i < 8 else x for i, x in enumerate(f))  # noqa: E731
            r = self.rc.cfg_rd(0x00)
            self.rc.issue(r)
            if kind == "rollover":                      # its replays never arrive, the Naks do
                self.fl.rx_corrupt = lambda f: bad(f) if flitmodel.check(f).dlp["flit_usage"] == 1 else None
                await self._until(lambda: t.ev["rollover"] > n0["rollover"], kind)
            else:
                # from the DUT's first Payload Flit on, nothing gets through in either direction: no Ack and no Nak,
                # so only the Replay Timer can start the replay (Replay Schedule Rule 0)
                def cut(f):
                    if self.fl.tx_corrupt is None and flitmodel.check(f).dlp["flit_usage"] != 1:
                        return None
                    self.fl.tx_corrupt = lambda g, info: bad(g)
                    return bad(f)
                self.fl.tx_corrupt, self.fl.rx_corrupt = None, cut
                await self._until(lambda: t.ev["replay"] > n0["replay"], kind)
            self.fl.tx_corrupt, self.fl.rx_corrupt = self.uncorrupted
            await self._until(lambda: r.done, f"{kind}: read after it")
        self.fl.tx_corrupt, self.fl.rx_corrupt = self.uncorrupted

    async def _until(self, cond, what: str) -> None:
        for _ in range(4000):
            await ClockCycles(self.t.dut.pclk, 20)
            if cond():
                return
        raise AssertionError(f"{what}: did not happen; events {self.t.ev}")

    # ---- one entry of the matrix
    async def _entry(self, name: str, setting: str, m: Aer, make) -> None:
        self.rc.messages.clear()
        await make()
        await ClockCycles(self.t.dut.pclk, 600)         # the message crosses the link
        got = [CODES.get(c, hex(c)) for c, _ in self.rc.messages]
        assert got == ([self.expect] if self.expect else []), f"{name}, {setting}: messages {got}, model {self.expect}"
        assert all(rid == self.rc.ep_id for _, rid in self.rc.messages), self.rc.messages
        await self.t._run_seq(self._compare(m, f"{name}, {setting}"), 400_000)
        self.results.setdefault(name, []).append(self.expect)

    async def _symbol_error(self) -> None:
        """One flipped bit in a Symbol inside a flit at 2.5 GT/s in L0 (an invalid code): in Flit Mode the bad Symbol goes to the FEC, which corrects it; it
        is a reported Receiver Error in Non-Flit Mode only (§4.2.1.1.3). No status, no Message, no Recovery."""
        t, rc = self.t, self.rc
        await t._run_seq(self._program(Aer(cor_mask=0x31C0, cere=True)), 400_000)
        rc.messages.clear()
        vip = t.env.vip.partner
        rec, cerr, flips = vip.stats["recoveries"], 0, 0

        def flip(kind, pos, lane, code, rd):
            """Inside a flit, away from its ends, and only a bit that makes an invalid code of the Symbol."""
            nonlocal flips, armed
            if not armed or kind != "DATA" or not 8 <= pos < 56:
                return 0
            bad = [k for k in range(10) if (code ^ 1 << k, 1) not in DEC_TX and (code ^ 1 << k, -1) not in DEC_TX]
            if not bad:
                return 0
            armed, flips = False, flips + 1
            return 1 << t.rng.choice(bad)
        armed = False
        vip.sym_error = flip
        for _ in range(16):
            armed = True
            for _ in range(400):
                await RisingEdge(t.dut.pclk)
                cerr += int(t.dut.u_link.u_mac.rx_code_err.value)
        vip.sym_error = None
        assert flips == 16 and cerr >= 16, (flips, cerr)
        got = []

        def seq():
            got.append((yield rc.cfg_rd(0x110)).dw)
            got.append((yield rc.cfg_rd(0x58)).dw >> 16 & 0xF)
        await t._run_seq(seq(), 400_000)
        assert got == [0, 0] and not rc.messages and vip.stats["recoveries"] == rec, (got, rc.messages)

    async def run(self, part: str) -> None:
        if part == "link":
            await self._symbol_error()
        for name, spec in self.tlp_errors().items() if part == "tlp" else ():
            for sname, s in SETTINGS.items():
                bit = spec[1] if isinstance(spec[0], bytes) else spec[2]
                m = self._model(s, bit, False)
                await self._entry(name, sname, m, lambda: self.t._run_seq(self._tlp_case(name, spec, m), 400_000))
        for name, bit, cor in (("dl_protocol", 4, False), ("fc_protocol", 13, False), ("rollover", 8, True),
                               ("replay_timeout", 12, True)) if part == "link" else ():
            for sname in ("report", "masked") if cor else SETTINGS:
                m = self._model(SETTINGS[sname], bit, cor)

                async def make():
                    await self.t._run_seq(self._program(m), 400_000)
                    await self._link_error(name)
                    self.expect = m.correctable(bit) if cor else m.error(bit)
                await self._entry(name, sname, m, make)
        for name, bit in (("cpl_wrong_tag", 16), ("cpl_wrong_tc", 16), ("poisoned_cpl", 12), ("cpl_timeout", 14)) \
                if part == "cpl" else ():
            for sname in SETTINGS if name != "cpl_timeout" else ("report", "masked", "other_severity"):
                m = self._model(SETTINGS[sname], bit, False)
                await self._entry(name, sname, m, lambda: self._cpl_error(name, m, bit))
        # back to the defaults for the traffic that follows
        await self.t._run_seq(self._program(Aer()), 400_000)
        self.rc.messages.clear()


class FatalCase:
    """Receiver Error at 64 GT/s, then Receiver Overflow with the header of nothing logged, then a Hot Reset: the AER
    registers are sticky (§7.4), Device Status is not."""

    def __init__(self, test) -> None:
        self.t, self.rc = test, test.rc
        self.m = ErrMatrix(test)

    async def _read(self, *offs) -> list[int]:
        out = []

        def gen():
            for o in offs:
                out.append((yield self.rc.cfg_rd(o)).dw)
        await self.t._run_seq(gen(), 400_000)
        return out

    async def run(self) -> None:
        t, rc, dut = self.t, self.rc, self.t.dut
        # ---- Receiver Error: only this correctable error is unmasked, so the message can only be for it
        m = Aer(cor_mask=0x31C0, cere=True)
        await t._run_seq(self.m._program(m), 400_000)
        await self._quiet()
        rc.messages.clear()
        wires = t.env.channel.wire_ba                              # towards the DUT, longer than an Ordered Set interval
        for w in wires:
            w.ber = 0.2
        await ClockCycles(dut.pclk, 3000)
        for w in wires:
            w.ber = 0.0
        await self._quiet()
        await ClockCycles(dut.pclk, 3000)
        cor, dev = await self._read(0x110, 0x58)
        assert cor & 1 and dev >> 16 & 1, f"Receiver Error not logged: {cor:08x} {dev:08x}"
        got = [CODES[c] for c, _ in rc.messages]
        assert got and set(got) == {"COR"}, f"Receiver Error: messages {got}"
        unc, = await self._read(0x104)

        def clear():
            yield rc.cfg_wr(0x110, cor)
            yield rc.cfg_wr(0x104, unc)
            yield rc.cfg_wr(0x58, 0xF << 16, be=0x4)
        await t._run_seq(clear(), 400_000)
        # ---- Receiver Overflow: Posted writes without credits while the application takes nothing
        await t._run_seq(self.m._program(Aer(fere=True, unc_mask=1 << 12)), 400_000)
        rc.messages.clear()
        t.app.ready_prob = 0.0
        rc.tl.break_credits = True
        base = rc.enum["bars"][1]["base"]
        n0 = t.ev["rx_overflow"]
        for _ in range(60):
            rc.tl.send(tlpmod.mem_write(base, bytes(4), requester_id=rc.cfg.rid))
            await ClockCycles(dut.pclk, 40)
            if t.ev["rx_overflow"] > n0:
                break
        rc.tl.break_credits = False
        assert t.ev["rx_overflow"] > n0, "no Receiver Overflow"
        t.app.ready_prob = 1.0
        await ClockCycles(dut.pclk, 3000)
        assert "FATAL" in [CODES[c] for c, _ in rc.messages], rc.messages
        rd = await self._read(0x104, 0x108, 0x118, 0x58)
        assert rd[0] >> 17 & 1 and rd[1] == 1 << 12 and rd[2] & 0x1F == 17 and rd[3] >> 18 & 1, [hex(x) for x in rd]
        assert rd[2] >> 19 & 0x1F == 0, "this error has no header"
        # ---- Hot Reset
        await t._hot_reset()
        after = await self._read(0x104, 0x108, 0x118, 0x58)
        assert after[:3] == rd[:3], f"sticky registers changed in Hot Reset: {[hex(x) for x in after]}"
        assert after[3] >> 16 & 0xF == 0, f"Device Status after Hot Reset: {after[3]:08x}"
        await t._run_seq(clear_all(rc), 400_000)
        assert (await self._read(0x104, 0x118)) == [0, rd[2] & ~0x1F | 1], "not cleared"
        rc.messages.clear()

    async def _quiet(self) -> None:
        """L0 on both ends and the flit layers in normal operation."""
        t = self.t
        for _ in range(4000):
            await ClockCycles(t.dut.pclk, 20)
            if int(t.dut.ltssm_state.value) == 10 and t.env.vip.partner.in_l0 and t.fl.tx_phase == "NORMAL":
                return
        raise AssertionError("the Link did not come back")


def clear_all(rc):
    yield rc.cfg_wr(0x104, 0xFFFFFFFF)
    yield rc.cfg_wr(0x110, 0xFFFFFFFF)
    yield rc.cfg_wr(0x108, 0)
