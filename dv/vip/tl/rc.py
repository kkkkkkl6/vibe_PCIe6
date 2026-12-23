"""VIP Root Complex: the requester side used to test an Endpoint.

  * Config and memory requests with tag allocation, completion matching and the completion checks
    the Requester can make (Requester ID, Completer ID, status, Byte Count / Lower Address / length).
  * Sequences are Python generators: they yield a Request and get it back once it has completed, so
    the same sequence runs in a plain Python loop (VIP vs VIP) and inside a cocotb test.
  * enumerate_ep(): what system software does at boot (IDs, Header Type, capability list walk, the
    PCI Express Capability, BAR sizing and assignment, Memory Space / Bus Master Enable).
  * random_rw(): random reads and writes to the Endpoint's BARs with a scoreboard (a shadow copy of
    what was written). A write never overlaps a read still in flight, so a read result does not
    depend on how Posted writes passed it (§2.4.1).
  * Requests from the Endpoint (DMA) are served from host memory.
  * Messages from the Endpoint are checked for their format (§2.2.8.1, §2.2.8.3) and kept in `messages`.
"""

from __future__ import annotations

import logging
import random
from collections import deque
from dataclasses import dataclass, field

from dv.cov import func
from refmodel import fields
from refmodel import tlp as tlpmod
from dv.vip.tl.completer import Memory, read_completions, read_span, write_request
from dv.vip.tl.tl import TransactionLayer, fc_class

CPL_SC, CPL_UR, CPL_RRS, CPL_CA = 0, 1, 2, 4
CAP_PM, CAP_PCIE, CAP_MSI, CAP_MSIX = 0x01, 0x10, 0x05, 0x11


def c_seg(rc: "RootComplex") -> int:
    return rc.cfg.segment


def bdf(bus: int, dev: int = 0, fn: int = 0) -> int:
    return (bus << 8) | (dev << 3) | fn


@dataclass
class Request:
    kind: str                      # "cfgrd", "cfgwr", "mrd", "mwr"
    addr: int = 0                  # memory address, or (bdf, register number) for config
    length_dw: int = 1
    data: bytes = b""              # write data / read result
    first_be: int = 0xF
    last_be: int = 0
    tag: int = -1
    status: int | None = None      # completion status once done
    done: bool = False
    issued: bool = False
    issued_at: int = 0
    expect: bytes | None = None    # scoreboard: expected read data
    cpls: int = 0
    req_seg: int | None = None     # Requester Segment sent with a memory read
    span: tuple[int, int] = (0, 0)  # (first byte, byte count) for reads

    @property
    def dw(self) -> int:
        return int.from_bytes(self.data[:4], "little") if self.data else 0


@dataclass
class RcConfig:
    rid: int = 0x0000              # Root Port's Requester ID
    ep_bus: int = 1                # bus number given to the Endpoint
    segment: int = 0x5A            # Segment of the hierarchy, given with every Configuration Write (§2.2.6.2)
    max_tags: int = 64
    mem64_base: int = 0x1_0000_0000
    mem32_base: int = 0x8000_0000
    mps: int = 512                 # programmed into the Endpoint if it supports it
    mrrs: int = 512
    timeout: int = 20000           # ticks before a request is declared lost


class RootComplex:
    def __init__(self, tl: TransactionLayer, cfg: RcConfig | None = None, name: str = "rc") -> None:
        self.tl = tl
        self.cfg = cfg or RcConfig()
        self.log = logging.getLogger(f"vip.{name}")
        self.errors: list[str] = []
        self.host = Memory()
        self.free_tags = deque(range(self.cfg.max_tags))
        self.outstanding: dict[int, Request] = {}
        self.ep_id: int | None = None          # Completer ID expected (after the first CfgWr)
        self.now = 0
        self.seqs: list = []                   # running sequences: [generator, waiting Request | None]
        self.stats = dict(cfgrd=0, cfgwr=0, mrd=0, mwr=0, cpl=0, ep_req=0, ep_mwr=0, ur=0)
        self.enum: dict = {}
        self.msi_ranges: list[tuple[int, int]] = []       # (address, bytes) of interrupt messages (MSI, MSI-X)
        self.msi: list[tuple[int, int, int]] = []         # (address, data, writes received before it)
        self.last_msi_after = 0
        self.intx = 0                 # virtual wire INTA
        self.drs = 0                  # DRS Messages received
        self.need_drs = False         # the Endpoint supports DRS: checks its place
        self.seg_rng = random.Random(5)
        tl.cov_segment, tl.cov_mps = self.cfg.segment, self.cfg.mps // 4
        self.flit_ep = False          # the Endpoint captures its Segment: check the Completer Segment
        self.cpl_hook = None          # completion to the Endpoint -> changed one, or None: not sent (error injection)
        self.messages: list[tuple[int, int]] = []     # (Message Code, Requester ID) in order of arrival

    def _err(self, msg: str) -> None:
        self.errors.append(msg)
        self.log.warning(msg)

    # =============================================================== issuing requests
    def _tag(self) -> int | None:
        return self.free_tags.popleft() if self.free_tags else None

    def can_issue_np(self) -> bool:
        return bool(self.free_tags)

    def issue(self, r: Request) -> Request:
        c = self.cfg
        r.issued = True
        r.issued_at = self.now
        if r.kind in ("cfgrd", "cfgwr", "mrd"):
            r.tag = self._tag()
            if r.tag is None:
                raise RuntimeError("no free tag")
            self.outstanding[r.tag] = r
        if r.kind == "cfgrd":
            dest, reg = r.addr
            t = tlpmod.cfg_read(dest, reg, requester_id=c.rid, tag=r.tag, first_be=r.first_be)
        elif r.kind == "cfgwr":
            dest, reg = r.addr
            t = tlpmod.cfg_write(dest, reg, r.data, requester_id=c.rid, tag=r.tag, first_be=r.first_be,
                                 segment=c.segment)
        elif r.kind == "mrd":
            r.span = read_span(r.addr, r.length_dw, r.first_be, r.last_be)
            # some reads carry a Requester Segment: our own, or one of another hierarchy (peer-to-peer, §2.2.1.2)
            if self.flit_ep and self.seg_rng.random() < 0.3:
                r.req_seg = self.seg_rng.choice([c.segment, 0x11, 0xA5])
            t = tlpmod.mem_read(r.addr, r.length_dw, requester_id=c.rid, tag=r.tag, first_be=r.first_be,
                                last_be=r.last_be, req_seg=r.req_seg)
        elif r.kind == "mwr":
            t = tlpmod.mem_write(r.addr, r.data, requester_id=c.rid, first_be=r.first_be, last_be=r.last_be)
            r.done = True
        else:
            raise ValueError(r.kind)
        self.stats[r.kind] += 1
        if r.kind.startswith("cfg"):
            func.cfg(4 * r.addr[1], r.kind == "cfgwr")
        self.tl.send(t)
        return r

    # convenience constructors for sequences
    def cfg_rd(self, reg_byte: int, bus: int | None = None, fn: int = 0) -> Request:
        b = self.cfg.ep_bus if bus is None else bus
        return Request("cfgrd", (bdf(b, 0, fn), reg_byte >> 2))

    def cfg_wr(self, reg_byte: int, value: int, be: int = 0xF, bus: int | None = None, fn: int = 0) -> Request:
        b = self.cfg.ep_bus if bus is None else bus
        return Request("cfgwr", (bdf(b, 0, fn), reg_byte >> 2), data=value.to_bytes(4, "little"), first_be=be)

    # =============================================================== receiving
    def handle(self, t: bytes) -> None:
        d0 = fields.unpack("tlp_dw0", t[:4])
        k = fc_class(t)
        if k == "CPL":
            self._completion(t, d0)
        else:
            self._ep_request(t, d0)

    def _completion(self, t: bytes, d0: dict) -> None:
        self.stats["cpl"] += 1
        tl = tlpmod.Tlp.from_bytes(t)
        h = fields.unpack("tlp_cpl", tl.hdr)
        status, la_lo = 0, 0
        if d0["ohc"] & 1:
            a5 = fields.unpack("ohc_a5", tl.ohc[:4])
            status, la_lo = a5["cpl_status"], a5["lower_addr_lo"]
        lower = (h["lower_addr"] << 2) | la_lo
        if d0["ohc"] & 1 and self.ep_id is not None and self.flit_ep and a5["cpl_seg"] != c_seg(self):
            self._err(f"Completer Segment {a5['cpl_seg']:02x}h, expected {c_seg(self):02x}h")
        r = self.outstanding.get(h["tag"])
        if r is None:
            self._err(f"Unexpected Completion: tag {h['tag']}")
            return
        if self.flit_ep:                          # Destination Segment (§2.2.9.2)
            if d0["ohc"] & 1:
                if (a5["dsv"], a5["dest_seg"]) != ((0, 0) if r.req_seg is None else (1, r.req_seg)):
                    self._err(f"Destination Segment {a5['dest_seg']:02x}h, DSV {a5['dsv']}, request had {r.req_seg}")
            elif r.req_seg is not None and r.req_seg != self.cfg.segment:
                self._err(f"completion without OHC-A5 for a request from Segment {r.req_seg:02x}h")
        if h["dest_bdf"] != self.cfg.rid:
            self._err(f"Completion Requester ID {h['dest_bdf']:04x} != {self.cfg.rid:04x}")
        if self.ep_id is not None and h["completer_id"] != self.ep_id:
            self._err(f"Completer ID {h['completer_id']:04x} != {self.ep_id:04x}")
        r.cpls += 1
        if status != CPL_SC:
            if tl.payload:
                self._err("Completion with an error status carries data")
            r.status = status
            self._finish(r)
            return
        if r.kind in ("cfgrd", "cfgwr") and self.need_drs and not self.drs:
            self._err("a Configuration Request was completed before the DRS Message (§2.3.1, §6.22.1)")
        if r.kind == "cfgwr":
            if tl.payload:
                self._err("CfgWr completion with data")
            r.status = CPL_SC
            self._finish(r)
            return
        if not tl.payload:
            self._err(f"{r.kind} completion without data")
            r.status = CPL_SC
            self._finish(r)
            return
        if r.kind == "cfgrd":
            if len(tl.payload) != 4 or h["byte_count"] != 4 or lower != 0:
                self._err(f"CfgRd completion: length {len(tl.payload)} B, Byte Count {h['byte_count']}, "
                          f"Lower Address {lower}")
            r.data = tl.payload
            r.status = CPL_SC
            self._finish(r)
            return
        # memory read: check Lower Address / Byte Count against what is still owed
        first, total = r.span
        got = len(r.data)
        exp_bc = (total - got) & 0xFFF
        exp_la = (first + got) & 0x7F
        if h["byte_count"] != exp_bc or lower != exp_la:
            self._err(f"MRd tag {r.tag}: Byte Count {h['byte_count']} / Lower Address {lower:#x}, "
                      f"expected {exp_bc} / {exp_la:#x}")
        skip = lower & 3
        useful = min(total - got, len(tl.payload) - skip)
        r.data += tl.payload[skip:skip + useful]
        if len(r.data) >= total:
            r.status = CPL_SC
            if r.expect is not None and r.data != r.expect:
                self._err(f"MRd {r.addr:#x} len {r.length_dw}: data mismatch")
            self._finish(r)

    def _finish(self, r: Request) -> None:
        r.done = True
        self.outstanding.pop(r.tag, None)
        self.free_tags.append(r.tag)
        if r.status == CPL_UR:
            self.stats["ur"] += 1

    def _ep_request(self, t: bytes, d0: dict) -> None:
        """A request from the Endpoint (DMA) to host memory."""
        self.stats["ep_req"] += 1
        tl = tlpmod.Tlp.from_bytes(t)
        name = fields.tlp_type_info(d0["tlp_type"])["name"]
        if d0["tlp_type"] & 0x38 == 0x30:
            self._message(tl, d0)
            return
        if name not in ("MRD32", "MRD64", "MWR32", "MWR64"):
            self.log.info("Endpoint sent %s (ignored)", name)
            return
        h = fields.unpack("tlp_mem64" if name.endswith("64") else "tlp_mem32", tl.hdr)
        addr = (h["addr_hi"] << 32 | h["addr_lo"] << 2) if name.endswith("64") else h["addr"] << 2
        fbe, lbe = 0xF, 0xF if d0["length"] != 1 else 0
        if d0["ohc"] & 1:
            a1 = fields.unpack("ohc_a1", tl.ohc[:4])
            fbe, lbe = a1["first_be"], a1["last_be"]
        if name.startswith("MWR"):
            if any(a <= addr < a + n for a, n in self.msi_ranges):
                # §7.7.1.5: a DWORD write with all bytes enabled
                if d0["length"] != 1 or fbe != 0xF or lbe or h["ep"]:
                    self._err(f"interrupt message to {addr:#x}: length {d0['length']}, byte enables {fbe:x} / {lbe:x}")
                self.last_msi_after = self.stats["ep_mwr"]
                self.msi.append((addr, int.from_bytes(tl.payload, "little"), self.last_msi_after))
                return
            self.stats["ep_mwr"] += 1
            write_request(self.host, addr, tl.payload, fbe, lbe)
            return
        n = d0["length"] or 1024
        for c in read_completions(self.host, addr, n, fbe, lbe, mps=self.cfg.mps):
            # TC and Attr are those of the request (§2.2.9)
            t = tlpmod.completion(self.cfg.rid, h["requester_id"], h["tag"], c["byte_count"], c["lower_addr"],
                                  c["data"], tc=d0["tc"], attr=d0["attr"]).to_bytes()
            if self.cpl_hook is not None:
                t = self.cpl_hook(t)
            if t is not None:
                self.tl.send(t)

    # Message Code -> routing r[2:0] of the messages an Endpoint may send here (Tables 2-21, 2-24)
    # Power management: PM_PME, PME_TO_Ack (Table 2-23)
    MSG_ROUTE = {0x18: 0, 0x1B: 5, 0x30: 0, 0x31: 0, 0x33: 0, 0x20: 4, 0x24: 4}

    def _message(self, tl, d0: dict) -> None:
        h = fields.unpack("tlp_msg", tl.hdr)
        code = h["msg_code"]
        if code == 0x7F and h["msg_dw2"] & 0xFFFF == 0x0001 and h["msg_dw3"] >> 24 == 0x08:
            # Device Readiness Status (§2.2.8.6.2, Figure 2-52): Msg, local, TC0, no Attributes
            if d0["tlp_type"] != 0x34 or d0["tc"] or d0["attr"] or d0["length"] or h["ep"] or h["msg_dw2"] >> 16 \
                    or h["msg_dw3"] & 0xFFFFFF:
                self._err(f"DRS Message with wrong fields: {h}")
            if self.need_drs and self.stats["ep_req"] + self.stats["cpl"] != 1 and self.drs == 0:
                self._err("the DRS Message is not the first TLP after DL_Up")
            self.drs += 1
            return
        if code not in self.MSG_ROUTE:
            self._err(f"unexpected Message, code {code:02x}h")
        elif d0["tlp_type"] != 0x30 | self.MSG_ROUTE[code]:
            self._err(f"Message {code:02x}h with Type {d0['tlp_type']:02x}h")
        # OHC-C with the Requester Segment in every Message once it is captured (§2.2.1.2)
        if self.flit_ep:
            c = fields.unpack("ohc_c", tl.ohc[:4]) if d0["ohc"] == 0b00100 else None
            want = dict(req_seg=self.cfg.segment, pr_sent_counter=0, stream_id=0, sub_stream=7, rsv=1, k=0, t=0)
            if c is None or any(c[k] != v for k, v in want.items()):
                self._err(f"Message {code:02x}h: OHC {d0['ohc']:05b} {c}, expected the Requester Segment")
        if d0["tc"] or d0["length"] or d0["attr"] or (d0["ohc"] and not self.flit_ep) or h["ep"] or h["msg_dw2"] or h["msg_dw3"] or tl.payload:
            self._err(f"Message {code:02x}h: a field that must be 0 is not: {h}")
        if self.ep_id is not None and h["requester_id"] != self.ep_id:
            self._err(f"Message Requester ID {h['requester_id']:04x} != {self.ep_id:04x}")
        if code in (0x20, 0x24):
            if self.intx == (code == 0x20):
                self._err(f"Message {code:02x}h does not change the state of INTA")
            self.intx = int(code == 0x20)
        self.messages.append((code, h["requester_id"]))

    # =============================================================== running sequences
    def start(self, gen) -> None:
        self.seqs.append([gen, None, False])
        self._advance(self.seqs[-1], None)

    def _advance(self, s, value) -> None:
        """Resume a sequence. It yields a Request (issued here if it is not yet), or None to wait one
        tick; it gets the finished Request back."""
        try:
            req = s[0].send(value)
            if isinstance(req, Request) and not req.issued:
                self.issue(req)
            s[1] = req
        except StopIteration:
            s[2] = True

    @property
    def busy(self) -> bool:
        return any(not s[2] for s in self.seqs)

    def tick(self) -> None:
        """Once per flit (or per clock): take received TLPs, resume sequences, check timeouts."""
        self.now += 1
        for t in self.tl.service():
            self.handle(t)
        for s in self.seqs:
            if s[2]:
                continue
            req = s[1]
            if req is None or req.done:
                self._advance(s, req)
        for r in list(self.outstanding.values()):
            if self.now - r.issued_at > self.cfg.timeout:
                self._err(f"{r.kind} tag {r.tag} timed out")
                r.status = -1
                self._finish(r)
        self.seqs = [s for s in self.seqs if not s[2]]

    # =============================================================== enumeration
    def enumerate_ep(self):
        """Generator: enumerate the Endpoint at bus ep_bus. Results in self.enum."""
        self.enum = e = {}       # a new enumeration starts from nothing (e.g. after a Hot Reset)
        self.intx = 0            # DL_Down takes the virtual wires back (§2.2.8.1)
        self.ep_id = None        # not known until the first CfgWr (again after a reset of the Endpoint)
        r = yield self.cfg_rd(0x00)
        if r.status != CPL_SC:
            self._err(f"CfgRd of Vendor ID failed, status {r.status}")
            return
        e["vid"], e["did"] = r.dw & 0xFFFF, r.dw >> 16
        if e["vid"] == 0xFFFF:
            self._err("no device")
            return
        # assign the bus number: Type 0 Configuration Writes carry it, the Function captures it
        r = yield self.cfg_rd(0x08)
        e["rev"], e["class"] = r.dw & 0xFF, r.dw >> 8
        r = yield self.cfg_rd(0x0C)
        e["hdr_type"] = (r.dw >> 16) & 0x7F
        e["multi_fn"] = bool(r.dw >> 23 & 1)
        if e["hdr_type"] != 0:
            self._err(f"Header Type {e['hdr_type']} is not a Type 0 header")
        yield self.cfg_wr(0x0C, 0x10, be=0x1)                 # Cache Line Size (first write: ID capture)
        self.ep_id = bdf(self.cfg.ep_bus)
        r = yield self.cfg_rd(0x04)
        e["status"] = r.dw >> 16
        # capability list (§7.5.1.1.11)
        e["caps"] = {}
        if e["status"] & 0x10:
            r = yield self.cfg_rd(0x34)
            ptr, seen = r.dw & 0xFC, 0
            while ptr and seen < 48:
                r = yield self.cfg_rd(ptr)
                cid, nxt = r.dw & 0xFF, (r.dw >> 8) & 0xFC
                e["caps"][cid] = ptr
                e.setdefault("cap_order", []).append(cid)
                ptr, seen = nxt, seen + 1
            if seen >= 48:
                self._err("capability list does not end")
        # extended capabilities (§7.6)
        e["ext_caps"] = {}
        ptr, seen = 0x100, 0
        while ptr and seen < 64:
            r = yield self.cfg_rd(ptr)
            if r.dw in (0, 0xFFFFFFFF):
                break
            e["ext_caps"][r.dw & 0xFFFF] = ptr
            ptr, seen = (r.dw >> 20) & 0xFFC, seen + 1
        # PCI Express Capability
        pc = e["caps"].get(CAP_PCIE)
        if pc is None:
            self._err("no PCI Express Capability")
        else:
            r = yield self.cfg_rd(pc)
            capreg = r.dw >> 16
            e["pcie_ver"], e["port_type"] = capreg & 0xF, (capreg >> 4) & 0xF
            e["flit_mode_supported"] = bool(capreg >> 15 & 1)
            r = yield self.cfg_rd(pc + 0x04)
            e["devcap"] = r.dw
            mps_sup = r.dw & 0x7
            mps = min(self.cfg.mps, 128 << mps_sup)
            mrrs = self.cfg.mrrs
            r = yield self.cfg_rd(pc + 0x08)
            devctl = r.dw & 0xFFFF
            devctl = (devctl & ~(0x7 << 5) & ~(0x7 << 12)) | ((mps // 128).bit_length() - 1) << 5 | \
                ((mrrs // 128).bit_length() - 1) << 12
            yield self.cfg_wr(pc + 0x08, devctl, be=0x3)
            e["mps"], e["mrrs"] = mps, mrrs
            r = yield self.cfg_rd(pc + 0x0C)
            e["linkcap"] = r.dw
            r = yield self.cfg_rd(pc + 0x10)
            e["linksts"] = r.dw >> 16
            r = yield self.cfg_rd(pc + 0x2C)
            e["linkcap2"] = r.dw
            r = yield self.cfg_rd(pc + 0x30)
            e["linksts2"] = r.dw >> 16
        # BAR sizing (§7.5.1.2.1): write all 1s, read back, restore, then assign
        e["bars"] = []
        nxt64, nxt32 = self.cfg.mem64_base, self.cfg.mem32_base
        i = 0
        while i < 6:
            off = 0x10 + 4 * i
            r = yield self.cfg_rd(off)
            orig = r.dw
            yield self.cfg_wr(off, 0xFFFFFFFF)
            r = yield self.cfg_rd(off)
            lo = r.dw
            if lo == 0:
                i += 1
                continue
            if lo & 1:
                self._err(f"BAR{i} is an I/O BAR (not expected for a PCI Express Endpoint)")
                i += 1
                continue
            is64 = (lo >> 1 & 3) == 2
            pref = bool(lo >> 3 & 1)
            mask = lo & ~0xF
            if is64:
                r = yield self.cfg_rd(off + 4)
                orig_hi = r.dw
                yield self.cfg_wr(off + 4, 0xFFFFFFFF)
                r = yield self.cfg_rd(off + 4)
                mask |= r.dw << 32
                size = ((~mask) & 0xFFFF_FFFF_FFFF_FFFF) + 1
                yield self.cfg_wr(off + 4, orig_hi)
            else:
                size = ((~mask) & 0xFFFF_FFFF) + 1
            yield self.cfg_wr(off, orig)
            if is64:
                base = (nxt64 + size - 1) // size * size
                nxt64 = base + size
            else:
                base = (nxt32 + size - 1) // size * size
                nxt32 = base + size
            yield self.cfg_wr(off, base & 0xFFFFFFFF)
            if is64:
                yield self.cfg_wr(off + 4, base >> 32)
            r = yield self.cfg_rd(off)
            got = r.dw & ~0xF
            if is64:
                r2 = yield self.cfg_rd(off + 4)
                got |= r2.dw << 32
            if got != base:
                self._err(f"BAR{i}: wrote {base:#x}, read back {got:#x}")
            e["bars"].append(dict(index=i, size=size, is64=is64, pref=pref, base=base))
            i += 2 if is64 else 1
        # Memory Space Enable + Bus Master Enable
        r = yield self.cfg_rd(0x04)
        yield self.cfg_wr(0x04, (r.dw & 0xFFFF) | 0x6, be=0x3)
        r = yield self.cfg_rd(0x04)
        if (r.dw & 0x6) != 0x6:
            self._err("Memory Space / Bus Master Enable did not stick")
        # BARs of the MSI-X Table and PBA (§7.7.2.3): not for ordinary traffic
        cx = e["caps"].get(CAP_MSIX)
        if cx is not None:
            r = yield self.cfg_rd(cx + 4)
            r2 = yield self.cfg_rd(cx + 8)
            e["msix_bars"] = {r.dw & 7, r2.dw & 7}
        e["done"] = True

    # =============================================================== random traffic
    def random_rw(self, n: int, rng: random.Random, max_reads: int = 16, max_len_dw: int | None = None,
                  write_frac: float = 0.5, results: dict | None = None):
        """Generator: n random MRd / MWr to the assigned BARs, checked against a shadow memory."""
        bars = [b for b in self.enum.get("bars", []) if b["index"] not in self.enum.get("msix_bars", ())]
        if not bars:
            self._err("random_rw: no BARs assigned")
            return
        mps, mrrs = self.enum.get("mps", 128), self.enum.get("mrrs", 128)
        inflight: list[Request] = []
        res = results if results is not None else {}
        res.update(reads=0, writes=0, bytes=0)
        issued = 0
        while issued < n or inflight:
            inflight = [r for r in inflight if not r.done]
            if issued >= n or len(inflight) >= max_reads or not self.can_issue_np() or self.tl.tx_pending > 32:
                yield None                      # wait a tick
                continue
            bar = rng.choice(bars)
            is_wr = rng.random() < write_frac
            limit = mps if is_wr else mrrs
            if max_len_dw:
                limit = min(limit, 4 * max_len_dw)
            ln = rng.choice([1, 1, 2, 3, 4, rng.randint(1, limit // 4)])
            off = rng.randrange(0, bar["size"] - 4 * ln + 1, 4)
            addr = bar["base"] + off
            if (addr & 0xFFF) + 4 * ln > 0x1000:   # no 4 KB crossing (§2.2.7)
                continue
            fbe = rng.choice([0xF, 0xF, 0xF, rng.randint(0, 15)])
            lbe = 0 if ln == 1 else rng.choice([0xF, 0xF, rng.randint(1, 15)])
            if ln >= 3 or (ln == 2 and addr & 7):
                fbe = fbe if fbe in (0xF, 0xE, 0xC, 0x8) else 0xF   # contiguous enables only
                lbe = lbe if lbe in (0xF, 0x7, 0x3, 0x1) else 0xF
            if ln > 1 and fbe == 0:
                fbe = 0xF
            lo_b, hi_b = addr, addr + 4 * ln
            if is_wr:
                if any(lo_b < r.addr + 4 * r.length_dw and r.addr < hi_b for r in inflight):
                    yield None
                    continue
                data = bytes(rng.randrange(256) for _ in range(4 * ln))
                self._shadow_write(bar, addr, data, fbe, lbe)
                yield self.issue(Request("mwr", addr, ln, data, fbe, lbe))
                res["writes"] += 1
            else:
                first, total = read_span(addr, ln, fbe, lbe)
                exp = self._shadow_read(bar, first, total)
                r = Request("mrd", addr, ln, first_be=fbe, last_be=lbe, expect=exp)
                self.issue(r)
                inflight.append(r)
                res["reads"] += 1
            res["bytes"] += 4 * ln
            issued += 1

    def _shadow_write(self, bar, addr, data, fbe, lbe) -> None:
        mem = bar.setdefault("shadow", None)
        if mem is None:
            bar["shadow"] = mem = Memory()
        write_request(mem, addr - bar["base"], data, fbe, lbe)

    def _shadow_read(self, bar, first, total) -> bytes | None:
        """Expected bytes, or None where the Endpoint's initial memory content is unknown."""
        written = (bar.get("shadow") or Memory()).data
        off = first - bar["base"]
        init = self.ep_init(bar["index"]) if self.ep_init is not None else None
        out = bytearray()
        for a in range(off, off + total):
            if a in written:
                out.append(written[a])
            elif init is not None:
                out += init.read(a, 1)
            else:
                return None
        return bytes(out)

    ep_init = None   # optional: function(bar index) -> Memory with the Endpoint's initial content
