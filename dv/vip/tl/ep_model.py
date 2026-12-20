"""VIP Endpoint model: a simple Type 0 Function used to test the VIP Root Complex without a
simulator (VIP vs VIP). It is written from the spec, separately from the RTL configuration space.

  * Config space: Type 0 header (§7.5.1), PM Capability at 40h (§7.5.2), PCI Express Capability at
    50h (§7.5.3); per-byte write masks; BARs with size masks; Bus / Device Number captured from
    Type 0 Configuration Writes (§2.2.6.2).
  * Memory requests that hit an enabled BAR go to a per-BAR memory (offset-addressed); reads are
    answered with completions split at the RCB. Everything else is an Unsupported Request.
"""

from __future__ import annotations

import logging
import random
from dataclasses import dataclass

from refmodel import fields
from refmodel import tlp as tlpmod
from dv.vip.tl.completer import Memory, read_completions, write_request
from dv.vip.tl.tl import TransactionLayer, fc_class

CPL_UR = 1


@dataclass
class EpConfig:
    vendor_id: int = 0x1234
    device_id: int = 0x0006
    class_code: int = 0xFF0000
    bar0_bits: int = 20            # BAR0/1: 64-bit prefetchable, 1 MB
    bar2_bits: int = 12            # BAR2: 32-bit, 4 KB
    mps_sup: int = 2               # 512 B
    max_width: int = 16
    rcb: int = 64
    seed: int = 7


class CfgSpace:
    """4 KB config space with per-byte write masks; reads of unimplemented space return 0."""

    def __init__(self, c: EpConfig) -> None:
        self.c = c
        self.b = bytearray(4096)
        self.wm = bytearray(4096)      # writable bits per byte
        self.w1c = bytearray(4096)     # write-1-to-clear bits per byte
        self.bar_mask: dict[int, int] = {}

        def put(off, val, n, wmask=0, w1c=0):
            for i in range(n):
                self.b[off + i] = val >> (8 * i) & 0xFF
                self.wm[off + i] = wmask >> (8 * i) & 0xFF
                self.w1c[off + i] = w1c >> (8 * i) & 0xFF

        put(0x00, c.vendor_id | c.device_id << 16, 4)
        put(0x04, 0x0000, 2, wmask=0x0546)                  # Command: MSE, BME, PERR resp, SERR#, INTx Dis
        put(0x06, 0x0010, 2, w1c=0xF900)                    # Status: Capabilities List
        put(0x08, 0x01 | c.class_code << 8, 4)              # Revision 1
        put(0x0C, 0x00000000, 4, wmask=0xFF)                # Cache Line Size RW, Header Type 00h
        # BARs: value bits are the type bits; address bits above the size are writable
        lo0 = (0xFFFFFFFF << c.bar0_bits) & 0xFFFFFFF0
        put(0x10, 0b1100, 4, wmask=lo0)                     # 64-bit, prefetchable
        put(0x14, 0, 4, wmask=0xFFFFFFFF)
        put(0x18, 0b0000, 4, wmask=(0xFFFFFFFF << c.bar2_bits) & 0xFFFFFFF0)
        put(0x2C, c.vendor_id | c.device_id << 16, 4)       # Subsystem IDs
        put(0x34, 0x40, 1)
        put(0x3C, 0, 1, wmask=0xFF)                         # Interrupt Line
        # PM Capability (§7.5.2): version 011b, D0/D3hot only
        put(0x40, 0x01 | 0x50 << 8 | 0x0003 << 16, 4)
        put(0x44, 0x0008, 2, wmask=0x0003)                  # PMCSR: No_Soft_Reset, PowerState RW
        # PCI Express Capability (§7.5.3): version 2, Endpoint, Flit Mode Supported
        put(0x50, 0x10 | 0x00 << 8 | (0x2 | 0x0 << 4 | 1 << 15) << 16, 4)
        put(0x54, c.mps_sup | 1 << 5 | 1 << 15, 4)          # DevCap: MPS, Extended Tag, RBER
        put(0x58, 0x2810 | 0, 2, wmask=0x7FFF)              # DevCtl: RO en, No Snoop en, MRRS 512
        put(0x5A, 0, 2, w1c=0x000F)
        put(0x5C, 0x1 | c.max_width << 4, 4)                # LinkCap: 2.5 GT/s, width
        put(0x60, 0, 2, wmask=0x0FFB)                       # LinkCtl
        put(0x62, 0x1 | 1 << 13, 2)                         # LinkSts: speed (width set at link up), DLLLA
        put(0x74, 1 << 16 | 1 << 17 | 1 << 22, 4)           # DevCap2: 10-bit tag completer/requester, 14-bit tag?
        put(0x78, 0, 2, wmask=0x1000)                       # DevCtl2: 10-Bit Tag Requester Enable
        put(0x7C, 0x02, 4)                                  # LinkCap2: 2.5 GT/s supported
        put(0x82, 1 << 10, 2)                               # LinkSts2: Flit Mode Status

    def set_width(self, w: int) -> None:
        v = int.from_bytes(self.b[0x62:0x64], "little")
        v = (v & ~(0x3F << 4)) | w << 4
        self.b[0x62:0x64] = v.to_bytes(2, "little")

    def read(self, reg: int) -> int:
        return int.from_bytes(self.b[4 * reg:4 * reg + 4], "little")

    def write(self, reg: int, data: bytes, be: int) -> None:
        for i in range(4):
            if be >> i & 1:
                a = 4 * reg + i
                v = data[i]
                self.b[a] = (self.b[a] & ~self.wm[a] | v & self.wm[a]) & ~(v & self.w1c[a]) & 0xFF

    def u16(self, off: int) -> int:
        return int.from_bytes(self.b[off:off + 2], "little")

    def bar_hit(self, addr: int, n: int) -> tuple[int, int] | None:
        """(BAR index, offset) of a memory request, or None."""
        if not self.u16(0x04) & 0x2:
            return None
        b0 = int.from_bytes(self.b[0x10:0x18], "little") & ~0xF
        b2 = int.from_bytes(self.b[0x18:0x1C], "little") & ~0xF
        for idx, base, bits in ((0, b0, self.c.bar0_bits), (2, b2, self.c.bar2_bits)):
            if base <= addr and addr + n <= base + (1 << bits):
                return idx, addr - base
        return None


class EndpointModel:
    def __init__(self, tl: TransactionLayer, cfg: EpConfig | None = None, name: str = "ep") -> None:
        self.tl = tl
        self.c = cfg or EpConfig()
        self.cs = CfgSpace(self.c)
        self.mem = {0: Memory(), 2: Memory()}
        self.bus, self.dev = 0, 0
        self.rng = random.Random(self.c.seed)
        self.log = logging.getLogger(f"vip.{name}")
        self.errors: list[str] = []
        self.stats = dict(cfg=0, mrd=0, mwr=0, ur=0, cpl=0)

    @property
    def my_id(self) -> int:
        return self.bus << 8 | self.dev << 3

    def tick(self) -> None:
        for t in self.tl.service():
            self.handle(t)

    def _ur(self, d0: dict, rid: int, tag: int) -> None:
        self.stats["ur"] += 1
        if fc_class_nonposted(d0["tlp_type"]):
            self.tl.send(tlpmod.completion(self.my_id, rid, tag, 0, status=CPL_UR))

    def handle(self, t: bytes) -> None:
        tl = tlpmod.Tlp.from_bytes(t)
        d0 = tl.dw0
        name = fields.tlp_type_info(d0["tlp_type"])["name"]
        if fc_class(t) == "CPL":
            self.stats["cpl"] += 1
            return
        if name in ("CFGRD0", "CFGWR0"):
            h = fields.unpack("tlp_cfg", tl.hdr)
            a3 = fields.unpack("ohc_a3", tl.ohc[:4])
            self.stats["cfg"] += 1
            if h["dest_bdf"] & 0x7:                       # Function 1..7 not implemented
                self._ur(d0, h["requester_id"], h["tag"])
                return
            if name == "CFGWR0":
                self.bus, self.dev = h["dest_bdf"] >> 8, (h["dest_bdf"] >> 3) & 0x1F
                self.cs.write(h["reg_num"], tl.payload, a3["first_be"])
                self.tl.send(tlpmod.completion(self.my_id, h["requester_id"], h["tag"], 4))
            else:
                v = self.cs.read(h["reg_num"]).to_bytes(4, "little")
                self.tl.send(tlpmod.completion(self.my_id, h["requester_id"], h["tag"], 4, data=v))
            return
        if name in ("MRD32", "MRD64", "MWR32", "MWR64"):
            h = fields.unpack("tlp_mem64" if name.endswith("64") else "tlp_mem32", tl.hdr)
            addr = (h["addr_hi"] << 32 | h["addr_lo"] << 2) if name.endswith("64") else h["addr"] << 2
            n = d0["length"] or 1024
            fbe, lbe = 0xF, (0xF if n > 1 else 0)
            if d0["ohc"] & 1:
                a1 = fields.unpack("ohc_a1", tl.ohc[:4])
                fbe, lbe = a1["first_be"], a1["last_be"]
            hit = self.cs.bar_hit(addr, 4 * n)
            if hit is None:
                self._ur(d0, h["requester_id"], h.get("tag", 0))
                return
            bar, off = hit
            if name.startswith("MWR"):
                self.stats["mwr"] += 1
                write_request(self.mem[bar], off, tl.payload, fbe, lbe)
                return
            self.stats["mrd"] += 1
            mps = 128 << ((self.cs.u16(0x58) >> 5) & 7)
            # the completion's Lower Address comes from the request address, so offset by the BAR base
            base = addr - off
            for c in read_completions(self.mem[bar], off, n, fbe, lbe, mps=mps, rcb=self.c.rcb, rng=self.rng):
                la = (c["lower_addr"] + base) & 0x7F
                self.tl.send(tlpmod.completion(self.my_id, h["requester_id"], h["tag"], c["byte_count"], la,
                                               c["data"], tc=d0["tc"], attr=d0["attr"]))
            return
        self._ur(d0, 0, 0)


def fc_class_nonposted(tlp_type: int) -> bool:
    return fields.tlp_type_info(tlp_type)["fc"] == "NPR"
