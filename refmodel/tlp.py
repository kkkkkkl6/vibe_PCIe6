"""Flit Mode TLP encode / decode (PCIe 6.0 §2.2.1.2, §2.2.5.2, §2.2.7.2, §2.2.9.2).

A TLP on the wire, in order:
  [1-DW local prefixes] Header Base | OHC-A, -B, -C, -E (in that order) | payload | trailer
The size of every part is known from the first DW of the Header Base, so a receiver can find TLP
boundaries in a flit without framing tokens (§4.2.3.4.1).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from refmodel import fields

TRAILER_DW = (0, 1, 1, 2, 2, 3, 4, 5)  # by TS[2:0], §2.2.1.2
OHC_E_DW = (0, 1, 2, 4)                # by OHC[4:3]: none, E1, E2, E4
NOP_DW = b"\x00\x00\x00\x00"


def is_prefix_type(tlp_type: int) -> bool:
    """Types 80h-8Fh are 1-DW local prefixes that precede a TLP (Table 2-5)."""
    return 0x80 <= tlp_type <= 0x8F


def ohc_dw(ohc: int) -> int:
    return (ohc & 1) + ((ohc >> 1) & 1) + ((ohc >> 2) & 1) + OHC_E_DW[(ohc >> 3) & 3]


def payload_dw(tlp_type: int, length: int) -> int:
    if not fields.tlp_type_info(tlp_type)["has_data"]:
        return 0
    return length if length else 1024


def size_dw(first_dw: bytes) -> int:
    """Total DW of a TLP (Header Base + OHC + payload + trailer) from its first DW.
    A local prefix or a NOP counts as 1 DW."""
    d = fields.unpack("tlp_dw0", bytes(first_dw[:4]))
    info = fields.tlp_type_info(d["tlp_type"])
    if d["tlp_type"] == 0 or is_prefix_type(d["tlp_type"]):
        return 1
    return info["hdr_dw"] + ohc_dw(d["ohc"]) + payload_dw(d["tlp_type"], d["length"]) + TRAILER_DW[d["ts"]]


@dataclass
class Tlp:
    """A TLP split into its parts. `hdr` is the Header Base; the others are raw bytes."""
    hdr: bytes
    ohc: bytes = b""
    payload: bytes = b""
    trailer: bytes = b""
    prefixes: list[bytes] = field(default_factory=list)

    def to_bytes(self) -> bytes:
        return b"".join(self.prefixes) + self.hdr + self.ohc + self.payload + self.trailer

    @property
    def dw0(self) -> dict:
        return fields.unpack("tlp_dw0", self.hdr[:4])

    @property
    def tlp_type(self) -> int:
        return self.hdr[0]

    @property
    def size_dw(self) -> int:
        return len(self.to_bytes()) // 4

    @classmethod
    def from_bytes(cls, data: bytes) -> "Tlp":
        """Parse one TLP (with any leading local prefixes). `data` must hold exactly one TLP."""
        pos, prefixes = 0, []
        while is_prefix_type(data[pos]):
            prefixes.append(bytes(data[pos:pos + 4]))
            pos += 4
        d = fields.unpack("tlp_dw0", bytes(data[pos:pos + 4]))
        info = fields.tlp_type_info(d["tlp_type"])
        hdr_len = 4 * info["hdr_dw"]
        ohc_len = 4 * ohc_dw(d["ohc"])
        pay_len = 4 * payload_dw(d["tlp_type"], d["length"])
        tr_len = 4 * TRAILER_DW[d["ts"]]
        end = pos + hdr_len + ohc_len + pay_len + tr_len
        if end != len(data):
            raise ValueError(f"TLP size {end} bytes does not match {len(data)} bytes given")
        p = pos
        hdr = bytes(data[p:p + hdr_len]); p += hdr_len
        ohc = bytes(data[p:p + ohc_len]); p += ohc_len
        payload = bytes(data[p:p + pay_len]); p += pay_len
        return cls(hdr, ohc, payload, bytes(data[p:end]), prefixes)


# ----------------------------------------------------------------------------- builders


def _dw0(tlp_type: int, length: int, ohc: int, tc: int = 0, attr: int = 0, ts: int = 0) -> dict:
    return dict(tlp_type=tlp_type, tc=tc, ohc=ohc, ts=ts, attr=attr, length=length & 0x3FF)


def _bytes(struct: str, vals: dict) -> bytes:
    return fields.to_bytes(struct, fields.pack(struct, vals))


def nop() -> Tlp:
    return Tlp(NOP_DW)


def mem_write(addr: int, data: bytes, requester_id: int = 0, tag: int = 0, tc: int = 0, attr: int = 0,
              first_be: int | None = None, last_be: int | None = None, ep: int = 0) -> Tlp:
    """MWr32 or MWr64 (64-bit form when addr >= 4 GiB). data length must be a multiple of 4."""
    if len(data) % 4 or not 0 < len(data) <= 4096:
        raise ValueError("payload must be 4..4096 bytes, whole DW")
    ndw = len(data) // 4
    ohc, ohc_bytes = _mem_ohc(ndw, first_be, last_be)
    common = dict(requester_id=requester_id, ep=ep, tag=tag)
    if addr >> 32:
        hdr = _bytes("tlp_mem64", dict(_dw0(0x60, ndw, ohc, tc, attr), **common,
                                       addr_hi=addr >> 32, addr_lo=(addr & 0xFFFFFFFF) >> 2))
    else:
        hdr = _bytes("tlp_mem32", dict(_dw0(0x40, ndw, ohc, tc, attr), **common, addr=addr >> 2))
    return Tlp(hdr, ohc_bytes, bytes(data))


def mem_read(addr: int, length_dw: int, requester_id: int = 0, tag: int = 0, tc: int = 0, attr: int = 0,
             first_be: int | None = None, last_be: int | None = None, req_seg: int | None = None) -> Tlp:
    """MRd32 or MRd64. length_dw 1..1024. req_seg: Requester Segment, in OHC-C."""
    if not 1 <= length_dw <= 1024:
        raise ValueError("length_dw must be 1..1024")
    ohc, ohc_bytes = _mem_ohc(length_dw, first_be, last_be)
    if req_seg is not None:
        ohc, ohc_bytes = ohc | 0b00100, ohc_bytes + _ohc_c(req_seg)
    common = dict(requester_id=requester_id, tag=tag)
    if addr >> 32:
        hdr = _bytes("tlp_mem64", dict(_dw0(0x20, length_dw, ohc, tc, attr), **common,
                                       addr_hi=addr >> 32, addr_lo=(addr & 0xFFFFFFFF) >> 2))
    else:
        hdr = _bytes("tlp_mem32", dict(_dw0(0x03, length_dw, ohc, tc, attr), **common, addr=addr >> 2))
    return Tlp(hdr, ohc_bytes)


def _ohc_c(segment: int) -> bytes:
    """OHC-C of a TLP that is not an IDE TLP: Requester Segment, RSV = 1, Sub-Stream 0111b (§2.2.1.2, Segment Rules)."""
    return _bytes("ohc_c", dict(req_seg=segment, rsv=1, sub_stream=0b0111))


def _mem_ohc(ndw: int, first_be: int | None, last_be: int | None) -> tuple[int, bytes]:
    """OHC-A1 is needed only when the byte enables differ from the implied values (§2.2.5.2)."""
    implied_first, implied_last = 0xF, (0xF if ndw >= 2 else 0x0)
    fb = implied_first if first_be is None else first_be
    lb = implied_last if last_be is None else last_be
    if (fb, lb) == (implied_first, implied_last):
        return 0, b""
    return 0b00001, _bytes("ohc_a1", dict(first_be=fb, last_be=lb))


def cfg_read(dest_bdf: int, reg_num: int, requester_id: int = 0, tag: int = 0, type1: bool = False,
             first_be: int = 0xF) -> Tlp:
    hdr = _bytes("tlp_cfg", dict(_dw0(0x05 if type1 else 0x04, 1, 0b00001), requester_id=requester_id,
                                 tag=tag, dest_bdf=dest_bdf, reg_num=reg_num))
    return Tlp(hdr, _bytes("ohc_a3", dict(first_be=first_be, last_be=0)))


def cfg_write(dest_bdf: int, reg_num: int, data: bytes, requester_id: int = 0, tag: int = 0,
              type1: bool = False, first_be: int = 0xF, segment: int | None = None) -> Tlp:
    """segment: Destination Segment, with DSV = 1 (a Root Complex always gives it, Segment Rules of §2.2.1.2)."""
    if len(data) != 4:
        raise ValueError("config write carries exactly 1 DW")
    hdr = _bytes("tlp_cfg", dict(_dw0(0x45 if type1 else 0x44, 1, 0b00001), requester_id=requester_id,
                                 tag=tag, dest_bdf=dest_bdf, reg_num=reg_num))
    seg = {} if segment is None else dict(dest_seg=segment, dsv=1)
    return Tlp(hdr, _bytes("ohc_a3", dict(first_be=first_be, last_be=0, **seg)), bytes(data))


def completion(completer_id: int, requester_id: int, tag: int, byte_count: int, lower_addr: int = 0,
               data: bytes = b"", status: int = 0, tc: int = 0, attr: int = 0, cpl_seg: int = 0,
               dest_seg: int | None = None, captured: bool = True) -> Tlp:
    """Cpl (no data) or CplD. OHC-A5 is added when the status is not SC or LA[1:0] is not 0, or when the request had a
    Requester Segment (dest_seg) other than the one captured (cpl_seg)."""
    if len(data) % 4:
        raise ValueError("payload must be whole DW")
    ndw = len(data) // 4
    need_a5 = status != 0 or (lower_addr & 3) != 0 or (dest_seg is not None and captured and dest_seg != cpl_seg)
    ohc = 0b00001 if need_a5 else 0
    hdr = _bytes("tlp_cpl", dict(_dw0(0x4A if data else 0x0A, ndw, ohc, tc, attr), completer_id=completer_id,
                                 lower_addr=(lower_addr >> 2) & 0x1F, tag=tag, dest_bdf=requester_id,
                                 byte_count=byte_count & 0xFFF))
    ohc_bytes = _bytes("ohc_a5", dict(lower_addr_lo=lower_addr & 3, cpl_status=status, cpl_seg=cpl_seg,
                                       dsv=int(dest_seg is not None), dest_seg=dest_seg or 0)) if need_a5 else b""
    return Tlp(hdr, ohc_bytes, bytes(data))


def message(msg_code: int, route: int = 0b100, requester_id: int = 0, data: bytes = b"",
            dw2: int = 0, dw3: int = 0, tc: int = 0, req_seg: int | None = None) -> Tlp:
    """Msg / MsgD. route is r[2:0] (000 to RC, 010 by ID, 011 broadcast, 100 local, ...). req_seg: in OHC-C."""
    ndw = len(data) // 4
    tlp_type = (0x70 if data else 0x30) | (route & 7)
    hdr = _bytes("tlp_msg", dict(_dw0(tlp_type, ndw, 0 if req_seg is None else 0b00100, tc), requester_id=requester_id, msg_code=msg_code,
                                 msg_dw2=dw2, msg_dw3=dw3))
    return Tlp(hdr, b"" if req_seg is None else _ohc_c(req_seg), bytes(data))
