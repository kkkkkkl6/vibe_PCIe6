"""Memory completer used by the VIP: a sparse byte memory, and the Completer rules for reads
(§2.2.9, §2.3.1.1): Byte Count, Lower Address, Read Completion Boundary (RCB) splitting.

Works on plain field dicts, so it serves both the VIP Endpoint model (which turns them into TLP
bytes) and the application agent of the RTL tests (which drives them on the application interface).
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field


def be_bytes(first_be: int, last_be: int, length_dw: int) -> list[bool]:
    """Byte enable per byte of a request of `length_dw` DW."""
    en = [bool(first_be >> i & 1) for i in range(4)]
    if length_dw > 1:
        en += [True] * (4 * (length_dw - 2)) + [bool(last_be >> i & 1) for i in range(4)]
    return en


def read_span(addr: int, length_dw: int, first_be: int, last_be: int) -> tuple[int, int]:
    """(address of the first byte to return, byte count) for a Memory Read (Table 2-xx, §2.2.9.1).
    A 1-DW read with no bytes enabled returns 1 byte count at the DW address."""
    base = addr & ~3
    if length_dw == 1:
        if first_be == 0:
            return base, 1
        lo = (first_be & -first_be).bit_length() - 1
        hi = first_be.bit_length() - 1
        return base + lo, hi - lo + 1
    lo = (first_be & -first_be).bit_length() - 1 if first_be else 0
    hi_last = last_be.bit_length() - 1 if last_be else 3
    total = 4 * length_dw - lo - (3 - hi_last)
    return base + lo, total


@dataclass
class Memory:
    """Sparse byte-addressed memory; unwritten bytes read as a fixed pattern of the address."""
    data: dict[int, int] = field(default_factory=dict)

    def read(self, addr: int, n: int) -> bytes:
        return bytes(self.data.get(a, (a * 7 + 3) & 0xFF) for a in range(addr, addr + n))

    def write(self, addr: int, data: bytes, enables: list[bool] | None = None) -> None:
        for i, b in enumerate(data):
            if enables is None or enables[i]:
                self.data[addr + i] = b


def write_request(mem: Memory, addr: int, data: bytes, first_be: int, last_be: int) -> None:
    """Apply a Memory Write (address is DW-aligned in the TLP; byte enables pick the bytes)."""
    mem.write(addr & ~3, data, be_bytes(first_be, last_be, len(data) // 4))


def read_completions(mem: Memory, addr: int, length_dw: int, first_be: int, last_be: int, mps: int = 512,
                     rcb: int = 64, rng: random.Random | None = None) -> list[dict]:
    """Completions for one Memory Read, as dicts: lower_addr (7 bits), byte_count, data (whole DWs).
    Every completion but the last ends on an RCB boundary and is at most `mps` bytes (§2.3.1.1).
    With `rng`, the split points are chosen at random among the legal ones."""
    start, total = read_span(addr, length_dw, first_be, last_be)
    end = (addr & ~3) + 4 * length_dw          # end of the DWs requested
    cpls = []
    pos = start                                 # first byte this completion reports
    remaining = total
    dw_pos = addr & ~3                          # first DW this completion carries
    while True:
        # legal ends: RCB boundaries within MPS bytes of the DW start, and the request end
        limit = min(end, dw_pos + mps)
        cuts = list(range((dw_pos // rcb + 1) * rcb, limit + 1, rcb))
        if limit == end:
            cuts = [c for c in cuts if c < end] + [end]
        if not cuts:
            raise ValueError("MPS smaller than RCB")
        if rng is not None and rng.random() < 0.5:
            limit = rng.choice(cuts)            # split early (allowed at any RCB boundary)
        else:
            limit = cuts[-1]
        data = mem.read(dw_pos, limit - dw_pos)
        cpls.append(dict(lower_addr=pos & 0x7F, byte_count=remaining & 0xFFF, data=data))
        if limit >= end:
            break
        remaining -= limit - pos
        pos = dw_pos = limit
    return cpls
