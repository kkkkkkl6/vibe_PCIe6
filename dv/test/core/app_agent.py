"""Application-side agent for p6_core tests: drives and samples the application interface.

  * tl_hdr_t packing (the field order of rtl/ctrl/tl/p6_tl_pkg.sv, first field = most significant)
  * AppMemory: the Endpoint's application, a memory behind each BAR. Memory writes are applied,
    memory reads are answered with completions split at the RCB (dv/vip/tl/completer.py).
  * Random ready / np_ok to exercise the core's back-pressure paths.
"""

from __future__ import annotations

import random

from cocotb.triggers import ReadOnly, RisingEdge

from dv.vip.tl.completer import Memory, read_completions, write_request

TL_HDR = [  # (name, width), most significant first
    ("kind", 3), ("tlp_type", 8), ("tc", 3), ("attr", 3), ("len", 10), ("addr", 64), ("first_be", 4),
    ("last_be", 4), ("tag", 14), ("ep", 1), ("req_id", 16), ("cpl_id", 16), ("cpl_status", 3),
    ("byte_count", 13), ("lower_addr", 7), ("bar", 3),
]
K_MRD, K_MWR, K_CPL, K_CPLD, K_CFGRD, K_CFGWR, K_MSG, K_OTHER = range(8)
BEAT_DW = 16


def hdr_pack(**f) -> int:
    v = 0
    for name, w in TL_HDR:
        v = (v << w) | (f.get(name, 0) & ((1 << w) - 1))
    return v


def hdr_unpack(v: int) -> dict:
    out = {}
    for name, w in reversed(TL_HDR):
        out[name] = v & ((1 << w) - 1)
        v >>= w
    return out


class AppMemory:
    def __init__(self, dut, rng: random.Random, bar_bits: dict[int, int], ready_prob: float = 1.0,
                 np_ok_prob: float = 1.0) -> None:
        self.dut = dut
        self.rng = rng
        self.bar_bits = bar_bits
        self.mem = {b: Memory() for b in bar_bits}
        self.ready_prob = ready_prob
        self.np_ok_prob = np_ok_prob
        self.tx_q: list[tuple[dict, bytes]] = []      # completions to send
        self.errors: list[str] = []
        self.stats = dict(mwr=0, mrd=0, cpl_rx=0, cpl_tx=0, other=0, beats_rx=0)
        self.received: list[dict] = []                 # every request header, in order

    def _err(self, m: str) -> None:
        self.errors.append(m)

    # ------------------------------------------------------------------ RX
    async def rx(self) -> None:
        """Each cycle: drive ready / np_ok after the clock edge, sample the settled signals before the
        next edge; a beat moves at the edge when valid and ready were both high."""
        dut = self.dut
        beats: list[bytes] = []
        hdr = None
        while True:
            dut.app_rx_ready.value = int(self.rng.random() < self.ready_prob)
            dut.app_rx_np_ok.value = int(self.rng.random() < self.np_ok_prob)
            await ReadOnly()
            if int(dut.app_rx_valid.value) and int(dut.app_rx_ready.value):
                self.stats["beats_rx"] += 1
                if int(dut.app_rx_sop.value):
                    hdr = hdr_unpack(int(dut.app_rx_hdr.value))
                    beats = []
                if hdr is None:
                    self._err("beat without a start of TLP")
                else:
                    beats.append(int(dut.app_rx_data.value).to_bytes(4 * BEAT_DW, "little"))
                    if int(dut.app_rx_eop.value):
                        self._handle(hdr, b"".join(beats))
                        hdr = None
            await RisingEdge(dut.pclk)

    def _handle(self, h: dict, data: bytes) -> None:
        self.received.append(h)
        n = h["len"] or 1024
        if h["kind"] == K_MWR:
            self.stats["mwr"] += 1
            off = h["addr"] & ((1 << self.bar_bits[h["bar"]]) - 1)
            write_request(self.mem[h["bar"]], off, data[:4 * n], h["first_be"], h["last_be"])
        elif h["kind"] == K_MRD:
            self.stats["mrd"] += 1
            off = h["addr"] & ((1 << self.bar_bits[h["bar"]]) - 1)
            mps = 128 << int(self.dut.cfg_mps.value)
            for c in read_completions(self.mem[h["bar"]], off, n, h["first_be"], h["last_be"], mps=mps,
                                      rcb=64, rng=self.rng):
                ch = dict(kind=K_CPLD, tc=h["tc"], attr=h["attr"], len=len(c["data"]) // 4, tag=h["tag"],
                          req_id=h["req_id"], byte_count=c["byte_count"] or 4096, lower_addr=c["lower_addr"])
                self.tx_q.append((ch, c["data"]))
        elif h["kind"] in (K_CPL, K_CPLD):
            self.stats["cpl_rx"] += 1
        else:
            self.stats["other"] += 1
            self._err(f"unexpected TLP to the application: {h}")

    # ------------------------------------------------------------------ TX
    async def tx(self) -> None:
        dut = self.dut
        dut.app_tx_valid.value = 0
        dut.app_tx_sop.value = 0
        dut.app_tx_eop.value = 0
        dut.app_tx_hdr.value = 0
        dut.app_tx_data.value = 0
        while True:
            await RisingEdge(dut.pclk)
            if not self.tx_q:
                continue
            h, data = self.tx_q.pop(0)
            nbeats = max(1, -(-len(data) // (4 * BEAT_DW)))
            for k in range(nbeats):
                chunk = data[4 * BEAT_DW * k:4 * BEAT_DW * (k + 1)]
                dut.app_tx_hdr.value = hdr_pack(**h)
                dut.app_tx_data.value = int.from_bytes(chunk.ljust(4 * BEAT_DW, b"\0"), "little")
                dut.app_tx_sop.value = int(k == 0)
                dut.app_tx_eop.value = int(k == nbeats - 1)
                dut.app_tx_valid.value = 1
                while True:
                    await ReadOnly()
                    taken = int(dut.app_tx_ready.value)
                    await RisingEdge(dut.pclk)
                    if taken:
                        break
            dut.app_tx_valid.value = 0
            self.stats["cpl_tx"] += 1
