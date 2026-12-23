"""Application-side agent for p6_core tests: drives and samples the application interface.

  * tl_hdr_t packing (the field order of rtl/ctrl/tl/p6_tl_pkg.sv, first field = most significant)
  * AppMemory: the Endpoint's application, a memory behind each BAR. Memory writes are applied,
    memory reads are answered with completions split at the RCB (dv/vip/tl/completer.py).
  * Random ready / np_ok to exercise the core's back-pressure paths.
  * dma(): the application as a requester: random writes to and reads from host memory, checked against a copy.
"""

from __future__ import annotations

import random

from cocotb.triggers import ReadOnly, RisingEdge

from dv.vip.tl.completer import Memory, read_completions, read_span, write_request

TL_HDR = [  # (name, width), most significant first
    ("kind", 3), ("tlp_type", 8), ("tc", 3), ("attr", 3), ("len", 10), ("addr", 64), ("first_be", 4),
    ("last_be", 4), ("tag", 14), ("ep", 1), ("req_id", 16), ("cpl_id", 16), ("cpl_status", 3),
    ("byte_count", 13), ("lower_addr", 7), ("bar", 3), ("seg_v", 1), ("seg", 8),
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
        self.reads: dict[int, dict] = {}               # DMA reads waiting for completions, by Tag
        self.timeouts: list[int] = []
        self.errors: list[str] = []
        self.stats = dict(poisoned=0, mwr=0, mrd=0, cpl_rx=0, dma_rd=0, dma_wr=0, cpl_tx=0, other=0, beats_rx=0)
        self.received: list[dict] = []                 # every request header, in order
        # host memory that the application uses: above or below 4 GB
        self.host_base = rng.choice([rng.getrandbits(40) << 24 | 1 << 63, rng.randrange(1, 0xF0) << 24])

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
            if int(dut.app_cpl_tmo.value):
                tag = int(dut.app_cpl_tmo_tag.value)
                self.timeouts.append(tag)
                if self.reads.pop(tag, None) is None:
                    self._err(f"Completion Timeout for Tag {tag:#x}, which has no read")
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
        if h["kind"] == K_MWR and h["ep"]:
            self.stats["poisoned"] += 1            # a poisoned write must not change the memory (§2.7.2.1)
        elif h["kind"] == K_MWR:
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
                          req_id=h["req_id"], byte_count=c["byte_count"] or 4096, lower_addr=c["lower_addr"],
                          seg_v=h["seg_v"], seg=h["seg"])
                self.tx_q.append((ch, c["data"]))
        elif h["kind"] in (K_CPL, K_CPLD):
            self.stats["cpl_rx"] += 1
            self._completion(h, data)
        else:
            self.stats["other"] += 1
            self._err(f"unexpected TLP to the application: {h}")

    # ------------------------------------------------------------------ DMA
    def _completion(self, h: dict, data: bytes) -> None:
        r = self.reads.get(h["tag"])
        if r is None:
            self._err(f"completion for Tag {h['tag']:#x}, which has no read: the core must drop it")
            return
        if h["cpl_status"]:
            r["status"] = h["cpl_status"]
            del self.reads[h["tag"]]
            return
        r["poisoned"] |= h["ep"]
        skip = h["lower_addr"] & 3
        r["data"] += data[skip:4 * (h["len"] or 1024)]
        if len(r["data"]) >= r["total"]:
            r["status"] = 0
            r["data"] = r["data"][:r["total"]]
            if r["expect"] is not None and r["data"] != r["expect"] and not r["poisoned"]:
                self._err(f"DMA read {r['addr']:#x}: data differ")
            del self.reads[h["tag"]]

    def read(self, addr: int, ndw: int, fbe: int = 0xF, lbe: int | None = None, expect: bytes | None = None,
             tag: int | None = None) -> dict:
        """Queue a memory read; the result appears in the returned dict (`status` is None until it is complete)."""
        if lbe is None:
            lbe = 0 if ndw == 1 else 0xF
        if tag is None:
            low = self.rng.choice([t for t in range(256) if all(t != x & 0xFF for x in self.reads)])
            tag = self.rng.choice([low, low | self.rng.randrange(1, 64) << 8])
        _, total = read_span(addr, ndw, fbe, lbe)
        r = dict(addr=addr, total=total, expect=expect, data=b"", status=None, tag=tag, poisoned=0)
        self.reads[tag] = r
        self.stats["dma_rd"] += 1
        self.tx_q.append((dict(kind=K_MRD, addr=addr, len=ndw & 0x3FF, first_be=fbe, last_be=lbe, tag=tag,
                               attr=self.rng.randrange(4)), b""))
        return r

    def write(self, addr: int, data: bytes) -> None:
        n = len(data) // 4
        self.stats["dma_wr"] += 1
        self.tx_q.append((dict(kind=K_MWR, addr=addr, len=n & 0x3FF, first_be=0xF, last_be=0 if n == 1 else 0xF), data))

    async def dma(self, n: int, base: int | None = None, size: int = 0x4000, max_reads: int = 24) -> None:
        """n random reads and writes of host memory. The space is written once first, so every read has a known result."""
        rng, host, inflight = self.rng, bytearray(size), []
        base = self.host_base if base is None else base
        mps, mrrs = (128 << int(self.dut.cfg_mps.value)), (128 << int(self.dut.cfg_mrrs.value))
        todo = [("wr", a, mps // 4) for a in range(0, size, mps)] + [None] * n
        for t in todo:
            while len(self.tx_q) > 8 or len(self.reads) >= max_reads:
                await RisingEdge(self.dut.pclk)
            if t is None:
                kind = rng.choice(["wr", "rd"])
                lim = (mps if kind == "wr" else mrrs) // 4
                ndw = rng.choice([1, 2, 3, rng.randint(1, lim), lim])
                a = rng.randrange(0, size - 4 * ndw + 1, 4)
                if (a & 0xFFF) + 4 * ndw > 0x1000:
                    a &= ~0xFFF
            else:
                kind, a, ndw = t
            if kind == "wr":
                # a read may be passed by a write that is sent later (§2.4.1): not to the same place
                while any(a < x + 4 * k and x < a + 4 * ndw and r["status"] is None and r["tag"] in self.reads
                          for r, x, k in inflight):
                    await RisingEdge(self.dut.pclk)
                data = rng.randbytes(4 * ndw)
                host[a:a + 4 * ndw] = data
                self.stats["dma_wr"] += 1
                self.tx_q.append((dict(kind=K_MWR, addr=base + a, len=ndw & 0x3FF, first_be=0xF,
                                       last_be=0 if ndw == 1 else 0xF), data))
            else:
                fbe, lbe = 0xF, 0 if ndw == 1 else 0xF
                if rng.random() < 0.4:
                    fbe = rng.choice([0xE, 0xC, 0x8]) if ndw > 1 else rng.randrange(1, 16)
                    lbe = 0 if ndw == 1 else rng.choice([0x7, 0x3, 0x1])
                first, total = read_span(a, ndw, fbe, lbe)
                inflight = [x for x in inflight if x[0]["status"] is None]
                inflight.append((self.read(base + a, ndw, fbe, lbe, expect=bytes(host[first:first + total])), a, ndw))
        while self.reads or self.tx_q:
            await RisingEdge(self.dut.pclk)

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
