"""p6_cfg against golden values written by hand from the spec (not from defs/regs/p6_cfg.rdl).

For every DW of the 4 KB space: the value after reset, which bits software can write (all-ones and
all-zeros writes, each byte enable alone), which are write-1-to-clear, and that nothing else
changes. Also: BAR size masking (§7.5.1.2.1), Bus / Device Number capture (§2.2.6.2), PowerState
writes of unsupported D1 / D2 discarded (§7.5.2.2), status inputs (Link Status, Link Status 2,
Device Status UR Detected and Transactions Pending), and the control outputs.
"""

from __future__ import annotations

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb

VID, DID, REV, CLASS = 0x1234, 0x0006, 0x01, 0xFF0000
BAR0_BITS, BAR2_BITS, MAX_WIDTH = 20, 12, 16

# offset: (reset value, RW bits, RW1C bits). Everything else in the 4 KB space reads 0 and ignores writes.
GOLDEN = {
    # §7.5.1.1.1-2 Vendor ID, Device ID (RO)
    0x00: (VID | DID << 16, 0, 0),
    # §7.5.1.1.3 Command: Memory Space Enable [1], Bus Master Enable [2], Parity Error Response [6],
    # SERR# Enable [8], Interrupt Disable [10] are RW; I/O Space [0] 0 (no I/O BAR); others RO 0.
    # §7.5.1.1.4 Status: Capabilities List [20] = 1; Master Data Parity Error [24], Signaled Target
    # Abort [27], Received Target Abort [28], Received Master Abort [29], Signaled System Error [30],
    # Detected Parity Error [31] are RW1C.
    0x04: (1 << 20, 0x0546, 0xF900 << 16),
    # §7.5.1.1.5-6 Revision ID, Class Code (RO)
    0x08: (REV | CLASS << 8, 0, 0),
    # §7.5.1.1.7-10 Cache Line Size RW; Latency Timer 0; Header Type 00h (Type 0, single Function); BIST 0
    0x0C: (0, 0xFF, 0),
    # §7.5.1.2.1 BAR0: memory [0]=0, 64-bit [2:1]=10b, prefetchable [3]=1; address bits >= size RW
    0x10: (0b1100, (0xFFFFFFFF << BAR0_BITS) & 0xFFFFFFFF, 0),
    0x14: (0, 0xFFFFFFFF, 0),                                  # BAR1 = upper 32 bits of BAR0
    0x18: (0, (0xFFFFFFFF << BAR2_BITS) & 0xFFFFFFFF, 0),      # BAR2: 32-bit, not prefetchable
    0x20: (0, 0xFFFFF000, 0),                                  # BAR4: 32-bit, 4 KB (MSI-X structures)
    # §7.5.1.2.3 Subsystem Vendor ID / Subsystem ID (RO)
    0x2C: (VID | DID << 16, 0, 0),
    # §7.5.1.1.11 Capabilities Pointer = 40h
    0x34: (0x40, 0, 0),
    # §7.5.1.1.12-13 Interrupt Line RW; Interrupt Pin 1: INTA
    0x3C: (1 << 8, 0xFF, 0),
    # §7.5.2.1 PM Capability: ID 01h, next 50h, Version 011b, no D1 / D2, no PME
    0x40: (0x01 | 0x50 << 8 | 0x3 << 16 | 1 << 27 | 1 << 30, 0, 0),       # PME from D0 and D3hot
    # §7.5.2.2 PMCSR: PowerState [1:0] RW (only D0 / D3hot accepted), No_Soft_Reset [3] = 1
    0x44: (0x8, 0x103, 0x8000),
    # §7.5.3.1-2 PCI Express Capability: ID 10h, next 90h, Version 2, Endpoint (0000b), Flit Mode Supported [15]
    0x50: (0x10 | 0x90 << 8 | (0x2 | 1 << 15) << 16, 0, 0),
    # §7.5.3.3 Device Capabilities: MPS Supported 010b (512 B), Extended Tag [5], Role-Based Error
    # Reporting [15] (must be 1), Rx_MPS_Fixed [17] (MUST@FLIT be Set)
    0x54: (0x2 | 1 << 5 | 1 << 15 | 1 << 17, 0, 0),
    # §7.5.3.4 Device Control: error reporting enables [3:0], Relaxed Ordering [4] (default 1), MPS
    # [7:5] (default 000b), Extended Tag [8], No Snoop [11] (default 1), MRRS [14:12] (default 010b)
    # RW; Phantom [9], Aux Power [10], Initiate FLR [15] 0 (not supported).
    # §7.5.3.5 Device Status: error detected bits [19:16] RW1C, Transactions Pending [21] RO
    0x58: (1 << 4 | 1 << 8 | 1 << 11 | 0x2 << 12, 0x79FF, 0xF << 16),
    # §7.5.3.6 Link Capabilities: Max Link Speed 0110b (64.0 GT/s), Max Link Width, ASPM Optionality
    # Compliance [22] = 1, no ASPM, Port Number 0
    0x5C: (0x6 | MAX_WIDTH << 4 | 2 << 10 | 4 << 15 | 1 << 22, 0, 0),    # ASPM L1, exit latency 8 to 16 us
    # §7.5.3.7 Link Control: ASPM Control [1:0], RCB [3], Common Clock [6], Extended Synch [7],
    # Hardware Autonomous Width Disable [9] RW.
    # §7.5.3.8 Link Status: Current Link Speed, Negotiated Link Width from the link (set in the test)
    0x60: (None, 0x2CB, 0),
    # §7.5.3.15 Device Capabilities 2: no Completion Timeout Ranges [3:0], Completion Timeout Disable Supported [4], 10-Bit Tag Completer [16] / Requester [17] Supported,
    # Extended Fmt Field Supported [20]
    0x74: (1 << 4 | 1 << 16 | 1 << 17 | 1 << 20, 0, 0),
    # §7.5.3.16 Device Control 2: Completion Timeout Disable [4], 10-Bit Tag Requester Enable [12] RW
    0x78: (0, 1 << 4 | 1 << 12, 0),
    # §7.5.3.18 Link Capabilities 2: Supported Link Speeds Vector [7:1]: bits 0, 4, 5 = 2.5, 32.0, 64.0 GT/s
    # DRS Supported [31] (§6.22.1: required with Flit Mode); Retimer [23] and Two Retimers [24] Presence Detect Supported
    # (MUST@FLIT be Set, and required from 16.0 GT/s on)
    0x7C: (1 << 1 | 1 << 5 | 1 << 6 | 1 << 23 | 1 << 24 | 1 << 31, 0, 0),
    # §7.5.3.19 Link Control 2: Target Link Speed [3:0] (default: highest supported = 0110b), Enter
    # Compliance [4], HW Autonomous Speed Disable [5], Transmit Margin [9:7], Enter Modified
    # Compliance [10], Compliance SOS [11], Compliance Preset [15:12] RW; Selectable De-emphasis [6]
    # is for Downstream Ports only. §7.5.3.20 Link Status 2: Flit Mode Status [10] from the link
    0x80: (None, 0xFFBF, 0),
}
GOLDEN |= {
    # §7.7.1 MSI: ID 05h, next B0h; MSI Enable [16] RW, Multiple Message Capable [19:17] = 100b (16), Multiple Message
    # Enable [22:20] RW, 64-bit Address Capable [23], Per-Vector Masking Capable [24], no Extended Message Data
    0x90: (0x05 | 0xB0 << 8 | 4 << 17 | 1 << 23 | 1 << 24, 1 << 16 | 7 << 20, 0),
    0x94: (0, 0xFFFFFFFC, 0),                        # Message Address
    0x98: (0, 0xFFFFFFFF, 0),                        # Message Upper Address
    0x9C: (0, 0xFFFF, 0),                            # Message Data
    0xA0: (0, 0xFFFF, 0),                            # Mask Bits of the 16 vectors
    0xA4: (0, 0, 0),                                 # Pending Bits
    # §7.7.2 MSI-X: ID 11h, last; Table Size [26:16] = N - 1, Function Mask [30], MSI-X Enable [31]
    0xB0: (0x11 | 15 << 16, 3 << 30, 0),
    0xB4: (4, 0, 0),                                 # Table: BAR4, offset 0
    0xB8: (4 | 0x800, 0, 0),                         # PBA: BAR4, offset 800h
}
# §7.8.4 Advanced Error Reporting at 100h. Errors built: Data Link Protocol [4], Poisoned [12], Flow Control
# Protocol [13], Completion Timeout [14], Unexpected Completion [16], Receiver Overflow [17], Malformed [18], UR [20]
_UNC = 1 << 4 | 1 << 12 | 1 << 13 | 1 << 14 | 1 << 16 | 1 << 17 | 1 << 18 | 1 << 20
_COR = 1 << 0 | 1 << 6 | 1 << 7 | 1 << 8 | 1 << 12 | 1 << 13
GOLDEN |= {
    0x100: (0x0001 | 3 << 16 | 0x160 << 20, 0, 0),   # Table 7-134: ID 0001h, version 3h (Flit Mode), next 160h
    0x104: (0, 0, _UNC),                             # Table 7-135 status, RW1CS
    0x108: (0, _UNC, 0),                             # Table 7-136 mask: default 0
    0x10C: (1 << 4 | 1 << 13 | 1 << 17 | 1 << 18, _UNC, 0),    # Table 7-137 severity defaults
    0x110: (0, 0, _COR),                             # Table 7-138 status, RW1CS
    0x114: (1 << 13, _COR, 0),                       # Table 7-139 mask: Advisory Non-Fatal masked
    0x118: (1 | 14 << 13, 0, 0),                     # Table 7-140: nothing recorded, Header Log Size 14 DW
}
GOLDEN |= {
    # §7.7.3 Secondary PCI Express: Link Control 3 has no bit for an Upstream Port without crosslink; no 8 GT/s
    0x160: (0x0019 | 1 << 16 | 0x190 << 20, 0, 0),
    # §7.7.6 Physical Layer 32.0 GT/s: Equalization Bypass supported [0], No Equalization Needed not [1] (EQ_CTRL =
    # 01b), Usage Mode 0 [8]; Control: Equalization Bypass Disable [0] RWS; Status: request [4] RW1CS
    0x190: (0x002A | 1 << 16 | 0x1C0 << 20, 0, 0),
    0x194: (1 | 1 << 8, 0, 0),
    0x198: (0, 1, 0),
    0x19C: (0, 0, 1 << 4),
    # §7.7.7 Physical Layer 64.0 GT/s
    0x1C0: (0x0031 | 1 << 16 | 0x1E0 << 20, 0, 0),
    0x1CC: (0, 0, 1 << 4),
    # §7.7.8 Flit Logging: Flit Error Counter Control [0], [3:2], [11:4] RW, Status above it; FBER Measurement Control:
    # Enable [0], Clear [1] reads 0, Granularity [3:2], Longest / First [4]
    0x1E0: (0x0032 | 1 << 16 | 0x220 << 20, 0, 0),
    0x1EC: (0, 0xFFD, 0),
    0x1F0: (0, 0x1D, 0),
    # §7.7.9 Device 3: 14-Bit Tag Completer [1] (required) and Requester [2]; Control: 14-Bit Tag Requester Enable
    # [2], L0p Enable [3] default 1, Target Link Width [6:4] default 111b; Status
    0x220: (0x002F | 1 << 16 | 0x230 << 20, 0, 0),
    0x224: (1 << 1 | 1 << 2 | 1 << 3 | 2 << 4, 0, 0),                     # Receiver L0p, exit latency 2 to 4 us
    0x228: (1 << 3 | 7 << 4, 0x7C, 0),
    0x22C: (0, 0, 0),
    # §7.7.10 Lane Margining at the Receiver, last: Margining Ready 0; one entry per Lane: Receiver Number 000b,
    # Margin Type 111b, Usage Model 0b, Payload 9Ch
    0x230: (0x0027 | 1 << 16, 0, 0),
}
GOLDEN |= {0x238 + 4 * i: (7 << 3 | 0x9C << 8, 0xFF7F, 0) for i in range(MAX_WIDTH)}
LINK_WIDTH, LINK_SPEED = 4, 6


def _expected_reset(off: int, flit: int) -> int:
    if off == 0x60:
        return LINK_SPEED << 16 | LINK_WIDTH << 20
    if off == 0x80:
        return 0x6 | flit << 26
    return GOLDEN[off][0] if off in GOLDEN else 0


class Cfg:
    def __init__(self, dut) -> None:
        self.dut = dut

    async def access(self, reg: int, wr: bool, data: int = 0, be: int = 0xF, dest: int = 0x0100) -> int:
        d = self.dut
        d.req_valid_i.value = 1
        d.req_wr_i.value = int(wr)
        d.req_reg_i.value = reg
        d.req_be_i.value = be
        d.req_wdata_i.value = data
        d.req_dest_i.value = dest
        for _ in range(10):
            await ReadOnly()
            if int(d.ack_o.value):
                v = int(d.rdata_o.value)
                await RisingEdge(d.clk)
                d.req_valid_i.value = 0
                await RisingEdge(d.clk)
                return v
            await RisingEdge(d.clk)
        raise AssertionError(f"no ack for reg {reg:#x}")

    async def rd(self, off: int) -> int:
        return await self.access(off >> 2, False)

    async def wr(self, off: int, v: int, be: int = 0xF, dest: int = 0x0100) -> None:
        await self.access(off >> 2, True, v, be, dest)


def _be_mask(be: int) -> int:
    return sum(0xFF << (8 * i) for i in range(4) if be >> i & 1)


@cocotb.test()
async def cfg_golden(dut):
    seed = int(os.environ.get("CFG_SEED", "1"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for s in ("req_valid_i", "req_wr_i", "req_reg_i", "req_be_i", "req_wdata_i", "req_dest_i", "tx_pending_i",
              "err_set_i", "poison_rx_i", "poison_cpl_i", "cpl_ur_i", "cpl_ca_i", "spl_valid_i", "spl_i",
              "msi_pend_i", "intx_status_i", "req_seg_i", "pme_set_i", "remote_l0p_i", "dl_up_i", "link_sts_i", "eq_request_i", "flog_i"):
        getattr(dut, s).value = 0
    dut.link_speed_i.value = LINK_SPEED
    dut.link_width_i.value = LINK_WIDTH
    dut.flit_mode_i.value = 1
    dut.rst_n.value = 0
    dut.por_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    dut.por_n.value = 1
    await ClockCycles(dut.clk, 2)
    c = Cfg(dut)
    checked = 0

    # ---- reset values of the whole 4 KB space
    for off in range(0, 4096, 4):
        v = await c.rd(off)
        assert v == _expected_reset(off, 1), f"{off:03x}h after reset: {v:08x}, expected {_expected_reset(off, 1):08x}"
        checked += 1

    # ---- write masks: all ones, all zeros, each byte alone, random values; RW1C bits stay 0
    offsets = sorted(GOLDEN) + rng.sample([o for o in range(0, 4096, 4) if o not in GOLDEN], 40)
    for off in offsets:
        reset, rw, _ = GOLDEN.get(off, (0, 0, 0))
        base = _expected_reset(off, 1)
        for val, be in [(0xFFFFFFFF, 0xF), (0, 0xF)] + [(0xFFFFFFFF, 1 << i) for i in range(4)] + \
                [(rng.getrandbits(32), rng.randint(0, 15)) for _ in range(3)]:
            if off == 0x44 and (val & 0x3) in (1, 2):
                val &= ~0x3                                         # D1 / D2 are tested below
            await c.wr(off, val, be)
            m = rw & _be_mask(be)
            exp = (base & ~m) | (val & m)
            got = await c.rd(off)
            assert got == exp, f"{off:03x}h after writing {val:08x} with BE {be:04b}: {got:08x}, expected {exp:08x}"
            await c.wr(off, base, 0xF)                              # back to the reset value
            assert await c.rd(off) == base, f"{off:03x}h not restored"
            checked += 1

    # ---- PowerState: D3hot sticks, D1 / D2 are discarded (§7.5.2.2)
    await c.wr(0x44, 0x3)
    assert await c.rd(0x44) & 0x3 == 0x3
    for ps in (0x1, 0x2):
        await c.wr(0x44, ps)
        assert await c.rd(0x44) & 0x3 == 0x3, f"PowerState {ps:02b} was not discarded"
    assert int(dut.d3_o.value) == 1
    await c.wr(0x44, 0x0)
    assert await c.rd(0x44) & 0x3 == 0x0 and int(dut.d3_o.value) == 0
    # ---- PME_Status: set by an event whatever PME_En is, cleared by writing 1 (§7.5.2.2). ASPM Control
    dut.pme_set_i.value = 1
    await RisingEdge(dut.clk)
    dut.pme_set_i.value = 0
    assert await c.rd(0x44) == 0x8008 and (int(dut.pme_sts_o.value), int(dut.pme_en_o.value)) == (1, 0)
    await c.wr(0x44, 0x100, 0x2)
    assert await c.rd(0x44) == 0x8108 and int(dut.pme_en_o.value) == 1
    await c.wr(0x44, 0x8000, 0x2)
    assert await c.rd(0x44) == 0x0008 and int(dut.pme_sts_o.value) == 0
    for v in (0x80, 0):                                             # Extended Synch
        await c.wr(0x60, v, 0x1)
        assert int(dut.ext_synch_o.value) == v >> 7
    # ---- what the application may use: Device Control (8-bit Tags, Relaxed Ordering, No Snoop), Device Control 2 and 3
    #      (10- and 14-bit Tags), Link Control (Read Completion Boundary)
    for off, be, bit, port in ((0x58, 0x2, 8, "ext_tag_en_o"), (0x58, 0x1, 4, "ro_en_o"), (0x58, 0x2, 11, "ns_en_o"),
                               (0x78, 0x2, 12, "tag10_en_o"), (0x228, 0x1, 2, "tag14_en_o"), (0x60, 0x1, 3, "rcb128_o")):
        old = await c.rd(off)
        for v in (1, 0, old >> bit & 1):
            await c.wr(off, old & ~(1 << bit) | v << bit, be)
            others = [int(getattr(dut, p).value) for p in ("ext_tag_en_o", "tag10_en_o", "tag14_en_o", "ro_en_o", "ns_en_o",
                                                           "rcb128_o") if p != port]
            assert int(getattr(dut, port).value) == v, (port, v, others)
    # ---- L0p: Hardware Autonomous Width Disable, L0p Enable, a request with each write of Target Link Width
    for v in (2, 0):
        await c.wr(0x60, v << 8, 0x2)
        assert int(dut.width_dis_o.value) == v >> 1
    dut.remote_l0p_i.value = 1
    assert await c.rd(0x22C) >> 4 & 1
    dut.remote_l0p_i.value = 0
    for v in (1, 0):
        await c.wr(0x228, v << 3 | 7 << 4, 0x1)
        assert int(dut.l0p_en_o.value) == v
    await c.wr(0x228, 0x78, 0x1)
    for v in (1, 2, 3, 0):
        await c.wr(0x60, v, 0x1)
        assert int(dut.aspm_l1_o.value) == v >> 1, f"ASPM Control {v}"

    # ---- Set_Slot_Power_Limit: captured value and scale (§2.2.8.5, §7.5.3.3)
    dut.spl_i.value, dut.spl_valid_i.value = 0x2A5, 1
    await RisingEdge(dut.clk)
    dut.spl_valid_i.value = 0
    await RisingEdge(dut.clk)
    assert await c.rd(0x54) == GOLDEN[0x54][0] | 0xA5 << 18 | 0x2 << 26

    # ---- MSI Pending Bits and Interrupt Status (§7.7.1.8, §7.5.1.1.4)
    dut.msi_pend_i.value, dut.intx_status_i.value = 0x8001, 1
    await RisingEdge(dut.clk)
    assert await c.rd(0xA4) == 0x8001 and await c.rd(0x04) >> 19 & 1
    dut.msi_pend_i.value = dut.intx_status_i.value = 0

    # ---- 32.0 / 64.0 GT/s status and presets (Figures 7-91, 7-96, 7-101, 7-102). link_sts_t: eq[1], eq[0], enh_ctrl;
    # eq_sts_t: 16 presets, precode request, precoding on, Phase 3, 2, 1 successful, complete
    for _ in range(20):
        e = [dict(pre=[rng.randrange(16) for _ in range(16)], b=rng.getrandbits(6)) for _ in range(2)]
        enh = rng.randrange(4)
        v = 0
        for r in (1, 0):
            v = v << 64 | sum(p << 4 * i for i, p in enumerate(e[r]["pre"]))
            v = v << 6 | e[r]["b"]
        rt = rng.getrandbits(2)                      # {Two Retimers, Retimer} Presence Detected: Link Status 2 bits 7:6
        dut.link_sts_i.value = rt << 142 | v << 2 | enh
        await RisingEdge(dut.clk)
        b = [x["b"] for x in e]
        assert await c.rd(0x19C) == (b[0] & 0xF) | enh << 6 | (b[0] >> 4 & 1) << 8 | (b[0] >> 5) << 9 | int(enh == 2) << 10
        assert await c.rd(0x1CC) == (b[1] & 0xF) | (b[1] >> 4) << 5 | int(enh == 2) << 7
        assert await c.rd(0x80) >> 22 & 3 == rt
        for r, off in ((0, 0x1B0), (1, 0x1D0)):
            for l in range(16):
                assert await c.rd(off + (l & ~3)) >> 8 * (l & 3) & 0xFF == e[r]["pre"][l] << 4, (r, l)
    dut.link_sts_i.value = 0
    dut.eq_request_i.value = 2
    await RisingEdge(dut.clk)
    dut.eq_request_i.value = 0
    await RisingEdge(dut.clk)
    assert await c.rd(0x1CC) == 1 << 4 and await c.rd(0x19C) == 0
    await c.wr(0x1CC, 1 << 4)
    assert await c.rd(0x1CC) == 0

    # ---- Flit Logging: status inputs, and the write-1 bits as pulses (§7.7.8)
    st = [rng.getrandbits(32) for _ in range(12)]                       # log 1, log 2, flits, ...
    lanes = [rng.getrandbits(16) for _ in range(16)]
    cw, ig, cnt, inv = 4, 1, 0xA7, 0xBEEF
    v = (st[0] << 32 | st[1]) << 3 | cw
    v = (v << 1 | ig) << 8 | cnt
    v = (v << 32 | st[2]) << 16 | inv
    dut.flog_i.value = v << 256 | sum(x << 16 * i for i, x in enumerate(lanes))
    await RisingEdge(dut.clk)
    assert (await c.rd(0x1E4), await c.rd(0x1E8), await c.rd(0x1F4), await c.rd(0x1F8)) == (st[0], st[1], st[2], inv)
    assert await c.rd(0x1EC) == cw << 16 | ig << 19 | cnt << 24
    assert [await c.rd(0x1FC + 4 * i) for i in range(8)] == [lanes[2 * i] | lanes[2 * i + 1] << 16 for i in range(8)]
    pulses = []

    async def pulse_watch():
        while True:
            await ReadOnly()
            x = int(dut.flog_o.value)                                  # ..., fber_en, fber_clr, gran[2], log_pop, int_clr
            pulses.append((x >> 4 & 1, x >> 1 & 1, x & 1))
            await RisingEdge(dut.clk)
    w = cocotb.start_soon(pulse_watch())
    for off, val, be in ((0x1F0, 2, 1), (0x1E4, 1, 1), (0x1EC, 1 << 19, 4), (0x1E4, 0, 1), (0x1EC, 0xFFF, 3)):
        await c.wr(off, val, be)
    await ClockCycles(dut.clk, 2)
    w.cancel()
    assert [sum(p[i] for p in pulses) for i in range(3)] == [1, 1, 1], "write-1 bits: one pulse each"
    await c.wr(0x1EC, 0)
    dut.flog_i.value = 0

    # ---- Device Status 3: Initial Link Width once per DL_Up; Segment with every Configuration Write (Table 7-110)
    dut.link_width_i.value = 8
    dut.dl_up_i.value = 1
    await ClockCycles(dut.clk, 2)
    dut.link_width_i.value = 2
    for dsv, seg in ((1, 0x5A), (0, 0x33), (1, 0xC3)):
        dut.req_seg_i.value = dsv << 8 | seg
        await c.wr(0x0C, 0, 0)
        await RisingEdge(dut.clk)
        assert await c.rd(0x22C) == 3 | dsv << 3 and int(dut.own_seg_o.value) == (0x100 | seg) * dsv
    dut.link_width_i.value = LINK_WIDTH
    assert int(dut.eq_byp_dis_o.value) == 0
    await c.wr(0x198, 3)
    await RisingEdge(dut.clk)
    assert int(dut.eq_byp_dis_o.value) == 1 and await c.rd(0x198) == 1, "No Equalization Needed Disable is not supported"
    await c.wr(0x198, 0)

    # ---- RW1C: UR Detected set by hardware, cleared only by writing 1 (§7.5.3.5). det_ur is a field of err_set_t
    ur = 1 << (14 * 32 + 5 + 1 + 5 + 1 + 1)
    dut.err_set_i.value = ur
    await RisingEdge(dut.clk)
    dut.err_set_i.value = 0
    await RisingEdge(dut.clk)
    assert await c.rd(0x58) >> 19 & 1, "UR Detected not set"
    await c.wr(0x58, 0, 0xC)                                        # writing 0 leaves it
    assert await c.rd(0x58) >> 19 & 1
    await c.wr(0x58, 1 << 19, 0x4)                                  # writing 1 clears it
    assert not await c.rd(0x58) >> 19 & 1
    dut.tx_pending_i.value = 1
    await RisingEdge(dut.clk)
    assert await c.rd(0x58) >> 21 & 1, "Transactions Pending"
    dut.tx_pending_i.value = 0

    # ---- link status inputs (§7.5.3.8, §7.5.3.20)
    dut.link_width_i.value = 16
    dut.flit_mode_i.value = 0
    await RisingEdge(dut.clk)
    assert (await c.rd(0x60)) >> 20 & 0x3F == 16
    assert not (await c.rd(0x80)) >> 26 & 1

    # ---- BARs: size discovery and base outputs (§7.5.1.2.1)
    await c.wr(0x10, 0xFFFFFFFF)
    await c.wr(0x14, 0xFFFFFFFF)
    assert await c.rd(0x10) == ((0xFFFFFFFF << BAR0_BITS) & 0xFFFFFFFF) | 0xC
    assert await c.rd(0x14) == 0xFFFFFFFF
    await c.wr(0x10, 0x1234_5678)
    await c.wr(0x14, 0x0000_0002)
    await c.wr(0x18, 0x8765_4321)
    await RisingEdge(dut.clk)
    assert int(dut.bar0_base_o.value) == (0x2_1234_5678 >> BAR0_BITS) << BAR0_BITS
    assert int(dut.bar2_base_o.value) == (0x8765_4321 >> BAR2_BITS) << BAR2_BITS

    # ---- control outputs follow the registers
    await c.wr(0x04, 0x6, 0x1)
    await c.wr(0x58, 0x5 << 5 | 0x3 << 12, 0x3)
    await RisingEdge(dut.clk)
    assert int(dut.mse_o.value) == 1 and int(dut.bme_o.value) == 1
    assert int(dut.mps_o.value) == 5 and int(dut.mrrs_o.value) == 3

    # ---- Bus / Device Number captured from every Type 0 Configuration Write (§2.2.6.2)
    for _ in range(5):
        bus, dev = rng.randrange(256), rng.randrange(32)
        await c.wr(0x0C, 0, 0x0, dest=bus << 8 | dev << 3)       # byte enables 0: no register change
        await RisingEdge(dut.clk)
        assert int(dut.own_id_o.value) == bus << 8 | dev << 3, "Bus / Device Number not captured"
    v = await c.rd(0x00)                                            # reads do not capture
    assert v == VID | DID << 16
    dut._log.info("%d register checks", checked)


def test_cfg():
    run_cocotb(filelist="rtl/ctrl/cfg/cfg.f", toplevel="p6_cfg", test_module="dv.test.cfg.test_cfg",
               build_name="p6_cfg", expect_tests=1, extra_env={"CFG_SEED": os.environ.get("SEED", "1")})
