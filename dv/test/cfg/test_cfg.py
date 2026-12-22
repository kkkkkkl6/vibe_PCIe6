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
    # §7.5.1.2.3 Subsystem Vendor ID / Subsystem ID (RO)
    0x2C: (VID | DID << 16, 0, 0),
    # §7.5.1.1.11 Capabilities Pointer = 40h
    0x34: (0x40, 0, 0),
    # §7.5.1.1.12-13 Interrupt Line RW; Interrupt Pin 0 (no INTx)
    0x3C: (0, 0xFF, 0),
    # §7.5.2.1 PM Capability: ID 01h, next 50h, Version 011b, no D1 / D2, no PME
    0x40: (0x01 | 0x50 << 8 | 0x3 << 16, 0, 0),
    # §7.5.2.2 PMCSR: PowerState [1:0] RW (only D0 / D3hot accepted), No_Soft_Reset [3] = 1
    0x44: (0x8, 0x3, 0),
    # §7.5.3.1-2 PCI Express Capability: ID 10h, last, Version 2, Endpoint (0000b), Flit Mode Supported [15]
    0x50: (0x10 | (0x2 | 1 << 15) << 16, 0, 0),
    # §7.5.3.3 Device Capabilities: MPS Supported 010b (512 B), Extended Tag [5], Role-Based Error
    # Reporting [15] (must be 1)
    0x54: (0x2 | 1 << 5 | 1 << 15, 0, 0),
    # §7.5.3.4 Device Control: error reporting enables [3:0], Relaxed Ordering [4] (default 1), MPS
    # [7:5] (default 000b), Extended Tag [8], No Snoop [11] (default 1), MRRS [14:12] (default 010b)
    # RW; Phantom [9], Aux Power [10], Initiate FLR [15] 0 (not supported).
    # §7.5.3.5 Device Status: error detected bits [19:16] RW1C, Transactions Pending [21] RO
    0x58: (1 << 4 | 1 << 8 | 1 << 11 | 0x2 << 12, 0x79FF, 0xF << 16),
    # §7.5.3.6 Link Capabilities: Max Link Speed 0110b (64.0 GT/s), Max Link Width, ASPM Optionality
    # Compliance [22] = 1, no ASPM, Port Number 0
    0x5C: (0x6 | MAX_WIDTH << 4 | 1 << 22, 0, 0),
    # §7.5.3.7 Link Control: ASPM Control [1:0], RCB [3], Common Clock [6], Extended Synch [7] RW.
    # §7.5.3.8 Link Status: Current Link Speed, Negotiated Link Width from the link (set in the test)
    0x60: (None, 0xCB, 0),
    # §7.5.3.15 Device Capabilities 2: 10-Bit Tag Completer [16] / Requester [17] Supported,
    # Extended Fmt Field Supported [20]
    0x74: (1 << 16 | 1 << 17 | 1 << 20, 0, 0),
    # §7.5.3.16 Device Control 2: 10-Bit Tag Requester Enable [12] RW
    0x78: (0, 1 << 12, 0),
    # §7.5.3.18 Link Capabilities 2: Supported Link Speeds Vector [7:1]: bits 0, 4, 5 = 2.5, 32.0, 64.0 GT/s
    0x7C: (1 << 1 | 1 << 5 | 1 << 6, 0, 0),
    # §7.5.3.19 Link Control 2: Target Link Speed [3:0] (default: highest supported = 0110b), Enter
    # Compliance [4], HW Autonomous Speed Disable [5], Transmit Margin [9:7], Enter Modified
    # Compliance [10], Compliance SOS [11], Compliance Preset [15:12] RW; Selectable De-emphasis [6]
    # is for Downstream Ports only. §7.5.3.20 Link Status 2: Flit Mode Status [10] from the link
    0x80: (None, 0xFFBF, 0),
}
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
              "ur_det_i"):
        getattr(dut, s).value = 0
    dut.link_speed_i.value = LINK_SPEED
    dut.link_width_i.value = LINK_WIDTH
    dut.flit_mode_i.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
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
    await c.wr(0x44, 0x0)
    assert await c.rd(0x44) & 0x3 == 0x0

    # ---- RW1C: UR Detected set by hardware, cleared only by writing 1 (§7.5.3.5)
    dut.ur_det_i.value = 1
    await RisingEdge(dut.clk)
    dut.ur_det_i.value = 0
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
