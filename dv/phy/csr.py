"""Register model of the PHY for tests: names, addresses and fields come from defs/regs/phy_csr.rdl.

    csr = PhyCsr(dut, clk)
    await csr.write("rx_ctrl", det=2, kp=7)         # other fields of the register keep their value
    st = await csr.read("rx_status")                # {"busy": 0, "eye_done": 1, ...}
"""

from __future__ import annotations

from functools import lru_cache

from cocotb.triggers import FallingEdge, Lock
from systemrdl import RDLCompiler
from systemrdl.node import RegNode

from dv.common.runner import REPO_ROOT

SIGNED = {"d1", "beta", "integ", "offset", "err", "t0", "t1", "t2", "t3"}


@lru_cache(maxsize=1)
def registers() -> dict[str, tuple[int, dict[str, tuple[int, int, bool, bool]]]]:
    """Register -> (address, field -> (low bit, width, software can write, software can read))."""
    rdl = RDLCompiler()
    rdl.compile_file(str(REPO_ROOT / "defs/regs/phy_csr.rdl"))
    out = {}
    for node in rdl.elaborate().top.descendants(unroll=True):
        if isinstance(node, RegNode):
            name = node.get_path_segment().replace("[", "").replace("]", "")
            out[name] = (node.absolute_address, {f.inst_name: (f.low, f.width, f.is_sw_writable, f.is_sw_readable)
                                                 for f in node.fields()})
    return out


class PhyCsr:
    def __init__(self, dut, clk, prefix: str = "csr_"):
        self.clk = clk
        self.lock = Lock()                # one access at a time: a test may read while the firmware works
        self.sig = {n: getattr(dut, prefix + n) for n in ("req_i", "wr_i", "addr_i", "wdata_i", "ack_o", "rdata_o")}
        self.shadow = {name: 0 for name in registers()}
        self.sig["req_i"].value = 0

    async def _access(self, wr: int, addr: int, data: int) -> int:
        async with self.lock:
            return await self._bus(wr, addr, data)

    async def _bus(self, wr: int, addr: int, data: int) -> int:
        s = self.sig
        await FallingEdge(self.clk)
        s["req_i"].value, s["wr_i"].value, s["addr_i"].value, s["wdata_i"].value = 1, wr, addr, data
        await FallingEdge(self.clk)
        s["req_i"].value = 0
        for _ in range(4):
            if int(s["ack_o"].value):
                return int(s["rdata_o"].value)
            await FallingEdge(self.clk)
        raise AssertionError(f"no answer from register {addr:#x}")

    async def write(self, reg: str, **fields: int) -> None:
        addr, defs = registers()[reg]
        v = self.shadow[reg]
        for name, val in fields.items():
            low, width, writable, _ = defs[name]
            assert writable and -(1 << (width - 1)) <= val < 1 << width, (reg, name, val)
            v = v & ~(((1 << width) - 1) << low) | (val & ((1 << width) - 1)) << low
        self.shadow[reg] = 0 if reg in ("rx_cmd", "pipe_cmd") else v         # commands clear themselves
        await self._access(1, addr, v)

    async def read_raw(self, reg: str) -> int:
        return await self._access(0, registers()[reg][0], 0)

    async def read(self, reg: str) -> dict[str, int]:
        raw = await self.read_raw(reg)
        out = {}
        for name, (low, width, _, readable) in registers()[reg][1].items():
            if readable:
                v = raw >> low & ((1 << width) - 1)
                out[name] = v - (1 << width) if name in SIGNED and v >> (width - 1) else v
        return out

    async def write_taps(self, taps) -> None:
        for r in range(3):
            await self.write(f"rx_taps{r}", **{f"t{i}": int(taps[4 * r + i]) for i in range(4)})

    async def read_taps(self) -> list[int]:
        return [v for r in range(3) for v in (await self.read(f"rx_taps_now{r}")).values()]

    async def settle(self, limit: int = 200) -> None:
        """Wait until the receiver has every setting and command."""
        for _ in range(limit):
            if not (await self.read("rx_status"))["busy"]:
                return
        raise AssertionError("settings do not reach the receiver")
