"""The C firmware (fw/), built for this computer.

  build()       compiles it to a shared library
  HostFirmware  the library with the functions of the hardware access layer in Python
  CFirmware     one PHY of a simulation: the firmware runs in its own thread, its register accesses and waits take
                simulated time, its computing takes none
"""

from __future__ import annotations

import ctypes
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

from dv.common.runner import REPO_ROOT
from dv.phy.csr import PhyCsr

SOURCES = ("fw/drivers/lane.c", "fw/seq/phy_fw.c", "fw/test/host.c")
SEQUENCES = ("", "train", "to_pam4", "evaluate", "retrain", "follow", "eq_end")
M32 = 0xFFFFFFFF


class State(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("rate", "trained", "pam4", "attempt", "ctle", "stopped", "running", "eq_mode")]


@lru_cache(maxsize=1)
def build() -> ctypes.CDLL:
    out = REPO_ROOT / "build" / "fw"
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as tmp:                # tests run in parallel: each builds its own
        so = Path(tmp) / "host.so"
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Wconversion", "-Werror", "-O2", "-shared", "-fPIC",
                        "-o", str(so), *(str(REPO_ROOT / s) for s in SOURCES)], check=True)
        lib = ctypes.CDLL(str(so))
    lib.host_new.argtypes, lib.host_new.restype = [ctypes.c_uint], ctypes.c_void_p
    lib.host_free.argtypes = [ctypes.c_void_p]
    lib.host_poll.argtypes, lib.host_poll.restype = [ctypes.c_void_p, ctypes.c_uint], ctypes.c_uint32
    lib.host_state.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.POINTER(State)]
    lib.phy_isqrt.argtypes, lib.phy_isqrt.restype = [ctypes.c_uint64], ctypes.c_uint32
    lib.phy_figure_of_merit.argtypes = [ctypes.c_uint32, ctypes.c_bool]
    return lib


class HostFirmware:
    """All calls must come from one thread. An exception in a function given here is raised again by poll()."""

    def __init__(self, lanes: int, read, write, now, sleep):
        self.lib, self.n, self.failed = build(), lanes, None

        def guard(fn):
            def call(*a):
                if self.failed is None:
                    try:
                        return (fn(*a) or 0) & M32
                    except BaseException as e:                       # cannot pass through C
                        self.failed = e
                return 0
            return call

        self.keep = (ctypes.CFUNCTYPE(ctypes.c_uint32, ctypes.c_uint, ctypes.c_uint32)(guard(read)),
                     ctypes.CFUNCTYPE(None, ctypes.c_uint, ctypes.c_uint32, ctypes.c_uint32)(guard(write)),
                     ctypes.CFUNCTYPE(ctypes.c_uint32)(guard(now)), ctypes.CFUNCTYPE(None, ctypes.c_uint32)(guard(sleep)))
        self.lib.host_connect(*self.keep)
        self.fw = self.lib.host_new(lanes)

    def poll(self) -> int:
        ns = self.lib.host_poll(self.fw, self.n)
        if self.failed is not None:
            raise self.failed
        return ns

    def state(self, lane: int) -> State:
        s = State()
        self.lib.host_state(self.fw, lane, ctypes.byref(s))
        return s

    def close(self) -> None:
        self.lib.host_free(self.fw)


class LaneView:
    """What the tests look at, with the names of firmware_model.PhyFirmware."""

    def __init__(self, csr: PhyCsr):
        self.csr = csr
        self.trained = self.pam4 = False
        self.rate = self.attempt = self.ctle = self.stopped = self.running = 0
        self.since = 0.0
        self.eq_since = None                                         # None: not in equalization mode
        self.times: dict[str, list[float]] = {}

    def update(self, s: State, now: float, log) -> None:
        if s.running != self.running:
            if self.running and s.stopped == self.stopped:
                name = SEQUENCES[self.running] + (" failed" if s.attempt != self.attempt else "")
                self.times.setdefault(name, []).append(now - self.since)
                if name != "follow":
                    log("C firmware: %s, %.0f ns, CTLE %d", name, now - self.since, s.ctle)
            elif self.running and SEQUENCES[self.running] != "follow":
                log("C firmware: %s stopped at rate %d", SEQUENCES[self.running], s.rate)
            self.since = now
        self.eq_since = now if s.eq_mode else None
        self.rate, self.trained, self.pam4 = s.rate, bool(s.trained), bool(s.pam4)
        self.attempt, self.ctle, self.stopped, self.running = s.attempt, s.ctle, s.stopped, s.running


class CFirmware:
    def __init__(self, csrs: list[PhyCsr], log=lambda *a: None):
        self.lanes = [LaneView(c) for c in csrs]
        self.log, self.stop, self.accesses = log, False, 0

    async def run(self) -> None:
        from cocotb.task import bridge
        await bridge(self._thread)()

    def _thread(self) -> None:
        from cocotb.task import resume
        from cocotb.triggers import Timer
        from cocotb.utils import get_sim_time

        # Time only passes while this thread waits in one of these functions: each returns the time at its end.
        @resume
        async def access(wr: int, lane: int, addr: int, data: int) -> tuple[int, float]:
            v = await self.lanes[lane].csr._access(wr, addr, data)
            return v, get_sim_time("ns")

        @resume
        async def wait(ns: int) -> float:
            await Timer(ns, unit="ns")
            return get_sim_time("ns")

        t = wait(1)

        def read(lane: int, addr: int) -> int:
            nonlocal t
            v, t = access(0, lane, addr, 0)
            self.accesses += 1
            return v

        def write(lane: int, addr: int, v: int) -> None:
            nonlocal t
            _, t = access(1, lane, addr, v)
            self.accesses += 1

        def sleep(ns: int) -> None:
            nonlocal t
            t = wait(ns)

        fw = HostFirmware(len(self.lanes), read, write, lambda: int(t), sleep)
        while not self.stop:
            ns = fw.poll()
            for l, view in enumerate(self.lanes):
                view.update(fw.state(l), t, self.log)
            if ns:
                sleep(ns)
        fw.close()
