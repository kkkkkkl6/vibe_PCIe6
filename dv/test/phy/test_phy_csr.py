"""PHY Lane registers and their way to the receiver clock (p6_phy_lane_csr), at several clock ratios.

  Registers  every field: reset value, write and read back, bits without a field read 0, no effect on other registers
  Settings   random writes: the receiver side only ever shows sets that existed in the registers, and ends with the last
  Commands   each load / eye_start gives one pulse of one clock with the settings of its moment; commands given while
             one is on its way are not lost; busy covers the whole way
  Reset      the first snapshot after a reset of the receiver clock domain gives one load, also with a command before it.
             Settings and commands written at any time around such a reset: busy stays 1 until the receiver has them, and no
             command is lost: one not confirmed before the reset comes (again) after it
  PIPE side  requests stay until they are answered, are not shown again while the answer is on its way; a figure of merit
             counts only for the open evaluation, train_done only for the open training; state bits
  Status     values that change together arrive together; eye_done of an old measurement is never shown for a new one
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge, Timer
from cocotb.utils import get_sim_time

from dv.common.runner import run_cocotb
from dv.phy.csr import PhyCsr, registers

RATIOS = ((1000, 1000), (1000, 12_800), (16_000, 1000), (1000, 1006), (3700, 2900))      # register, receiver clock, ps
STATUS_IN = {"eye_done_i": 1, "agc_settled_i": 1, "taps_i": 96, "d1_i": 6, "vga_i": 6, "phase_i": 6, "agc_level_i": 18,
             "integ_i": 27, "eye_up_i": 30, "eye_down_i": 30, "eye_mse_i": 34, "eye_near_i": 21,
             "eye_sum_i": 28}
SETTINGS = {"rx_ctrl": ("det", "pam4", "run_ffe", "run_dfe", "run_agc", "stable", "mu", "kp", "ki", "beta"),
            "rx_start": ("d1", "vga", "ctle", "offset"), "rx_freq": ("integ",), "agc_hi": ("total",), "agc_lo": ("total",), "eye_ctrl": ("len", "off")}
OUT = {("rx_freq", "integ"): "freq_o", ("agc_hi", "total"): "agc_hi_o", ("agc_lo", "total"): "agc_lo_o", ("eye_ctrl", "len"): "eye_len_o",
       ("eye_ctrl", "off"): "eye_off_o"}


PIPE_IN = ("cal_go_i", "train_start_i", "eval_start_i", "abort_i", "eval_i", "invalid_i", "in_progress_i", "restricted_i",
           "p0_i", "standby_i", "rx_idle_i", "rate_i", "far_fs_i", "far_lf_i")


async def start(dut, ratio: tuple[int, int], rng: random.Random, pclk: int = 1000) -> tuple[PhyCsr, list[Clock]]:
    for name in STATUS_IN:
        getattr(dut, name).value = 0
    for name in PIPE_IN:
        getattr(dut, name).value = 0
    dut.rst_n.value = dut.rx_rst_n.value = dut.prst_n.value = 0
    csr = PhyCsr(dut, dut.clk, prefix="")
    clocks = [Clock(dut.clk, ratio[0], unit="ps"), Clock(dut.rx_clk, ratio[1], unit="ps"),
              Clock(dut.pclk, pclk, unit="ps")]
    clocks[2].start()
    clocks[0].start()
    await Timer(rng.randrange(1, 1000), unit="ps")
    clocks[1].start()
    await Timer(5 * max(*ratio, pclk), unit="ps")
    await FallingEdge(dut.clk)
    dut.rst_n.value = dut.rx_rst_n.value = dut.prst_n.value = 1
    return csr, clocks


def seen_settings(dut) -> tuple[int, ...]:
    """What the receiver sees, in the order of expected()."""
    vals = [int(getattr(dut, OUT.get((r, f), f + "_o")).value) for r, fs in SETTINGS.items() for f in fs]
    return (*vals, int(dut.taps_o.value))


def expected(csr: PhyCsr) -> tuple[int, ...]:
    regs = registers()
    vals = []
    for r, fs in SETTINGS.items():
        for f in fs:
            low, width, *_ = regs[r][1][f]
            vals.append(csr.shadow[r] >> low & ((1 << width) - 1))
    return (*vals, sum(csr.shadow[f"rx_taps{i}"] << 32 * i for i in range(3)))


def random_write(csr: PhyCsr, rng: random.Random):
    names = [*SETTINGS, "rx_taps0", "rx_taps1", "rx_taps2"]
    reg = rng.choice(names)
    fields = {f: rng.getrandbits(w) for f, (_, w, wr, _) in registers()[reg][1].items() if wr and rng.random() < 0.8}
    return csr.write(reg, **fields)


@cocotb.test()
async def register_access(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    csr, clocks = await start(dut, RATIOS[0], rng)
    regs = registers()
    writable = {r: sum(((1 << w) - 1) << low for low, w, wr, rd in f.values() if wr and rd) for r, (_, f) in regs.items()}
    assert len({a for a, _ in regs.values()}) == len(regs) == 30
    for reg in regs:
        assert await csr.read_raw(reg) == 0, reg                    # all status inputs are 0
    want = {r: 0 for r in regs}
    for pattern in (0xFFFFFFFF, 0xA5A5A5A5, 0x5A5A5A5A, None):
        for reg in regs:
            v = rng.getrandbits(32) if pattern is None else pattern
            await csr._access(1, regs[reg][0], v)                   # also to read-only registers
            want[reg] = v & writable[reg]
            if rng.random() < 0.3:
                other = rng.choice([r for r in regs if r != "rx_status"])
                got = await csr.read_raw(other)
                if other == "pipe_status":                          # a command to the PIPE side may be on its way
                    got &= ~(1 << regs[other][1]["busy"][0])
                assert got == want[other], other
        await csr.settle()
        for _ in range(200):
            if not (await csr.read("pipe_status"))["busy"]:
                break
        for reg in regs:
            assert await csr.read_raw(reg) == want[reg], reg
    for c in clocks:
        c.stop()


@cocotb.test()
async def settings_and_commands(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    for ratio in RATIOS:
        csr, clocks = await start(dut, ratio, rng)
        history = {expected(csr)}
        pulses: dict[str, list[tuple[int, ...]]] = {"load": [], "eye_start": []}
        shown = set()

        async def watch():
            while True:
                await FallingEdge(dut.rx_clk)
                now = seen_settings(dut)
                # expected(): the write that is just being made, its registers may already have the new value
                assert now in history or now == expected(csr), "a mix of old and new settings"
                shown.add(now)
                for name, got in pulses.items():
                    if int(getattr(dut, name + "_o").value):
                        got.append(now)

        task = cocotb.start_soon(watch())
        await Timer(12 * max(ratio), unit="ps")
        assert [len(v) for v in pulses.values()] == [1, 0]              # the load after the reset
        pulses["load"].clear()
        sent = {"load": 0, "eye_start": 0}
        for _ in range(60):
            for _ in range(rng.randint(1, 4)):
                await random_write(csr, rng)
                history.add(expected(csr))
            if rng.random() < 0.7:
                name = rng.choice(("load", "eye_start"))
                n0 = len(pulses[name])
                await csr.write("rx_cmd", **{name: 1})
                sent[name] += 1
                want = expected(csr)
                assert (await csr.read("rx_status"))["busy"] == 1
                await csr.settle()
                assert len(pulses[name]) == n0 + 1 and pulses[name][-1] == want, (ratio, name)
            else:
                await csr.settle()
            assert seen_settings(dut) == expected(csr), ratio
        assert {k: len(v) for k, v in pulses.items()} == sent and len(shown) > 40
        # two commands of one kind, the second while the first is on its way: two pulses; both kinds at once: one each
        n0 = {k: len(v) for k, v in pulses.items()}
        await csr.write("rx_cmd", load=1)
        await csr.write("rx_cmd", load=1)
        await csr.write("rx_cmd", load=1, eye_start=1)
        await csr.settle()
        extra = {k: len(v) - n0[k] for k, v in pulses.items()}
        assert extra["eye_start"] == 1 and 2 <= extra["load"] <= 3, extra
        task.cancel()
        for c in clocks:
            c.stop()
        await Timer(50, unit="ns")


@cocotb.test()
async def busy_at_once(dut):
    """A read in the clock right after a write already shows busy: firmware that writes and polls is safe."""
    rng = random.Random(cocotb.RANDOM_SEED)
    csr, _ = await start(dut, RATIOS[0], rng)
    status = registers()["rx_status"][0]
    for reg, value in (("rx_cmd", 1), ("rx_cmd", 2), ("agc_hi", 5)):
        await csr.settle()
        await FallingEdge(dut.clk)
        dut.req_i.value, dut.wr_i.value, dut.addr_i.value, dut.wdata_i.value = 1, 1, registers()[reg][0], value
        await FallingEdge(dut.clk)
        dut.wr_i.value, dut.addr_i.value = 0, status                # the read follows without a gap
        await ReadOnly()                                            # the answer the bus master takes at the clock edge
        assert int(dut.ack_o.value) == 1 and int(dut.rdata_o.value) & 1 == 1, reg
        await FallingEdge(dut.clk)
        dut.req_i.value = 0


@cocotb.test()
async def status_as_a_set(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    for ratio in RATIOS:
        csr, clocks = await start(dut, ratio, rng)
        count = 0

        async def receiver():
            """All status values follow one counter; a measurement takes 30 clocks."""
            nonlocal count
            left = 0
            stop = False
            while True:
                await FallingEdge(dut.rx_clk)
                count = (count + 1) % (1 << 18)
                dut.agc_level_i.value = count
                dut.integ_i.value = count
                dut.eye_near_i.value = count
                if stop:                             # as p6_phy_eye_mon: done falls with the clock that takes start
                    dut.eye_done_i.value = 0
                    left, stop = 30, False
                elif left:
                    left -= 1
                    if left == 0:
                        dut.eye_done_i.value = 1
                        dut.eye_mse_i.value = count
                stop = int(dut.eye_start_o.value) == 1

        task = cocotb.start_soon(receiver())
        last = -1
        for _ in range(60):
            await csr.write("rx_cmd", eye_start=1)
            started = count
            for _ in range(5000):
                if (await csr.read("rx_status"))["eye_done"]:
                    break
            else:
                raise AssertionError("eye_done does not come")
            end = (await csr.read("eye_mse_lo"))["mse"]
            assert end >= started + 30 and end != last, "eye_done of an old measurement"      # the counter only grows
            last = end
        task.cancel()
        # one value in every field, all bits: 1s, 0s and random, each field at its place
        for _ in range(12):
            vals = {n: rng.choice((0, (1 << w) - 1, rng.getrandbits(w))) for n, w in STATUS_IN.items()}
            await FallingEdge(dut.rx_clk)
            for n, v in vals.items():
                getattr(dut, n).value = v
            await Timer(30 * max(ratio), unit="ps")
            got = {"taps_i": sum([await csr.read_raw(f"rx_taps_now{r}") << 32 * r for r in range(3)]),
                   "agc_level_i": await csr.read_raw("agc_level"), "integ_i": await csr.read_raw("cdr_freq"),
                   "eye_near_i": await csr.read_raw("eye_near"), "eye_sum_i": await csr.read_raw("eye_sum"),
                   "eye_mse_i": await csr.read_raw("eye_mse_lo") | await csr.read_raw("eye_mse_hi") << 32}
            now, st = await csr.read_raw("rx_now"), await csr.read("rx_status")
            got |= {"d1_i": now & 0x3F, "vga_i": now >> 8 & 0x3F, "phase_i": now >> 16 & 0x3F,
                    "eye_done_i": st["eye_done"], "agc_settled_i": st["agc_settled"]}
            eyes = [await csr.read_raw(f"eye{i}") for i in range(3)]
            got |= {"eye_up_i": sum((e & 0x3FF) << 10 * i for i, e in enumerate(eyes)),
                    "eye_down_i": sum((e >> 16 & 0x3FF) << 10 * i for i, e in enumerate(eyes))}
            assert got == vals, ratio
        # receiver clock stopped: status and settings stay, busy shows that a command does not arrive
        clocks[1].stop()
        await ClockCycles(dut.clk, 20)
        await csr.write("rx_cmd", load=1)
        await ClockCycles(dut.clk, 200)
        assert (await csr.read("rx_status"))["busy"] == 1
        clocks[0].stop()
        await Timer(50, unit="ns")


@cocotb.test()
async def receiver_reset(dut):
    """Reset of the receiver clock domain alone (rate change): one load with the settings, no eye_start."""
    rng = random.Random(cocotb.RANDOM_SEED)
    csr, _ = await start(dut, (4000, 1000), rng)
    seen: list[str] = []

    async def watch():
        while True:
            await FallingEdge(dut.rx_clk)
            seen.extend(n for n in ("load", "eye_start") if int(getattr(dut, n + "_o").value))

    cocotb.start_soon(watch())
    for k in range(12):
        for _ in range(k % 4):                                       # an even or odd number of commands before
            await csr.write("rx_cmd", load=1, eye_start=1)
            await csr.settle()
        await FallingEdge(dut.rx_clk)
        dut.rx_rst_n.value = 0
        await random_write(csr, rng)
        await Timer(rng.randint(5, 60), unit="ns")
        seen.clear()
        await FallingEdge(dut.rx_clk)
        dut.rx_rst_n.value = 1
        await csr.settle()
        await Timer(60, unit="ns")
        assert seen == ["load"] and seen_settings(dut) == expected(csr), (k, seen)
        await csr.write("rx_cmd", eye_start=1)                       # and commands work as before
        await csr.settle()
        assert seen == ["load", "eye_start"], k


@cocotb.test()
async def writes_around_reset(dut):
    """phy_csr.md §3, "Receiver reset": eye_start, load or a setting, 40 clocks before to 40 clocks after the reset starts."""
    rng = random.Random(cocotb.RANDOM_SEED)
    seen = {"before": 0, "during": 0, "after": 0, "again": 0, "arrived": 0}
    for ratio in ((4000, 1000), (1000, 1000), (1000, 12_800), (3700, 2900)):
        csr, clocks = await start(dut, ratio, rng)
        slow = max(ratio)
        pulses: list[tuple[str, int]] = []
        t_up = t_down = 0                                             # end and start of the last reset

        async def watch():
            while True:
                await FallingEdge(dut.rx_clk)
                pulses.extend((n, get_sim_time("ps")) for n in ("load", "eye_start") if int(getattr(dut, n + "_o").value))

        async def reset(delay: int, length: int):
            nonlocal t_up, t_down
            await Timer(delay, unit="ps")
            await FallingEdge(dut.rx_clk)
            t_up, t_down = None, get_sim_time("ps")
            dut.rx_rst_n.value = 0
            await Timer(length, unit="ps")
            await FallingEdge(dut.rx_clk)
            dut.rx_rst_n.value = 1
            t_up = get_sim_time("ps")

        task = cocotb.start_soon(watch())
        for k in range(120):
            await csr.settle(2000)
            await Timer(rng.randrange(20 * slow), unit="ps")
            what = ("eye_start", "load", "setting")[k % 3]
            down = cocotb.start_soon(reset(rng.randrange(1, 40 * slow), rng.randrange(6 * slow, 40 * slow)))
            await Timer(rng.randrange(1, 60 * slow), unit="ps")
            pulses.clear()
            t0, was_down, old = get_sim_time("ps"), t_up is None, t_up
            await random_write(csr, rng)
            if what != "setting":
                await csr.write("rx_cmd", **{what: 1})
            for _ in range(4000):
                now_down = t_up is None
                if not (await csr.read("rx_status"))["busy"]:
                    break
            else:
                raise AssertionError((ratio, k, what, "busy does not end"))
            assert not (now_down and t_up is None), (ratio, k, what, "busy = 0 while the receiver is in reset")
            hit = t_up is not None and (was_down or t_up != old)      # a reset ended while busy was 1
            if t_up is not None:
                assert seen_settings(dut) == expected(csr), (ratio, k, what, "busy = 0, but the settings are not there")
                if what != "setting":
                    n = [t for p, t in pulses if p == what]
                    assert n, (ratio, k, what, "lost")
                    if hit and n[-1] < t_up:                          # only one that arrived before it may be missing after it
                        assert n[-1] < t_down - 1.5 * ratio[1], (ratio, k, what, "not given again after the reset")
                        seen["arrived"] += 1
                    elif hit:
                        seen["again"] += len(n) > 1
            seen["during" if was_down else "before" if hit else "after"] += 1
            await down
        task.cancel()
        for c in clocks:
            c.stop()
        await Timer(100, unit="ns")
    dut._log.info("%s", seen)
    assert min(seen["before"], seen["during"], seen["after"]) >= 20


@cocotb.test()
async def pipe_side(dut):
    rng = random.Random(cocotb.RANDOM_SEED)
    for pclk in (1000, 2000, 16_000):
        csr, clocks = await start(dut, (4000, 1000), rng, pclk)
        got: list[tuple[str, int]] = []

        async def watch():
            while True:
                await FallingEdge(dut.pclk)
                for n in ("cal_done", "train_done", "fom_valid"):
                    if int(getattr(dut, n + "_o").value):
                        got.append((n, int(dut.fom_o.value) if n == "fom_valid" else 0))
                        if n == "fom_valid":
                            dut.eval_i.value = 0

        task = cocotb.start_soon(watch())

        async def pulse(name: str) -> None:
            await FallingEdge(dut.pclk)
            getattr(dut, name).value = 1
            await FallingEdge(dut.pclk)
            getattr(dut, name).value = 0

        async def abort(*others: str) -> None:
            """For one clock from edge to edge, as the flop in p6_phy_ctrl: the acknowledgment comes in the same clock."""
            await RisingEdge(dut.pclk)
            for name in ("abort_i", *others):
                getattr(dut, name).value = 1
            await RisingEdge(dut.pclk)
            for name in ("abort_i", *others):
                getattr(dut, name).value = 0
            await FallingEdge(dut.pclk)

        async def until(field: str, value: int) -> dict[str, int]:
            for _ in range(100):
                st = await csr.read("pipe_status")
                if st[field] == value:
                    return st
            raise AssertionError((field, value))

        for req, done in (("cal", "cal_done"), ("train", "train_done")):
            for _ in range(4):
                await csr.write("pipe_cmd", **{done: 1})             # an answer without a request does nothing
                await until("busy", 0)
                assert not got
                await pulse({"cal": "cal_go_i", "train": "train_start_i"}[req])
                st = await until(req, 1)
                if req == "train":
                    await csr.write("pipe_train", seq=st["train_seq"])
                await csr.write("pipe_cmd", **{done: 1})
                for _ in range(20):                                  # never shown a second time
                    assert (await csr.read("pipe_status"))[req] == 0
                await until("busy", 0)
                assert got == [(done, 0)]
                got.clear()
        for k in range(20):                                          # an abort is acknowledged, once (PIPE 7.1 Table 6-5)
            await abort()                                   # nothing to abort
            assert not got
            await pulse("train_start_i")
            st = await until("train", 1)
            if k % 2:                                                # the answer arrives at about the same time
                await csr.write("pipe_train", seq=st["train_seq"])
                await csr.write("pipe_cmd", train_done=1)
                for _ in range(rng.randint(0, 12)):
                    await FallingEdge(dut.pclk)
            await abort()
            await until("busy", 0)
            await until("train", 0)
            assert got == [("train_done", 0)], k
            got.clear()
        await abort("train_start_i")                                 # start with an abort: a new training, still open
        await until("train", 1)
        assert not got
        await abort()
        await until("train", 0)
        assert got == [("train_done", 0)]
        got.clear()
        for k in range(20):                                          # the answer to a training that has ended comes late
            await pulse("train_start_i")
            old = await until("train", 1)
            await abort()
            assert got == [("train_done", 0)]
            got.clear()
            await pulse("train_start_i")
            await csr.write("pipe_train", seq=old["train_seq"])
            await csr.write("pipe_cmd", train_done=1)
            await until("busy", 0)
            st = await until("train", 1)                             # the new one stays open
            assert not got and st["train_seq"] == (old["train_seq"] + 1) % 4096, k
            await csr.write("pipe_train", seq=st["train_seq"])
            await csr.write("pipe_cmd", train_done=1)
            await until("busy", 0)
            assert got == [("train_done", 0)], k
            got.clear()
        first = 1
        for k in range(20):
            await pulse("eval_start_i")
            dut.eval_i.value = 1                                     # rises with the number, as in p6_phy_pipe_regs
            await until("eval", 1)
            num = (await csr.read("pipe_eval"))["seq"]
            assert num == first + k, k
            fom = rng.randint(0, 255)
            newer = (1, 16, 256, 2048, 1, 16)[k // 3] if k % 3 == 2 else 0
            for _ in range(newer):                                   # the MAC has started others meanwhile: all 12 bits count
                await pulse("eval_start_i")
            await csr.write("pipe_fom", value=fom, seq=num)
            await csr.write("pipe_cmd", fom=1)
            await until("busy", 0)
            assert got == ([] if k % 3 == 2 else [("fom_valid", fom)]), k
            got.clear()
            if k % 3 == 2:
                dut.eval_i.value = 0
                await until("eval", 0)
                first += newer
                if k == 17:                                          # wrap: up to number 4095, then 0
                    for _ in range(4096 - first - k - 1):
                        await pulse("eval_start_i")
                    first = -k - 1
        for _ in range(20):                                          # state bits, as a set
            v = {n: rng.getrandbits(w) for n, w in (("invalid", 1), ("restricted", 1), ("p0", 1), ("standby", 1),
                                                    ("rx_idle", 1), ("rate", 4), ("eq", 1))}
            fs, lf = rng.getrandbits(6), rng.getrandbits(6)
            await FallingEdge(dut.pclk)
            for n, x in v.items():
                getattr(dut, {"eq": "in_progress"}.get(n, n) + "_i").value = x
            dut.far_fs_i.value, dut.far_lf_i.value = fs, lf
            await Timer(12 * max(pclk, 4000), unit="ps")
            st = await csr.read("pipe_status")
            assert {n: st[n] for n in v} == v and await csr.read("pipe_far") == {"fs": fs, "lf": lf}
        task.cancel()
        for c in clocks:
            c.stop()
        await Timer(50, unit="ns")


def test_phy_csr():
    run_cocotb("phy/rtl/phy_csr.f", "p6_phy_lane_csr", "dv.test.phy.test_phy_csr", expect_tests=7)
