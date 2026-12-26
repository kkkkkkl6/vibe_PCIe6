"""PHY end of the PIPE message bus and its registers (p6_phy_pipe_regs) against a MAC written here from PIPE 7.1 §6.1.4.

  Coefficients   every preset at 32 and 64 GT/s, the codes of 2.5 GT/s; all four change in the same clock, in time
  Presets        every index of Table 7-17, answered as one group with the values of refmodel.phy.tx, within 128 ns
  Evaluation     request, answer, abort by the MAC or by PowerDown / RxStandby (answer 0 at once), late results ignored,
                 training handshake
  FS / LF        registers of each rate; PAM4RestrictedLevels cleared by a rate change
  Errors         unknown register, unknown preset, broken framing
  Random         all of it mixed; every answer comes once, in groups, framed as §6.1.4 asks
"""

from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from dv.common.runner import run_cocotb
from dv.phy.msgbus_mac import Mac
from refmodel.phy import tx

# PIPE Table 7-17: index -> preset
INDEX = {22 + k: tx.P[k] for k in range(11)} | {33: tx.Q[0]} | {34 + k: tx.Q[k] for k in range(1, 11)}


async def start(dut) -> Mac:
    for n in ("rate_i", "new_rate_i", "limits_go_i", "m2p_i", "abort_i", "fom_valid_i", "fom_i", "train_done_i"):
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    Clock(dut.clk, 1000, unit="ps").start()
    for _ in range(3):
        await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    mac = Mac(dut, random.Random(cocotb.RANDOM_SEED))
    cocotb.start_soon(mac.run())
    await mac.clocks(2)
    return mac


async def pulse(dut, name: str) -> None:
    getattr(dut, name).value = 1
    await FallingEdge(dut.clk)
    getattr(dut, name).value = 0


def coeffs(dut) -> tuple[int, ...]:
    return tuple(int(getattr(dut, n).value) for n in ("cm2_o", "cm1_o", "c0_o", "cp1_o"))


def mags(c: tx.Coeffs) -> tuple[int, ...]:
    return tuple(abs(v) for v in c)


@cocotb.test()
async def coefficients_and_presets(dut):
    mac = await start(dut)
    assert coeffs(dut) == mags(tx.DEEMPH_2G5)                     # out of reset: 2.5 GT/s, -3.5 dB
    for code, want in ((0, (0, 0, 18, 6)), (2, (0, 0, 24, 0)), (1, (0, 0, 20, 4))):
        await mac.write((0x402, code), (0x403, 0), (0x404, 0), (0x409, 0))
        assert coeffs(dut) == want
    for rate, table in ((4, tx.P), (5, tx.Q)):
        dut.rate_i.value = rate
        await mac.clocks(1)
        for c in table.values():
            cm2, cm1, c0, cp1 = mags(c)
            before, seen = coeffs(dut), []

            async def watch():
                while True:
                    await FallingEdge(dut.clk)
                    if not seen or coeffs(dut) != seen[-1][1]:
                        seen.append((mac.t, coeffs(dut)))

            task = cocotb.start_soon(watch())
            t = await mac.write((0x402, cm1), (0x403, c0), (0x404, cp1), (0x409, cm2))
            await mac.clocks(3)
            task.cancel()
            assert [v for _, v in seen] in ([before, mags(c)], [mags(c)]), "coefficients do not change together"
            if len(seen) == 2:
                assert seen[1][0] - t <= 4
    # the preset table, also at 2.5 GT/s (the MAC may read ahead)
    for rate in (0, 4, 5):
        dut.rate_i.value = rate
        for index, c in INDEX.items():
            cm2, cm1, c0, cp1 = mags(c)
            t = await mac.write((0x405, 0x80 | index))
            t1, g = await mac.answer()
            assert g == [(0x400, cm1), (0x401, c0), (0x402, cp1), (0x407, cm2)], index
            assert t1 - t < 128, index                            # clocks of 1 ns
    await mac.write((0x405, 33))                                  # without GetLocalPresetCoefficients: no answer
    await mac.clocks(100)
    assert not mac.got and mac.errors == 0


@cocotb.test()
async def evaluation_and_training(dut):
    mac = await start(dut)
    rng = mac.rng
    dut.rate_i.value = 5
    starts = trains = 0

    async def count():
        nonlocal starts, trains
        while True:
            await FallingEdge(dut.clk)
            starts += int(dut.eval_start_o.value)
            trains += int(dut.train_start_o.value)

    cocotb.start_soon(count())
    for n in range(40):
        inv = rng.random() < 0.3
        await mac.write((0x006, 3 | 4 * inv))
        assert int(dut.eval_o.value) == 1 and int(dut.invalid_o.value) == inv and starts == n + 1
        assert int(dut.in_progress_o.value) == 1
        await mac.clocks(rng.randint(0, 30))
        assert not mac.got
        fom = rng.randint(1, 255)
        dut.fom_i.value = fom
        if n % 4 == 3:                                            # abort, then the result comes too late
            t = await mac.write((0x006, 2))
            t1, g = await mac.answer()
            assert g == [(0x00A, 0)] and t1 - t < 30
            await pulse(dut, "fom_valid_i")
            await mac.clocks(40)
            assert not mac.got and int(dut.eval_o.value) == 0
        else:
            await pulse(dut, "fom_valid_i")
            _, g = await mac.answer()
            assert g == [(0x00A, fom)] and int(dut.eval_o.value) == 0
            await mac.write((0x006, 2 * (rng.random() < 0.5)))    # the MAC clears RxEqEval: nothing more comes
            await mac.clocks(20)
            assert not mac.got
    for n in range(5):
        await mac.write((0x004, 5))
        await mac.clocks(2)
        assert trains == n + 1 and int(dut.restricted_o.value) == 1
        await mac.clocks(20)
        assert not mac.got
        await pulse(dut, "train_done_i")
        _, g = await mac.answer()
        assert g == [(0x007, 1)]
        await pulse(dut, "new_rate_i")
        await mac.clocks(1)
        assert int(dut.restricted_o.value) == 0
    # PowerDown or RxStandby changes (PIPE 7.1 Table 6-5): acknowledged with 0 at once, exactly once
    for n in range(20):
        await pulse(dut, "abort_i")                               # nothing to abort
        await mac.write((0x006, 3))
        assert int(dut.eval_o.value) == 1
        await mac.clocks(rng.randint(0, 30))
        assert not mac.got
        dut.fom_i.value = fom = rng.randint(1, 255)
        dut.fom_valid_i.value = both = n % 2                      # the result in the same clock
        await pulse(dut, "abort_i")
        dut.fom_valid_i.value = 0
        assert int(dut.eval_o.value) == 0
        _, g = await mac.answer()
        assert g == [(0x00A, fom if both else 0)]
        await pulse(dut, "fom_valid_i")                           # too late
        await mac.write((0x006, 2))                               # the MAC clears RxEqEval: nothing more comes
        await mac.clocks(40)
        assert not mac.got
    assert mac.errors == 0 and starts == 60
    # both requests in one group start in the same clock, the one after its last byte: an abort from then on ends both
    both = []

    async def when():
        while True:
            await FallingEdge(dut.clk)
            both.append((int(dut.eval_start_o.value), int(dut.train_start_o.value)))

    task = cocotb.start_soon(when())
    await mac.write((0x006, 3), (0x004, 1))
    await mac.clocks(4)
    task.cancel()
    assert [x for x in both if any(x)] == [(1, 1)], both


@cocotb.test()
async def limits_and_errors(dut):
    mac = await start(dut)
    for rate, want in ((4, [(0x00C, 24), (0x00D, 8)]), (5, [(0x408, 24), (0x409, 8)])):
        dut.rate_i.value = rate
        await mac.clocks(1)
        await pulse(dut, "limits_go_i")
        assert int(dut.busy_o.value) == 1
        assert (await mac.answer())[1] == want
        await mac.clocks(20)
        assert int(dut.busy_o.value) == 0
    dut.rate_i.value = 0
    await pulse(dut, "limits_go_i")
    await mac.clocks(50)
    assert not mac.got
    await mac.write((0x406, 48), (0x407, 16))
    assert (int(dut.far_fs_o.value), int(dut.far_lf_o.value)) == (48, 16) and mac.errors == 0
    for reg in ((0x003, 1), (0x405, 0x80 | 34), (0x405, 0x80 | 45), (0x405, 0x80 | 21), (0x40A, 0)):
        n0 = mac.errors
        await mac.write(reg)
        await mac.clocks(60)
        assert mac.errors == n0 + 1 and not mac.got, reg
    n0 = mac.errors
    mac.out += [0x70]                                             # a reserved command
    await mac.clocks(10)
    assert mac.errors == n0 + 1


@cocotb.test()
async def everything_mixed(dut):
    """Requests on top of each other: every one is answered once, with its own data."""
    mac = await start(dut)
    rng = mac.rng
    dut.rate_i.value = 5
    await mac.clocks(1)
    want = []
    for _ in range(300):
        index = rng.choice(list(INDEX))
        cm2, cm1, c0, cp1 = mags(INDEX[index])
        round_want = []
        if rng.random() < 0.5:
            dut.fom_i.value = fom = rng.randint(1, 255)
            await mac.write((0x006, 3))
            await pulse(dut, "fom_valid_i")
            round_want.append([(0x00A, fom)])
        if rng.random() < 0.5:
            await pulse(dut, "limits_go_i")
            round_want.append([(0x408, 24), (0x409, 8)])
        if rng.random() < 0.5:
            await pulse(dut, "train_done_i")
            round_want.append([(0x007, 1)])
        if rng.random() < 0.7:
            await mac.write((0x006, 0), (0x405, 0x80 | index))
            round_want.append([(0x400, cm1), (0x401, c0), (0x402, cp1), (0x407, cm2)])
        else:
            await mac.write((0x006, 0))
        for _ in range(400):
            if len(mac.got) >= len(round_want) and not int(dut.busy_o.value):
                break
            await FallingEdge(dut.clk)
        assert sorted(g for _, g in mac.got) == sorted(round_want)
        want += round_want
        mac.got.clear()
    assert len(want) > 500 and mac.errors == 0


def test_phy_pipe_regs():
    run_cocotb("phy/rtl/phy_pipe.f", "p6_phy_pipe_regs", "dv.test.phy.test_phy_pipe_regs", expect_tests=4)
