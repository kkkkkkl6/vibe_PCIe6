"""EIOS at the end of a stream at 32 and 64 GT/s, from the PIPE words to eios_o (tb_rx_eios: p6_rx_lane and p6_rx_hs).

A Transmitter sends Symbols 0-13 of the EIOS and may stop anywhere in Symbols 14 or 15 (PCIe 6.0 §4.2.5.3). At 32 GT/s
the EIOS is received when Symbols 0-3 match (§4.2.5.3); at 64 GT/s §4.2.3.1.5 gives the rule. The word with the last bit
sent is the last one before RxElecIdle. Every bit position, 0 to 3 SKP Ordered Sets before it (each changes what
p6_rx_skp_drop holds back), the EIOS cut at 0, 1, 8, 15 or 16 bits before its end: eios_o once, never a Framing Error.

  full   the whole EIOS
  short  the EIOS ends in Symbol 14 or 15

rate_change: the receiver goes on giving words without RxElecIdle while flush_i is 1 and r64_i changes (mac_arch.md: no
writes during a rate change). Afterwards the raw words are those that arrived last, in order and without a gap: none from
before or from the start of the change. Partner 600 ppm faster, equal, 600 ppm slower.
"""

from __future__ import annotations

import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

from dv.common.runner import run_cocotb
from dv.test.mac_blocks.test_rx_hs import Lane
from dv.test.mac_blocks.test_rx_ppm import spread


@cocotb.test()
async def end_of_stream(dut):
    cfg = json.loads(os.environ["RX_EIOS_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    rate = cfg["rate"]
    w = 1 if rate == 32 else 2                                        # bits per UI
    n = 64 // w                                                       # UI per word
    dut.rx_data.value, dut.rx_idle.value, dut.flush_i.value, dut.r64_i.value = 0, 1, 0, int(rate == 64)
    dut.rst_n.value = 0
    Clock(dut.clk, 10_000, unit="ps").start()
    Clock(dut.rx_clk, 10_000 - cfg["ppm"] // 100, unit="ps").start()
    await Timer(100, unit="ns")
    dut.rst_n.value = 1
    seen = {"eios": 0, "eieos": 0, "framing_err": 0}

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            for k in seen:
                seen[k] += int(getattr(dut, k + "_o").value)

    cocotb.start_soon(watch())
    missed, streams = [], 0
    for skps in range(4):
        for off in range(n):
            for cut in cfg["cuts"]:                                   # bits
                ln = Lane(rate, 0, False, rng)
                ln.noise(16)
                ln.out += [rng.randrange(1 << w) for _ in range(off)]
                for k in range(36):
                    if k % 32 == 0:
                        ln.eieosq()
                    ln.ts(k)
                    if k % 8 == 7 and k // 8 < skps:
                        ln.skp(False)
                ln.tx.send_eios()
                s = ln.out[:len(ln.out) - cut // w]
                s = s + [rng.randrange(1 << w) for _ in range(-len(s) % n)]
                for k in seen:
                    seen[k] = 0
                for i in range(0, len(s), n):
                    await FallingEdge(dut.rx_clk)
                    dut.rx_data.value = spread(sum(x << w * k for k, x in enumerate(s[i:i + n])))
                    dut.rx_idle.value = 0
                for _ in range(24):
                    await FallingEdge(dut.rx_clk)
                    dut.rx_data.value, dut.rx_idle.value = rng.getrandbits(80), 1
                streams += 1
                assert seen["eieos"] and not seen["framing_err"], (skps, off, cut, seen)
                assert not int(dut.aligned_o.value)
                assert seen["eios"] <= 1, (skps, off, cut, seen)
                if not seen["eios"]:
                    missed.append((skps, off, cut))
    dut._log.info("%d streams, %d EIOS not seen", streams, len(missed))
    assert streams == 4 * n * len(cfg["cuts"])
    assert not missed, f"{len(missed)} of {streams} EIOS not seen, (SKPs before, offset, bits cut): {missed[:12]}"


@cocotb.test()
async def rate_change(dut):
    seed = int(os.environ.get("SEED", "5"))
    rng = random.Random(seed)
    dut._log.info("SEED=%d", seed)
    dut.rx_data.value, dut.rx_idle.value, dut.flush_i.value, dut.r64_i.value = 0, 0, 0, 0
    dut.rst_n.value = 0
    Clock(dut.clk, 10_000, unit="ps").start()
    rx = Clock(dut.rx_clk, 10_000, unit="ps")
    rx.start()
    await Timer(100, unit="ns")
    dut.rst_n.value = 1
    sent: dict[int, int] = {}                                         # word -> its number
    got: list[int] = []

    async def drive():
        while True:
            await FallingEdge(dut.rx_clk)
            w = rng.getrandbits(64)
            sent[w] = len(sent)
            dut.rx_data.value = spread(w)

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            if int(dut.raw_valid.value) and not int(dut.idle_o.value):
                got.append(int(dut.raw_word.value))

    cocotb.start_soon(drive())
    cocotb.start_soon(watch())
    n = 0
    for k in range(150):
        if k % 50 == 0:
            rx.stop()
            rx = Clock(dut.rx_clk, (9_994, 10_000, 10_006)[k // 50], unit="ps")
            rx.start()
        for _ in range(rng.randint(10, 60)):
            await FallingEdge(dut.clk)
        dut.flush_i.value = 1
        for _ in range(rng.randint(4, 12)):
            await FallingEdge(dut.clk)
        dut.r64_i.value = 1 - int(dut.r64_i.value)
        for _ in range(rng.randint(4, 12)):
            await FallingEdge(dut.clk)
        got.clear()
        first = len(sent)
        dut.flush_i.value = 0
        for _ in range(40):
            await FallingEdge(dut.clk)
        num = [sent.get(w) for w in got]
        # two words are on their way in p6_rx_skp_drop; two clocks of synchronizer and the first word is marked idle
        assert None not in num and len(num) >= 28, (k, num)
        assert first - 3 <= num[0] <= first + 5 and num == list(range(num[0], num[0] + len(num))), (k, first, num)
        n += len(num)
    dut._log.info("%d words compared", n)
    assert n > 4000


@cocotb.test()
async def training_ppm(dut):
    cfg = json.loads(os.environ["RX_EIOS_CFG"])
    dut._log.info("test config (seed included; rerun with SEED=n): %s", cfg)
    rng = random.Random(cfg["seed"])
    rate = cfg["rate"]
    w = 1 if rate == 32 else 2
    n = 64 // w
    ln = Lane(rate, 0, False, rng)
    ln.noise(64)
    ln.out += [rng.randrange(1 << w) for _ in range(cfg["offset"])]
    groups, blocks = cfg["groups"], 0
    for _ in range(groups):
        ln.eieosq()
        blocks += 2 if rate == 32 else 1
        for k in range(32):
            ln.ts(k)
            blocks += 1
            if blocks >= (370 if rate == 32 else 740):
                ln.skp(False)
                blocks = 0
    ln.noise(64)
    words = [spread(x) for x in ln.words()]
    dut.rx_data.value, dut.rx_idle.value, dut.flush_i.value, dut.r64_i.value = 0, 1, 0, int(rate == 64)
    dut.rst_n.value = 0
    Clock(dut.clk, 10_000, unit="ps").start()
    Clock(dut.rx_clk, 10_000 - cfg["ppm"] // 100, unit="ps").start()
    await Timer(100, unit="ns")
    dut.rst_n.value = 1
    seen = {"eieos": 0, "ts": 0, "gaps": 0}

    async def watch():
        while True:
            await FallingEdge(dut.clk)
            ts = int(dut.u_hs.ts_valid_o.value)
            seen["ts"] += ts
            seen["gaps"] += not int(dut.raw_valid.value) and not int(dut.idle_o.value)
            if int(dut.eieos_o.value):
                seen["eieos"] += 1

    task = cocotb.start_soon(watch())
    for x in words:
        await FallingEdge(dut.rx_clk)
        dut.rx_data.value, dut.rx_idle.value = x, 0
    for _ in range(20):
        await FallingEdge(dut.rx_clk)
        dut.rx_idle.value = 1
    task.cancel()
    # the EIEOS that sets the alignment is not reported at 64 GT/s
    want = {"eieos": 2 * groups if rate == 32 else groups - 1, "ts": ln.n_ts}
    dut._log.info("%d words, %s, expected %s", len(words), seen, want)
    assert (seen["eieos"], seen["ts"]) == (want["eieos"], want["ts"]), f"seen {seen}, expected {want}"
    assert cfg["ppm"] >= 0 or seen["gaps"] >= len(words) // 1700


@pytest.mark.parametrize("ppm, offset", [(-600, 0), (-600, 1), (0, 1), (600, 1)])      # 0: first UI, 1: last UI of a word
@pytest.mark.parametrize("rate", [32, 64])
def test_rx_training_ppm(rate, ppm, offset):
    c = dict(rate=rate, ppm=ppm, groups=1800 if ppm < 0 else 200, offset=offset * (63 if rate == 32 else 31),
             seed=int(os.environ.get("SEED", "5")) * 1000 + rate)
    run_cocotb("dv/test/mac_blocks/rx_eios.f", "tb_rx_eios", "dv.test.mac_blocks.test_rx_eios", testcase="training_ppm",
               expect_tests=1, extra_env={"RX_EIOS_CFG": json.dumps(c)})


def test_rx_rate_change():
    run_cocotb("dv/test/mac_blocks/rx_eios.f", "tb_rx_eios", "dv.test.mac_blocks.test_rx_eios", testcase="rate_change",
               expect_tests=1)


@pytest.mark.parametrize("cuts", ["full", "short"])
@pytest.mark.parametrize("rate", [32, 64])
def test_rx_eios(rate, cuts):
    c = dict(rate=rate, ppm=600, cuts=[0] if cuts == "full" else [1, 8, 15, 16] if rate == 32 else [2, 8, 14, 16],
             seed=int(os.environ.get("SEED", "5")) * 1000 + rate)
    run_cocotb("dv/test/mac_blocks/rx_eios.f", "tb_rx_eios", "dv.test.mac_blocks.test_rx_eios", testcase="end_of_stream",
               expect_tests=1, extra_env={"RX_EIOS_CFG": json.dumps(c)})
