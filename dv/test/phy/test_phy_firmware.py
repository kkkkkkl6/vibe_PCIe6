"""Rules of docs/design/phy_seq.md §3, checked on the register accesses of the reference firmware (no simulator).

A receiver often still ranks presets correctly when one of these rules is broken, so the simulation of two PHYs does not
show it. The checker knows the rules only from the document, and sees only the accesses.

  test_rules   30 random stories
"""

from __future__ import annotations

import collections
import os

from dv.phy.csr import registers
from dv.phy.fake_lane import run_python

SEED = int(os.environ.get("SEED", "1"))
START = ("rx_freq", "rx_taps0", "rx_taps1", "rx_taps2")


def fields(reg: str, v: int) -> dict[str, int]:
    return {n: v >> low & ((1 << w) - 1) for n, (low, w, _, _) in registers()[reg][1].items()}


def check(log: list[tuple], seen: collections.Counter) -> None:
    regs = dict.fromkeys(registers(), 0)
    ctrl = fields("rx_ctrl", 0)
    st = fields("pipe_status", 0)
    loaded = good = None              # start values taken by the last load; those of the end of the training
    held = eq_was = False             # equalization mode; RxEqInProgress was 1 in it
    since = tries = training = 0
    number = 0                        # of the evaluation, as last read
    lost = None                       # time at which the firmware saw that its evaluation is over
    last_write = None
    first = None                      # rms error of the first measurement of a training attempt
    mse_lo = 0
    start = 0                         # CTLE setting at the start of the attempt
    for t, rw, reg, v in log:
        if rw == "R":
            if reg == "pipe_status":
                before, st = st, fields(reg, v)
                if st["eval"] and not before["eval"]:
                    tries = 0
                eq_was |= held and bool(st["eq"])
                lost = t if before["eval"] and not st["eval"] else None if st["eval"] else lost
            elif reg == "pipe_eval":
                if number != (number := fields(reg, v)["seq"]):
                    tries = 0
            elif reg == "eye_mse_lo":
                mse_lo = v
            elif reg == "eye_mse_hi":
                if first is None:
                    start = regs["rx_start"] >> 16 & 15
                    assert ctrl["beta"] == (4 if start == 9 else -2 & 31), f"{t}: lock point {ctrl['beta']} from CTLE {start}"
                    first = (((v & 3) << 32 | mse_lo) / (32 << fields("eye_ctrl", regs["eye_ctrl"])["len"])) ** 0.5
                    seen["no lock"] += first > 20.1
                in_eval = fields("eye_ctrl", regs["eye_ctrl"])["len"] == 11
                assert lost is None or t == lost or not ctrl["stable"] or not in_eval, "measurement for an evaluation that is over"
            continue
        regs[reg] = v
        if reg == "rx_cmd" and fields(reg, v)["load"]:
            loaded = [regs[r] for r in START] + [regs["rx_start"] & 0xFFFF]              # without the CTLE setting
        elif reg == "rx_ctrl":
            old, ctrl = ctrl, fields(reg, v)
            if ctrl["det"] == 0:
                first = None
            if ctrl["mu"] == 8 and st["train"]:                      # RxEqTraining starts, with the number just read
                training = st["train_seq"]
            if ctrl["stable"] and not old["stable"]:
                assert st["rate"] == 0 or first < 20.1, f"{t}: RxValid with an error of {first}"
                held = st["rate"] != 0
                if held:
                    kind = "later attempt" if start != 9 else "short channel" if regs["rx_start"] >> 16 & 15 <= 5 else "long channel"
                    want = {"later attempt": -2, "short channel": 0, "long channel": 4}[kind]
                    assert ctrl["beta"] == want & 31, f"{t}: lock point {ctrl['beta']}, {kind}"
                    seen[kind] += 1
                good, eq_was, since = (loaded if held else None), False, t
            if not ctrl["stable"]:
                held, good = False, None
            if held and ctrl["ki"] != 1:
                assert (eq_was and not st["eq"]) or t - since > 2_000_000, f"{t}: frequency not held, ki {ctrl['ki']}"
                held = False
                seen["released"] += 1
            if good and ctrl["run_agc"] and ctrl["mu"] == 9 and (not old["run_agc"] or old["mu"] != 9):          # an attempt of an evaluation starts
                assert last_write == "rx_cmd" and loaded == good, f"{t}: evaluation not from the values of the training"
                if not held:
                    held, eq_was, since = True, False, t                 # equalization once more
                assert ctrl["ki"] == 1, f"{t}: evaluation with ki {ctrl['ki']}"
                tries += 1
                seen["attempts"] += 1
        elif reg == "pipe_train":
            assert fields(reg, v)["seq"] == training, f"{t}: training answered with the number of another one"
            seen["trainings"] += 1
        elif reg == "pipe_fom":
            assert st["eval"] and fields(reg, v)["seq"] == number, f"{t}: answer to an evaluation that is over"
            assert tries == 2, f"{t}: {tries} attempts"
            since = t
            seen["answers"] += 1
        last_write = reg


def test_rules():
    print("SEED", SEED)
    seen: collections.Counter = collections.Counter()
    for k in range(30):
        lane, fw = run_python(1000 * SEED + k, 1_000 * k)
        check(lane.log, seen)
        seen["stopped"] += fw.stopped
    print(dict(seen))
    for name, least in (("answers", 20), ("trainings", 5), ("attempts", 60), ("released", 10), ("stopped", 30), ("no lock", 5),
                        ("later attempt", 5), ("short channel", 5), ("long channel", 5)):
        assert seen[name] >= least, dict(seen)
