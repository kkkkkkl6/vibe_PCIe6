"""p6_tl_fc_tx against the Python model (refmodel.fc.SharedTx), every clock.

Random initial advertisements (scale 01b, 10b, 11b, or infinite = 00b / 0, Table 3-2 row 3), random
data-credit needs, TLPs sent whenever the gate allows and the test wants, UpdateFC and
Optimized_Update_FC with legal values (CREDITS_ALLOCATED only grows and never more than
2^([Field Size]-1) - 1 credits ahead of what was consumed, §3.4.2). The gate output for all three
classes is compared with the model before every clock, over many counter wrap-arounds.
"""

from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from dv.common.runner import run_cocotb
from refmodel import fields
from refmodel.fc import SharedTx

SHIFT = {1: 0, 2: 2, 3: 4}               # Table 3-5: units of 1, 4, 16 credits
FS_H = {0: 8, 1: 8, 2: 10, 3: 12}        # Table 2-47
FS_D = {0: 12, 1: 12, 2: 14, 3: 16}


@cocotb.test()
async def fc_tx_vs_model(dut):
    seed = int(os.environ.get("FC_SEED", "1"))
    dut._log.info("seed %d (rerun with SEED=n)", seed)
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for sname in ("clear_i", "init_i", "init_fc_i", "upd_valid_i", "upd_i", "opt_valid_i", "opt_i", "need_d_i",
                  "consume_i", "consume_class_i"):
        getattr(dut, sname).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    # ---- advertisement
    mixed = os.environ.get("FC_MIXED") == "1"   # P headers infinite, P data not: the parts are independent (Table 3-2)
    all_x1 = mixed or rng.random() < 0.4                 # Optimized_Update_FC needs scale 01b
    model, scale = {}, {}
    iv = 0
    for c in range(3):
        f = {}
        for part, fsz, width in (("H", FS_H, 8), ("D", FS_D, 12)):
            sc = (0 if mixed and (c, part) == (0, "H") else 1 if part == "D" and c == 0 else rng.choice([0, 1, 1])) if all_x1 else rng.choice([0, 1, 2, 3]) if c == 2 else rng.choice([1, 2, 3])
            if sc == 0:
                val = 0                          # infinite
            else:
                most = ((1 << (fsz[sc] - 1)) - 1) >> SHIFT[sc]
                val = rng.choice([1, 2, rng.randint(1, most), most])
                val = min(val, (1 << width) - 1) if (c, part) != (0, "D") else rng.randint(1, 40)   # P waits often
            m = SharedTx(fsz[sc])
            m.init_limit(val << SHIFT.get(sc, 0), infinite=sc == 0)
            model[(c, part)], scale[(c, part)] = m, sc
            f[part] = (sc, val)
        b = fields.pack("dllp_fc", fc_kind=0xC + c, shared=1, vc=0, hdr_scale=f["H"][0], hdr_fc=f["H"][1],
                        data_scale=f["D"][0], data_fc=f["D"][1])
        iv |= b << (32 * c)
    dut.init_fc_i.value = iv
    dut.init_i.value = 1
    await RisingEdge(dut.clk)
    dut._log.info("advertised (scale, value): %s",
                  {(c, p): (scale[(c, p)], model[(c, p)].limit) for c in range(3) for p in "HD"})

    def new_limit(m: SharedTx, sc: int) -> int:
        """A legal next CREDITS_ALLOCATED: at or ahead of the current limit, within the outstanding
        maximum of what was consumed, and a multiple of the scale unit."""
        mod = 1 << m.field_size
        most = (1 << (m.field_size - 1)) - 1
        room = most - (m.limit - m.consumed) % mod
        room = max(room, 0)
        # mostly small steps, so the sender keeps running out of credits
        step = rng.randrange(0, room + 1) if rng.random() < 0.2 else rng.randrange(0, room // 16 + 2)
        step = min(step, room)
        step -= step % (1 << SHIFT[sc])
        return (m.limit + step) % mod

    first = [m.limit for m in model.values()]
    checks = sends = stalls = 0
    max_d = rng.choice([8, 16, 32])
    dut.max_d_i.value = max_d
    bigs = {True: 0, False: 0}
    cycles = int(os.environ.get("FC_CYCLES", "20000"))
    for cyc in range(cycles):
        if cyc == cycles // 2:                   # DL_Down and up again: the initial state, also of the open blocks of 4
            dut.clear_i.value, dut.init_i.value = 1, 0
            dut.consume_i.value = dut.upd_valid_i.value = dut.opt_valid_i.value = 0
            await ClockCycles(dut.clk, 2)
            assert int(dut.ok_o.value) == 0
            dut.clear_i.value, dut.init_i.value = 0, 1
            for m, val in zip(model.values(), first):
                m.init_limit(val, infinite=m.infinite)
            await ClockCycles(dut.clk, 2)
        need = [rng.choice([0, 1, 2, 3, 4, 5, 8, 32, rng.randint(0, 256)]) for _ in range(3)]
        dut.need_d_i.value = need[0] | need[1] << 9 | need[2] << 18
        dut.consume_i.value = 0
        dut.upd_valid_i.value = 0
        dut.opt_valid_i.value = 0
        await ReadOnly()
        ok = int(dut.ok_o.value)
        for c in range(3):
            exp = model[(c, "H")].can_send(1) and model[(c, "D")].can_send(need[c])
            assert bool(ok >> c & 1) == exp, f"cycle {cyc}: class {c} gate {ok >> c & 1}, model {exp}"
            checks += 1
            if not exp:
                stalls += 1
        # credits for the largest TLP of every type (NP: a memory read, no data)
        big = all(model[(c, "H")].can_send(1) and model[(c, "D")].can_send(0 if c == 1 else max_d) for c in range(3))
        assert bool(int(dut.max_ok_o.value)) == big, f"cycle {cyc}: max_ok {int(dut.max_ok_o.value)}, model {big}"
        bigs[big] += 1
        await RisingEdge(dut.clk)
        # drive this clock's actions (seen at the next edge); the model follows the same order:
        # updates and the consume both act on the state before the edge
        cons = [c for c in range(3) if ok >> c & 1]
        if cons and rng.random() < 0.6:
            c = rng.choice(cons)
            dut.consume_i.value = 1
            dut.consume_class_i.value = c
            model[(c, "H")].consume(1)
            model[(c, "D")].consume(need[c])
            sends += 1
        r = rng.random()
        if r < 0.06:
            c = rng.randrange(3)
            vals = {}
            for p in "HD":
                m, sc = model[(c, p)], scale[(c, p)]
                vals[p] = 0 if m.infinite else new_limit(m, sc) >> SHIFT[sc]
            v = fields.pack("dllp_fc", fc_kind=0x8 + c, shared=1, vc=0, hdr_scale=scale[(c, "H")],
                            hdr_fc=vals["H"] & 0xFF, data_scale=scale[(c, "D")], data_fc=vals["D"] & 0xFFF)
            dut.upd_i.value = v
            dut.upd_valid_i.value = 1
            for p in "HD":
                model[(c, p)].update_limit(vals[p] << SHIFT.get(scale[(c, p)], 0))
        elif r < 0.09 and all_x1:
            nph = 0 if model[(1, "H")].infinite else new_limit(model[(1, "H")], 1)
            ph = 0 if model[(0, "H")].infinite else new_limit(model[(0, "H")], 1)
            pd = 0 if model[(0, "D")].infinite else new_limit(model[(0, "D")], 1)
            dut.opt_i.value = nph << 20 | ph << 12 | pd
            dut.opt_valid_i.value = 1
            model[(1, "H")].update_limit(nph)
            model[(0, "H")].update_limit(ph)
            model[(0, "D")].update_limit(pd)
        # the model saw the consume before the update of the same edge: re-apply in DUT order (limit
        # update and consume are independent fields, so the order does not matter)
        dut.need_d_i.value = need[0] | need[1] << 9 | need[2] << 18
        await RisingEdge(dut.clk)
    assert sends > 1000 and stalls > 100, (sends, stalls)
    dut._log.info("max_ok %s", bigs)
    assert int(dut.fc_err_o.value) == 0
    dut._log.info("%d gate checks, %d TLPs sent, %d stalled checks", checks, sends, stalls)


@cocotb.test()
async def fc_tx_illegal_init(dut):
    """Value 0 with a non-zero scale is not a legal shared advertisement (Table 3-2): flagged, and
    that type is not treated as infinite."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for sname in ("clear_i", "init_i", "init_fc_i", "upd_valid_i", "upd_i", "opt_valid_i", "opt_i", "need_d_i",
                  "consume_i", "consume_class_i"):
        getattr(dut, sname).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    good = fields.pack("dllp_fc", fc_kind=0xC, shared=1, hdr_scale=1, hdr_fc=8, data_scale=1, data_fc=64)
    bad = fields.pack("dllp_fc", fc_kind=0xE, shared=1, hdr_scale=1, hdr_fc=0, data_scale=1, data_fc=0)
    dut.init_fc_i.value = good | good << 32 | bad << 64
    dut.init_i.value = 1
    seen = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
        await ReadOnly()
        seen |= int(dut.fc_err_o.value)
    assert seen, "illegal InitFC not flagged"
    assert not int(dut.ok_o.value) >> 2 & 1, "01b/0 must not be read as infinite"
    assert int(dut.ok_o.value) & 1
    # an UpdateFC with another scale than InitFC: Flow Control Protocol Error (§2.6.1), and its value is not used.
    # 16 data credits: P is allowed with 64 credits; the bad update would lower the limit to 4
    await RisingEdge(dut.clk)
    dut.need_d_i.value = 16
    for scale, hdr, data, err in ((2, 1, 1, 1), (1, 8, 64, 0)):
        await RisingEdge(dut.clk)
        dut.upd_i.value = fields.pack("dllp_fc", fc_kind=0x8, shared=1, hdr_scale=scale, hdr_fc=hdr, data_scale=1,
                                      data_fc=data)
        dut.upd_valid_i.value = 1
        await RisingEdge(dut.clk)
        dut.upd_valid_i.value = 0
        await ReadOnly()
        assert int(dut.fc_err_o.value) == err, f"scale {scale}: error {int(dut.fc_err_o.value)}"
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.ok_o.value) & 1, "the credit limit was taken from an UpdateFC with the wrong scale"


@pytest.mark.parametrize("k", [1, 2, 3])
def test_tl_fc(k):
    seed = int(os.environ.get("SEED", "0")) * 10 + k
    run_cocotb(filelist="rtl/ctrl/tl/tl.f", toplevel="p6_tl_fc_tx", test_module="dv.test.tl.test_tl_fc",
               build_name="p6_tl_fc_tx", expect_tests=2, extra_env={"FC_SEED": str(seed), "FC_MIXED": str(int(k == 1))})
