"""PIPE monitor checks: a clean handshake sequence gives no errors, and each rule, broken on
purpose, is reported. The PIPE signals are driven by hand here (no PHY model, no partner)."""

from __future__ import annotations

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from dv.common.runner import run_cocotb
from dv.vip.pipe.monitor import RESET_TIMEOUT, PipeMonitor
from dv.vip.pipe.pipe_if import PD_CODE, RXSTATUS_DETECTED, PipeIf

P0, P1 = PD_CODE["P0"], PD_CODE["P1"]


async def _setup(dut):
    """Clock, all inputs at rest, monitor running, Reset# released, PhyStatus dropped (in P1)."""
    cocotb.start_soon(Clock(dut.pclk, 16, unit="ns").start())
    for name in ("tx_detect_rx", "tx_data", "tx_data_valid", "rx_standby", "rx_data", "rx_clk", "rx_valid",
                 "rx_elec_idle", "rx_status", "pclk_change_ok", "pclk_change_ack", "rate", "pclk_rate"):
        getattr(dut, name).value = 0
    dut.tx_elec_idle.value = 0xF         # Electrical Idle, as it must be in P1
    dut.width.value = 3
    dut.power_down.value = P1
    dut.reset_n.value = 0
    dut.phy_status.value = 1
    mon = PipeMonitor(PipeIf(dut, 1))
    cocotb.start_soon(mon.run())
    await ClockCycles(dut.pclk, 3)
    dut.reset_n.value = 1
    await ClockCycles(dut.pclk, 5)
    dut.phy_status.value = 0
    await ClockCycles(dut.pclk, 2)
    return mon


async def _pulse_phy_status(dut, rx_status: int = 0):
    dut.phy_status.value = 1
    dut.rx_status.value = rx_status
    await RisingEdge(dut.pclk)
    dut.phy_status.value = 0
    dut.rx_status.value = 0


async def _power(dut, pd: int):
    dut.power_down.value = pd
    await ClockCycles(dut.pclk, 3)
    await _pulse_phy_status(dut)
    await ClockCycles(dut.pclk, 2)


async def _detect(dut):
    dut.tx_detect_rx.value = 1
    await ClockCycles(dut.pclk, 4)
    await _pulse_phy_status(dut, RXSTATUS_DETECTED)
    dut.tx_detect_rx.value = 0
    await ClockCycles(dut.pclk, 2)


async def _toggle_txv(dut, cycles: int, stuck: bool = False):
    for k in range(cycles):
        dut.tx_data_valid.value = 1 if stuck else k % 2
        await RisingEdge(dut.pclk)


def _has(mon: PipeMonitor, rule: str) -> bool:
    return any(rule in e for e in mon.errors)


@cocotb.test()
async def clean_sequence(dut):
    mon = await _setup(dut)
    await _detect(dut)
    strobe = cocotb.start_soon(_toggle_txv(dut, 1000))   # TxDataValid runs every other PCLK, always
    await _power(dut, P0)
    await ClockCycles(dut.pclk, 20)
    await _power(dut, P1)
    strobe.cancel()
    await _detect(dut)
    assert not mon.errors, mon.errors
    kinds = [e.kind for e in mon.events]
    assert kinds.count("detect_done") == 2 and kinds.count("power_done") == 2 and "phy_ready" in kinds
    assert mon.tx_words > 0


@cocotb.test()
async def rst_phystatus_stuck(dut):
    cocotb.start_soon(Clock(dut.pclk, 16, unit="ns").start())
    dut.reset_n.value = 0
    dut.phy_status.value = 1
    dut.power_down.value = P1
    mon = PipeMonitor(PipeIf(dut, 1))
    cocotb.start_soon(mon.run())
    await ClockCycles(dut.pclk, 3)
    dut.reset_n.value = 1
    await ClockCycles(dut.pclk, RESET_TIMEOUT + 10)
    assert _has(mon, "PIPE-RST"), mon.errors


@cocotb.test()
async def pd_change_before_phystatus(dut):
    mon = await _setup(dut)
    dut.power_down.value = P0
    await ClockCycles(dut.pclk, 2)
    dut.power_down.value = P1          # second change, no PhyStatus yet
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PIPE-PD"), mon.errors


@cocotb.test()
async def p0_left_while_sending(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    dut.tx_elec_idle.value = 0xE       # two symbols are still sent
    await ClockCycles(dut.pclk, 2)
    dut.power_down.value = P1
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PIPE-EI"), mon.errors


@cocotb.test()
async def detect_outside_p1(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    dut.tx_detect_rx.value = 1
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PIPE-DET"), mon.errors


@cocotb.test()
async def detect_dropped_early(dut):
    mon = await _setup(dut)
    dut.tx_detect_rx.value = 1
    await ClockCycles(dut.pclk, 2)
    dut.tx_detect_rx.value = 0         # no PhyStatus yet
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PIPE-DET"), mon.errors


@cocotb.test()
async def rxstatus_without_phystatus(dut):
    mon = await _setup(dut)
    dut.rx_status.value = RXSTATUS_DETECTED
    await ClockCycles(dut.pclk, 2)
    assert _has(mon, "PIPE-RXST"), mon.errors


@cocotb.test()
async def txdatavalid_stuck(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _toggle_txv(dut, 10, stuck=True)
    assert _has(mon, "PIPE-TXV"), mon.errors


async def _rate(dut, rate: int, pclk_rate: int, standby: int = 1):
    """A legal Rate change in P0 up to PclkChangeOk (PCLK itself stays as it is here)."""
    dut.tx_elec_idle.value = 0xF
    dut.rx_standby.value = standby
    await ClockCycles(dut.pclk, 2)
    dut.rate.value = rate
    dut.pclk_rate.value = pclk_rate
    await ClockCycles(dut.pclk, 3)
    dut.pclk_change_ok.value = 1
    await ClockCycles(dut.pclk, 2)


async def _rate_end(dut):
    dut.pclk_change_ack.value = 1
    await ClockCycles(dut.pclk, 3)
    dut.pclk_change_ok.value = 0
    await _pulse_phy_status(dut)
    await ClockCycles(dut.pclk, 2)
    dut.pclk_change_ack.value = 0
    dut.rx_standby.value = 0
    await ClockCycles(dut.pclk, 2)


@cocotb.test()
async def rate_change_clean(dut):
    mon = await _setup(dut)
    strobe = cocotb.start_soon(_toggle_txv(dut, 1000))
    await _power(dut, P0)
    for rate, prate in ((4, 3), (5, 4), (0, 0)):
        await _rate(dut, rate, prate)
        strobe.cancel()
        dut.tx_data_valid.value = int(rate != 0)
        if not rate:
            strobe = cocotb.start_soon(_toggle_txv(dut, 1000))
        await _rate_end(dut)
        await ClockCycles(dut.pclk, 10)
    assert not mon.errors, mon.errors
    assert [e.info for e in mon.events if e.kind == "rate_done"] == [4, 5, 0]


@cocotb.test()
async def rate_without_standby(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _rate(dut, 4, 3, standby=0)
    assert _has(mon, "no RxStandby"), mon.errors


@cocotb.test()
async def rate_wrong_pclk_rate(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _rate(dut, 5, 3)
    assert _has(mon, "Rate 5 with PCLK Rate 3"), mon.errors


@cocotb.test()
async def rate_while_sending(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    dut.rx_standby.value = 1
    dut.tx_elec_idle.value = 0x7
    await ClockCycles(dut.pclk, 2)
    dut.rate.value = 4
    dut.pclk_rate.value = 3
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "not in Electrical Idle"), mon.errors


@cocotb.test()
async def rate_twice(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _rate(dut, 4, 3)
    dut.rate.value = 5
    dut.pclk_rate.value = 4
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "another command is pending"), mon.errors


@cocotb.test()
async def power_down_in_rate_change(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _rate(dut, 4, 3)
    dut.power_down.value = P1
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PowerDown changed during a Rate change"), mon.errors


@cocotb.test()
async def ack_without_ok(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    dut.rx_standby.value = 1
    dut.rate.value = 4
    dut.pclk_rate.value = 3
    await ClockCycles(dut.pclk, 2)
    dut.pclk_change_ack.value = 1
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "PclkChangeAck without PclkChangeOk"), mon.errors


@cocotb.test()
async def ack_dropped_early(dut):
    mon = await _setup(dut)
    await _power(dut, P0)
    await _rate(dut, 4, 3)
    dut.pclk_change_ack.value = 1
    await ClockCycles(dut.pclk, 3)
    dut.pclk_change_ack.value = 0
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "dropped before PclkChangeOk"), mon.errors


@cocotb.test()
async def txdatavalid_gap_at_64g(dut):
    mon = await _setup(dut)
    strobe = cocotb.start_soon(_toggle_txv(dut, 1000))
    await _power(dut, P0)
    await _rate(dut, 5, 4)
    strobe.cancel()
    dut.tx_data_valid.value = 1
    await _rate_end(dut)
    await ClockCycles(dut.pclk, 5)
    assert not mon.errors, mon.errors
    dut.tx_data_valid.value = 0
    await ClockCycles(dut.pclk, 3)
    assert _has(mon, "TxDataValid must stay 1"), mon.errors


def test_pipe_monitor():
    run_cocotb(filelist="dv/test/vip/tb.f", toplevel="tb_vip_pipe",
               test_module="dv.test.vip.test_pipe_monitor", parameters={"NUM_LANES": 1},
               build_name="tb_vip_pipe_x1", expect_tests=17)
