# PHY top (PH4)

`p6_phy`: `NL` Lanes and the shared handshakes. Parts: [phy_tx.md](phy_tx.md), [phy_rx.md](phy_rx.md), [phy_csr.md](phy_csr.md), [phy_pipe.md](phy_pipe.md). Sequences: [phy_seq.md](phy_seq.md).

## 1. Blocks

| Block | File | Function |
|---|---|---|
| `p6_phy` | `phy/rtl/top/` | Lanes, `p6_phy_ctrl`, register bus of all Lanes. The calibration has ended when every Lane has said so |
| `p6_phy_lane` | `phy/rtl/top/` | Transmit path, receive path, PIPE registers, Lane registers, resets of the two DSP clocks |
| `p6_phy_eidle` | `phy/rtl/pipe/` | RxElecIdle from the squelch detector: rises after 4 PCLKs without a signal, falls at once; in P2 the detector goes straight through |
| `p6_phy_adapt` | `phy/rtl/adapt/` | Sign-sign LMS for 12 FFE taps and the DFE tap |
| `p6_phy_agc` | `phy/rtl/adapt/` | Gain loop: sum of \|x\| over 64 blocks against two limits, 0.5 dB per step |
| `p6_phy_eye_mon` | `phy/rtl/adapt/` | Eye opening, sum of squared errors, samples near a threshold, over 1 to 32,768 blocks |

One Lane with everything: about 270,000 cells.

| Clock | Used by |
|---|---|
| PCLK | PIPE, handshakes, message bus |
| TX DSP clock (PLL) | FFE. The coefficients come from PCLK through `p6_phy_snapshot` |
| RX DSP clock (one per Lane, interpolator) | Receiver, adaptation, eye monitor |
| Register clock | Registers |

**Adaptation delay:** the errors of one block change the taps for the block 5 later. The Python model has the same delay (`RxDsp.latency`).

## 2. Models of the analog parts

| Model | File | Function |
|---|---|---|
| `p6_phy_pll` | `phy/model/` | TX DSP clock and PCLK from one reference with a ppm offset; PCLK changes without a short pulse |
| `p6_phy_rx_afe` | `phy/model/` | Interpolator, VGA, ADC, squelch detector (15 mV peak at the VGA input). While the two ends run at different rates its clock runs on, and the sample times wait |

## 3. Two-PHY bench

`dv/phy/tb_phy_pair.sv`: two PHYs with own reference clocks, two wires with noise and jitter, data pattern and check on PIPE.

| Part | File |
|---|---|
| PIPE MAC agent: reset, power, detection, rate change, settings, evaluation; checks the answers | `dv/phy/pipe_mac.py`, `dv/phy/msgbus_mac.py` |
| Register agent | `dv/phy/csr.py` |
| Firmware: Python reference, or the C firmware on the host | `dv/phy/firmware_model.py`, `dv/phy/firmware_c.py` |

| Test ([`test_phy_pair.py`](../../dv/test/phy/test_phy_pair.py)) | Checks |
|---|---|
| `bring_up_long`, `_medium`, `_short` | From reset to 64 GT/s in both directions, clocks up to 600 ppm apart, ADC offsets up to 30 mV: no error in 200,000 bits on RxData; the offset is found |
| `bring_up_strong` | Preset 4 on the short channel: no lock from the first CTLE setting, trained by the next attempt |
| `presets_long`, `presets_medium` | Figure of merit of the ten presets over RxEqEval against the Python Lane: every pair that differs by 10 or more in the same order; every value within 12; under 2 ms |
| `interruptions` | Evaluations ended early, RxEqTraining, RxStandby in an evaluation, signal lost and back, also in the middle of a training |
| `rate_32g` | 32 GT/s with evaluations, 2.5 GT/s, 64 GT/s, detection without a receiver |

Other tests: [`test_phy_adapt.py`](../../dv/test/phy/test_phy_adapt.py) (adaptation blocks, every output of every clock), [`test_phy_rx_lane.py`](../../dv/test/phy/test_phy_rx_lane.py) (`adapts_from_reset`, `taps_match_python`, `tuned_by_registers`, `gain_from_both_ends`), [`test_phy_handshakes.py`](../../dv/test/phy/test_phy_handshakes.py) (two Lanes without analog models, [phy_pipe.md](phy_pipe.md) §4).

## 4. Not covered

| Item | |
|---|---|
| More than one Lane in this bench | x4 runs in the full link ([full_link.md](full_link.md)) |
| Sign-sign LMS on a channel with little noise | Up to 4 dB above the best taps ([phy_model.md](phy_model.md) §7) |
| Spread spectrum during equalization | The frequency is held then; not in PHY v1 |
| Preset 10 | Set by LF, for transmitter tests; not ranked. Smallest margin on the 10 dB channel ([phy_seq.md](phy_seq.md) §6) |
