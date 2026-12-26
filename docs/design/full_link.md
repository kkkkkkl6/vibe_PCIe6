# Full link (PH6)

Our controller on our PHY at both ends of a link, with the firmware in control. Nothing between the two ends is driven by the test.

```
p6_link (Downstream Port) ── PIPE ── p6_phy ══ wires with loss, noise, jitter, skew ══ p6_phy ── PIPE ── p6_link (Upstream Port)
                                        │                                                │
                                    C firmware                                      C firmware
```

## 1. Bench

| Part | File |
|---|---|
| One Port: `p6_link`, `p6_phy`, PLL, drivers, front ends, source and check of TLP bytes, counters | `dv/phy/p6_full_end.sv` |
| Two Ports and two wires per Lane | `dv/phy/tb_full_link.sv` |
| Firmware on the host, one CPU per PHY for all its Lanes | `dv/phy/firmware_c.py` |
| Test | [`dv/test/full/test_full_link.py`](../../dv/test/full/test_full_link.py) |

| Item | Setting |
|---|---|
| Lanes | x1, x4 |
| Clocks | +300 and −300 ppm, or the other way round |
| Channel | 20 dB, 1 mV noise, the jitter of the calibration channel; ADC offsets up to 30 mV, another one on each Lane |
| Lanes against each other | Skew up to 5 UI from Lane to Lane, random polarity, Lane reversal |
| Controller | `FAST_SIM` = 1: the time limits of the LTSSM are divided by 60 to 120. The firmware runs at its real speed, so the time limit of a request phase at 32 GT/s is enough for 7 presets, at 64 GT/s for all 10 |

## 2. Tests

| Test | Checks |
|---|---|
| `train`, x1 and x4 | From reset to L0 at 2.5 GT/s; one equalization at 32 GT/s and one at 64 GT/s, with figures of merit from the PHY; DL_Active; then 300 Payload Flits each way, and 300 more through a Recovery: every one arrives once, in order and unchanged. No rule of the PIPE interface broken |
| `noise`, x1 | 1,000 Payload Flits each way at 1, 5, 6 and 7 mV of noise. Corrected FEC groups and invalid flits against the number that follows from the rms error the eye monitor measures: within a factor of 2 where 20 or more are expected. Naks and replays where flits are lost, none where not. No Payload Flit lost or changed |

Prediction: symbol error rate p = 1.5 · Q(32 / rms), 1,024 symbols per flit in three FEC groups; a group corrects one byte. Example, one run (corrected / invalid, expected in brackets):

| Noise | rms error | Corrected | Invalid flits |
|---|---|---|---|
| 5 mV | 7.57 | 17 (18) | 0 (0) |
| 6.5 mV | 9.32 | 561 (484) | 54 (39) |
| 7.5 mV | 10.59 | 12,021 (9,738) of 9,614 flits | 4,040 (3,403) |

At 8.5 mV most of the bandwidth goes into replays, and the Link goes through Recovery again and again.

## 3. What only the full link showed

| Finding | Where it is described |
|---|---|
| The controller lost a word every 1666 clocks with a partner 600 ppm faster | [mac_arch.md](mac_arch.md) §2, clock tolerance |
| Arrival times for the deskew must not be counted on the recovered clocks | [mac_arch.md](mac_arch.md) §2 |
| The receiver must follow preset changes between evaluations | [phy_seq.md](phy_seq.md) §3 |

## 4. Not covered

| Item | |
|---|---|
| More than 4 Lanes | The parameter is there; a x4 run takes 20 minutes |
| 10 and 32 dB channels with the controller | The PHY alone is tested on them ([phy_top.md](phy_top.md)) |
| Power states over the full link (L1, L2 with PCLK removed), L0p, Hot Reset | The controller is tested with the PHY model of the VIP; the PHY handshakes in `tb_phy_ctrl` |
| Transaction Layer | The TLP bytes are random data; `p6_core` is an Endpoint and has no counterpart in RTL |
| Computing time of the CPU | PH7. Rough limits: [phy_seq.md](phy_seq.md) §5 |
