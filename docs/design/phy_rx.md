# PHY receive path (PH3)

One Lane from the voltage at the receiver to PIPE `RxData`, with clock recovery. Adaptation and registers: [phy_top.md](phy_top.md), [phy_csr.md](phy_csr.md). Architecture: [phy_arch.md](phy_arch.md) §8. Reference model: [phy_model.md](phy_model.md).

```
 volts ─► p6_phy_rx_afe ─► p6_phy_rx_dsp ─► p6_phy_rx_gearbox ─► RxData, RxCLK, RxValid
          (model: PI,        FFE, DFE,         32 symbols to 80 bits
           VGA, ADC)         slicer
              ▲                 │
              └── phase code ── p6_phy_cdr
```

## 1. Blocks

| Block | File | Kind | Function | Spec |
|---|---|---|---|---|
| `p6_phy_rx_afe` | `phy/model/` | Model | Phase interpolator with the receiver clock, VGA, 6-bit ADC, edge samples | phy_arch.md §8 |
| `p6_phy_rx_dsp` | `phy/rtl/dsp/` | RTL | 12-tap FFE, 1-tap DFE, slicer, 32 symbols per clock | §8.4.1.10 (limit of the DFE tap) |
| `p6_phy_cdr` | `phy/rtl/cdr/` | RTL | Three phase detectors, loop filter, phase code | §8.3.5.5, Figure 8-49 |
| `p6_phy_rx_gearbox` | `phy/rtl/pcs/` | RTL | Level numbers to bits, blocks to PIPE words, RxCLK | Figure 4-24; PIPE 6.2.1, Table 6-1 |
| `p6_phy_rx` | `phy/rtl/top/` | RTL | The RTL blocks above, one Lane | |

## 2. Data path

| Clock | Content |
|---|---|
| 0 | ADC codes (flops in the ADC) |
| 1 | Products of the FFE |
| 2 | FFE output `y` |
| 3 | Decisions, slicer input `z`, error `e`, main-tap sample `x` |
| 4 | Phase detector: partial sums, with the settings of their clock |
| 5 | Phase detector result with its gains |
| 6 | New phase code, used for the block sampled at clock 7 |

**DFE:** each decision needs the one before it. The slicer works out all four cases for every symbol; five levels of selection then combine them. The result equals a symbol-by-symbol DFE.

**Structure:** the FFE slice, the slicer of one symbol, and the phase detector sums of four symbols are small modules used many times (`p6_phy_rx_fir`, `p6_phy_rx_slice4`, `p6_phy_cdr_pd4`), so synthesis maps each once. One Lane: about 200,000 cells, most of them the 384 multipliers of the FFE.

**Settings:** taps, `d1` and the PAM4 / NRZ mode may change at any clock; a block uses the values of one clock.

## 3. Clock recovery

| `det_i` | Detector | Use |
|---|---|---|
| 0 | Off: the loop keeps its frequency | Holdover |
| 1 | Bang-bang | 2.5 GT/s; first lock on levels 0 and 3 |
| 2 | Mueller-Müller, with `beta_i` for the lock point | 32 and 64 GT/s |
| 3 | Sign-sign | Frozen taps only |

| Rule | |
|---|---|
| Gains | `kp_i` and `ki_i` are stored with each result. Detector and gains can change at any clock without mixing old results with new gains |
| Phase code | Modulo 64 (1 UI). One update must stay below half a turn; an assertion (`P6_CHECKS`) checks it |
| Frequency range | ±1953 ppm; the two ends need ±600 ppm |
| Loop delay | Part of the design: the gains of phy_model.md §5 hold for this delay. More stages need a new check of the gains |

**Limit:** the Mueller-Müller detector needs data that changes. A stretch in which neighboring symbols are strongly alike (10 sigma above random data, found at one place of PRBS31 started from all ones) moves the sampling point by up to about 0.2 UI and causes a few errors. Scrambled data does not have such stretches. The PRBS generator therefore starts from a mixed value.

## 4. RX gearbox

| Rate | Block | Word | RxCLK |
|---|---|---|---|
| 2.5 GT/s | 32 bits | 80 bits | 31.25 MHz on average; periods of 2 and 3 DSP clocks (25.6 and 38.4 ns) |
| 32 GT/s | 32 bits | 64 bits, 8 per slice | 500 MHz |
| 64 GT/s | 64 bits | 64 bits, 8 per slice | The DSP clock |

RxCLK runs whenever the receiver clock runs, also with RxValid = 0 (PIPE 6.2.1). The position of symbols and blocks in the word is arbitrary (alignment is in the MAC).

## 5. Results with fixed taps

Noise 1 mV rms at the VGA input, jitter of Table 8-14.

| Check | Result |
|---|---|
| Lock from reset, 10 / 20 / 32 dB channels, −600 / 0 / +600 ppm | All lock; no errors in 128,000 symbols each |
| The same at −600 and +600 ppm from 8 sampling points over the UI | All 48 lock; no errors in 19,200 symbols each |
| Gain loop from code 0 and from code 63 | The same gain on each channel; no errors in 48,000 symbols |
| 32 dB channel, +300 ppm | No error in 3.2 million symbols: below 1e-6 with 95 % confidence (FBER limit, §4.2.3.1.1) |
| More noise, 32 dB channel | 5 mV: 2.10e-2 (Python 2.05e-2); 4 mV: 4.6e-3 (Python 4.5e-3) |
| Sj mask, 400 kHz to 100 MHz, 32 dB channel | No errors at the 7 tones tested |
| 2.5 and 32 GT/s, 32 dB channel | No errors in 128,000 symbols each |

## 6. Tests

| Check | Where |
|---|---|
| Data path and clock recovery against Python, every output of every clock, settings changing during traffic; gearbox bit by bit | [`test_phy_rx_blocks.py`](../../dv/test/phy/test_phy_rx_blocks.py) |
| Whole bring-up in the loop, bit exact against Python; ADC codes against the Python channel; §5 | [`test_phy_rx_lane.py`](../../dv/test/phy/test_phy_rx_lane.py) |
| Gearbox: every unit leaves once, unchanged, in order; bits of each level and `RxValid` right (k-induction) | `dv/formal/p6_phy_rx_gearbox.sby` |
| Gain loop: one code at a time, never over the end, one window left out after a step; sums cannot overflow (k-induction) | `dv/formal/p6_phy_agc.sby` |
| Tap adaptation: exact steps, limits instead of wrap-around, frozen taps do not move (k-induction) | `dv/formal/p6_phy_adapt.sby` |
| Clock recovery: frequency limited, never wrapped; phase exact modulo 1 UI; results travel with their gains; with the detector off the frequency stays (k-induction, detector sums free) | `dv/formal/p6_phy_cdr.sby` |

Bench: `dv/phy/tb_phy_rx_lane.sv`. The receiver runs on the clock of the interpolator model, so transmitter and receiver clocks really differ. PRBS checkers sit on the decisions and on `RxData` in the RxCLK domain.

## 7. Not built yet

| Item | Milestone |
|---|---|
| Differences between the slices of a time-interleaved ADC (gain, offset, timing). One offset for the whole ADC is corrected ([phy_seq.md](phy_seq.md)) | Later |
| Timing: each stage of §2 is one clock at 1 GHz. No timing analysis has been made. The loop has room for about two more stages with the same gains (phy_model.md §5) | Timing work of the plan (M12) |
| 33 kHz tone of the Sj mask | Not simulated (phy_model.md §9) |
