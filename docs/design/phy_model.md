# PHY reference models (PH1)

Python models of the PHY in [`refmodel/phy/`](../../refmodel/phy/). They are the reference for the PHY RTL and for the SystemVerilog analog models (PH2 to PH4). The architecture is in [phy_arch.md](phy_arch.md). Section numbers refer to the PCIe 6.0 spec.

## 1. Modules

| Module | Contents | Number format | Used as reference for |
|---|---|---|---|
| `levels` | Bits, level numbers, symbol values; PRBS7 / 15 / 31 | Integer | `pcs_tx`, `pcs_rx`, pattern generator (PH2, PH3) |
| `tx` | 4-tap TX FFE, presets, coefficient rules; driver with level mismatch (RLM) | FFE integer, driver real | `tx_ffe`, `tx_drv` (PH2) |
| `channel` | Loss, TX edge, CTLE; step and pulse response tables | Real | Channel model (PH2), `rx_afe` (PH3) |
| `rx` | VGA gain steps, ADC, FFE, DFE, slicer, LMS; `Equalizer`: best possible taps (MMSE) | Integer; `Equalizer` real | `rx_dsp` (PH3), `adapt` (PH4) |
| `cdr` | Three phase detectors, loop filter, phase code | Integer | `cdr` (PH3) |
| `link` | One Lane end to end with noise, jitter and frequency offset; bring-up sequence | — | Lane bench (PH2, PH3), firmware sequence (PH5) |
| `analysis` | Error rate formulas, statistical error rate, eye height, figure of merit | Real | Lane bench, `eye_mon` (PH4) |

The integer models work on blocks of 32 symbols, one block per DSP clock, as the RTL does.

## 2. Spec mapping

| Item | Spec | Model |
|---|---|---|
| Levels 0 to 3 = −400, −133, +133, +400 mV | Figure 4-24 | `levels.VALUE`, `tx.driver` |
| Bit order in a byte | §4.2.3.1.1, PIPE Table 6-1 | `levels.bits_to_levels`: low pair first, level = 2·b1 + b0 |
| TX FFE | Figures 8-4 and 8-5 | A new symbol meets C−2 first, so C−2 and C−1 act on symbols still to come. The indices printed next to the delay line count the other way; the drawing decides |
| Presets | Tables 8-1 and 8-2 | `tx.P`, `tx.Q`, in 1/24 |
| Coefficient rules | §4.2.4.1 | `tx.legal` |
| Level mismatch | Equation 8-8 | `tx.rlm` |
| Channel loss | Table 8-8 and its notes | §3 below |
| TX edge | Table 8-14: 10.94 ps, 10 % to 90 %, Gaussian | `channel.step_response` |
| CTLE | Equation 8-15 (64 GT/s), 8-14 (32 GT/s), none at 2.5 GT/s (§8.4.1.6) | `channel.ctle` |
| DFE tap limit | §8.4.1.10: \|d1\| < 0.55 h0 | `rx.D1_MAX` |
| Jitter used in the tests | Table 8-14: Rj 0.215 ps rms, Dj 0.938 ps; Sj mask of Figure 8-49 | `link.Impairments` |

## 3. Channel

| Channel | Loss at 16 GHz, with RX package | Use |
|---|---|---|
| `none` | 0 dB | Checks against theory |
| `short` | 10 dB | |
| `medium` | 20 dB | |
| `long` | 32 dB | Default: 64 GT/s calibration channel plus package |

Loss in dB is `a·sqrt(f) + b·f` with minimum phase. `a` and `b` go through the middle of the Table 8-8 limits (4.1 dB at 1 GHz, 28 dB at 16 GHz) and are scaled to the loss wanted.

**Table for the simulation:** the step response, 32 points per UI, 64 UI long, one table per CTLE setting. The voltage is the sum of (level change × step response). With a table of steps, jitter moves edges: a symbol equal to the one before has no edge and gets no jitter. A sum of pulses with jittered start times would add noise to constant levels.

| Table property | Value |
|---|---|
| ISI beyond 64 UI, rms, PAM4 data | 0.3 % (short), 0.8 % (medium), 1.6 % (long) of the main cursor; 2.7 % at 32 GT/s on `long` |
| Effect on the receiver error (about 14 % on `long`) | Less than 0.2 dB |

## 4. Fixed-point formats

| Signal | Format | Notes |
|---|---|---|
| Symbol value `s` | −3, −1, +1, +3 | NRZ uses −3 and +3 |
| TX FFE output (DAC code) | 8 bits signed, −72 .. +72 | Exact, no rounding; 72 = 400 mV |
| VGA | 6-bit code, 0.5 dB per step from 0 dB | Set from the signal level: rms at the ADC at most 125 mV |
| ADC | 6 bits, ±300 mV | |
| Sample `x` | 7 bits signed, `2·code + 1` | Odd values: symmetric around 0, no offset |
| FFE taps (3 pre, main, 8 post) | 8 bits signed | `y = (Σ tap·x + 8) >> 4`, saturated to 10 bits |
| DFE tap `d1` | −17 .. +17 | `z = y − d1·s[n−1]` |
| Slicer | Levels at ±32, ±96; thresholds 0, ±64 | A value on a threshold goes to the upper level |
| LMS accumulators | 14 fraction bits | Step 2^−mu per block, mu from 0 to 14 |
| Phase accumulator | 16 fraction bits below one step of 1/64 UI | Integral path: 8 more bits, limited to ±1953 ppm |

## 5. CDR

| Detector | Uses | When |
|---|---|---|
| Bang-bang | ADC data and edge samples | 2.5 GT/s; first lock on levels 0 and 3 |
| Mueller-Müller | ADC samples **before** the FFE, and decisions | 32 and 64 GT/s |
| Sign-sign | Sign of the slicer error, and decisions | Only with frozen taps: its result depends on the taps |

The Mueller-Müller detector takes the samples before the FFE, so the taps can adapt without moving the sampling point. It locks where `h(+1) − h(−1) = beta/16 · h(0)`; `beta` is a setting (4 by default).

| Gain setting (`kp`, `ki` shifts) | Value |
|---|---|
| Bang-bang | 13, 13 |
| Mueller-Müller, PAM4 | 7, 9 |
| Mueller-Müller, two levels (NRZ, TS0) | 6, 8. The symbol power is 9 instead of 5, so the same shifts would give 1.8 times the loop gain |

**Loop delay:** 6 blocks between a detector result and its phase in the model (`LoopFilter.latency`), the same as the RTL pipeline ([phy_rx.md](phy_rx.md) §2). Limits found on the `short` channel (the highest loop gain) and with the Sj mask on `long`:

| Setting | Result |
|---|---|
| Delay 6, gains above | No errors with the tones tested: 10 and 20 MHz on `short`, 20 MHz on `medium`, 400 kHz to 100 MHz on `long` |
| Delay 8, gain 7, 9 also for two levels | Loses lock on `short` during training |
| Delay 8 to 10, gains above | Keeps lock; 1 to 98 errors in 80,000 symbols on `short` with the 20 MHz tone |
| `kp` = 6 for PAM4 | Errors with the 2 or 4 MHz tone on `long` |

**Changing the detector:** each result keeps the gains it was measured with on its way through the loop pipeline, so detector and gains can change at any time.

## 6. Bring-up sequence

`link.bring_up`, from reset taps (main = 64, others 0):

| Step | Blocks (= ns) | Detector | LMS | Data |
|---|---|---|---|---|
| 1. VGA from the signal level | — | — | Off | — |
| 2. First lock | 600 | Bang-bang | Off | Levels 0 and 3 (as TS0) |
| 3. Taps | 3,000 | Mueller-Müller | mu = 7 | Levels 0 and 3 |
| 4. PAM4 | 4,000 | Mueller-Müller | mu = 9, then 11 | PAM4 |

Total 7.6 µs; the limit for one evaluation is 2 ms (§4.2.7.4.2).

## 7. Results

Noise 1 mV rms at the VGA input and the Table 8-14 jitter, 96,000 symbols after the bring-up:

| | `short` | `medium` | `long` |
|---|---|---|---|
| CTLE setting, preset | 5, Q1 | 7, Q1 | 13, Q1 |
| Eye before FFE and DFE | Closed | Closed | Closed |
| Symbol errors | 0 | 0 | 0 |
| Statistical symbol error rate | below 1e-20 | below 1e-20 | below 1e-12 |

Starting values of phy_arch.md §13, checked with the best possible taps. Receiver error, rms, in % of the distance from a level to its threshold (100 % = threshold):

| Setup | `short` | `medium` | `long` |
|---|---|---|---|
| **6-bit ADC, 12 taps, 1-tap DFE** | 4.5 | 6.3 | 10.4 |
| 5-bit ADC | 7.9 | 11.0 | 15.0 |
| 7-bit ADC | 2.9 | 4.3 | 8.8 |
| FFE with 4 post taps instead of 8 | 4.5 | 6.8 | 10.8 |
| No DFE | 5.1 | 6.5 | 12.5 |
| Taps rounded to 8 bits | 5.7 | 7.8 | 11.3 |

The starting values stay. The smooth channel has no reflections, which is what the later FFE taps are for, so their value is not visible here.

**LMS against the best taps:** within 2 dB on `medium` and `long`. On `short` it stops about 4 dB above the minimum: with little noise, the sign-sign LMS can hold more than one combination of the first post tap and `d1`. That channel still has the smallest error of the three.

`make phy-report` writes the plots (error rate, eye, channel, training) and these tables to `build/phy/`.

## 8. Tests

| File | Checks |
|---|---|
| [`test_phy_blocks.py`](../../dv/test/refmodel/test_phy_blocks.py) | Each module against values typed from the spec, hand calculations, or a plain symbol-by-symbol rewrite |
| [`test_phy_link.py`](../../dv/test/refmodel/test_phy_link.py) | Error rate against theory from 1e-1 to 1e-5; eye opening on three channels; statistical rate against counted errors; frequency offset ±600 ppm; Sj mask; 2.5 and 32 GT/s |

## 9. Not covered

| Item | Where |
|---|---|
| Reflections, crosstalk, s-parameter files | Channel knobs in PH2 |
| 33 kHz tone of the Sj mask (32 UI) | Not simulated: one period is 30 µs. Its frequency slope is lower than that of the 400 kHz tone, which is tested |
| Independent reference clocks with spread spectrum (Figure 8-48) | Not in PHY v1 |
| DFE error propagation in the statistical rate | Counted errors include it; the statistical rate does not |
| CTLE choice, figure of merit ranking of presets | PH4 |
| ADC offset and gain errors | PH3, with the AFE model |
| Requirement IDs of Chapter 8 | They apply to the hardware; they are mapped when the RTL and analog models are tested (PH2 and later) |
