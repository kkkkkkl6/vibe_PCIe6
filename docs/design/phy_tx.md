# PHY transmit path and channel model (PH2)

One Lane from PIPE `TxData` to the voltage at the far receiver. Architecture: [phy_arch.md](phy_arch.md) §8 and §9. Reference model: [phy_model.md](phy_model.md).

```
TxData (PCLK) ─► p6_phy_tx_gearbox ─► p6_phy_pcs_tx ─► p6_phy_tx_ffe ─► p6_phy_tx_drv ─► p6_phy_channel ─► volts
                 FIFO + unpacker       level map         4-tap FIR        model            model (testbench)
└──────────────────────── p6_phy_tx (RTL) ─────────────────────────┘
```

## 1. Blocks

| Block | File | Kind | Function | Spec |
|---|---|---|---|---|
| `p6_phy_tx_gearbox` | `phy/rtl/pcs/` | RTL | 80-bit PIPE words to blocks of 32 symbols; PCLK to DSP clock through `p6_fifo_async` | PIPE Tables 6-1, 6-5 |
| `p6_phy_tx_unpack` | `phy/rtl/pcs/` | RTL | The part of the gearbox in the DSP clock: 4 or 5 units of 16 bits in, 2 or 4 out | |
| `p6_phy_pcs_tx` | `phy/rtl/pcs/` | RTL | Bits to level numbers | Figure 4-24 |
| `p6_phy_tx_ffe` | `phy/rtl/dsp/` | RTL | 4-tap FIR, exact integers | Figures 8-4, 8-5 |
| `p6_phy_tx` | `phy/rtl/top/` | RTL | The blocks above, one Lane | |
| `p6_phy_tx_drv` | `phy/model/` | Model | DAC code to volts, level mismatch | Figure 4-24, Equation 8-8 |
| `p6_phy_channel` | `dv/phy/` | Model | Channel + CTLE, noise and all other knobs | phy_arch.md §9 |

## 2. Gearbox

| Rate | PCLK | Word | DSP clock | Block | Words per block clock |
|---|---|---|---|---|---|
| 2.5 GT/s | 62.5 MHz | 80 bits every second PCLK | 78.125 MHz | 32 bits | 0.4 |
| 32 GT/s | 500 MHz | 64 bits every PCLK | 1000 MHz | 32 bits | 0.5 |
| 64 GT/s | 1000 MHz | 64 bits every PCLK | 1000 MHz | 64 bits (32 PAM4) | 1 |

| Rule | |
|---|---|
| Clocks | Both from the PHY PLL, any phase between them |
| Start | Blocks start 3 DSP clocks after a full block is in the buffer, so the FIFO synchronizer never leaves a hole |
| Words stop | `underflow_o` pulses once, the output is idle, and the path starts again with the next word. A rest shorter than a block stays in the buffer and leaves with the next words |
| DSP clock too slow | `overflow_o` |
| Rate change | Only while both resets are active (`phy_ctrl` will do this, PH4) |
| Electrical Idle | One flag per 20 bits (2.5 GT/s), 16 bits (32 GT/s) or 16 PAM4 symbols (64 GT/s), carried with the data |

## 3. FFE

| Item | |
|---|---|
| Coefficients | Magnitudes in 1/24, 6 bits, as in the PIPE `TxDeemph_C*` fields; C−1 and C+1 are subtracted |
| Output | 8-bit signed code, −72 .. +72, exact |
| Idle symbols | Own code 0; value 0 for their neighbors |
| New coefficients | Used from the next whole block |
| Coefficients after a rate change | The old ones may stay for up to about 20 ns after `PhyStatus` rises at 2.5 GT/s (before `PhyStatus` or with it at 32 and 64 GT/s). Never visible: the MAC keeps `TxElecIdle` = 1 until it has sampled `PhyStatus` (PIPE 7.1 §8.4.1), so the transmitter sees the end of Electrical Idle 2 PCLKs = 32 ns after that at the earliest |
| Latency | 2 DSP clocks |

## 4. Channel model

`v(t)` is the sum of (level change × step response) over the last 64 UI (phy_model.md §3). The step responses are written by `refmodel.phy.channel.write_tables` into one file: 3 rates × 4 channels × 16 CTLE settings, plus one flat table per rate. The simulation gets the file name with `+phy_tables=`.

| Knob | Signal | Unit |
|---|---|---|
| Rate, channel, CTLE setting | `table_i` (`channel.table_index`) | |
| Random noise | `noise_i` | V rms |
| Random and dual Dirac jitter | `rj_i`, `dj_i` | UI rms, UI peak to peak |
| Sinusoidal jitter | `sj_amp_i`, `sj_freq_i` | UI peak to peak, cycles per UI |
| Frequency offset | The receiver sets its sample times `rx_t_i`; `ppm_i` in the lane bench | ppm |
| Crosstalk | `xt_i`: gain on the clean signal of another Lane | |
| Burst errors | `burst_i`: flips the sign of one block of 32 symbols | |
| Lane skew | `skew_i` | UI |
| Polarity, signal loss | `invert_i`, `loss_i` | |
| Lane reversal | Wiring in the bench (`swap_i`) | |
| Level mismatch | `rlm_i` of the driver model | RLM |

All knobs may change during a simulation. Each Lane has its own random numbers, started by `seed_i` in reset.

## 5. Lane bench

`dv/phy/tb_phy_lane.sv`: two Lanes, PRBS7 / 15 / 31 generator, `p6_phy_tx`, driver, channel, an ideal receiver (fixed phase, no equalizer, no CDR) and the PRBS checker. After its lock the checker runs on its own sequence, so one wrong symbol counts once.

## 6. Tests

| Check | Where |
|---|---|
| Every code of every block against the Python FFE: 3 rates, random data, idle flags, coefficients and clock phases, also a phase that moves by ±1 DSP clock; stop and restart, reset during traffic, overflow | [`test_phy_tx.py`](../../dv/test/phy/test_phy_tx.py) |
| Volts sent and received against Python, sample by sample | [`test_phy_lane.py`](../../dv/test/phy/test_phy_lane.py) `models_match_python` |
| No errors on the clean channel, 3 rates | `clean_no_errors` |
| Error rate with Gaussian noise against the formula: PAM4 1e-1 to 1e-4, NRZ 1e-2 and 1e-3 | `noise_follows_theory` |
| Each knob: measured, or by its exact effect | The other cases |
| Unpacker: no overflow, every unit leaves once, unchanged, in order; it starts and goes on as soon as enough units are there, and `underflow_o` for exactly the missing ones (k-induction) | `dv/formal/p6_phy_tx_unpack.sby` |
| Whole gearbox, three rates, any clock ratio: every bit of `TxData` comes out once at its place with its Electrical Idle flag; `overflow_o` for exactly the words not taken (k-induction). Not proven: that the clocks of the table never cause an overflow | `dv/formal/p6_phy_tx_gearbox.sby` |

## 7. Not built yet

| Item | Milestone |
|---|---|
| PIPE handshakes and message bus on the PHY side (`phy_pipe_if`), coefficient registers, power states | PH4 |
| Clock change during a rate change | PH4 (`phy_ctrl`) |
| Receiver clock from the CDR | PH3 |
| Reflections, s-parameter files; crosstalk is a scaled copy, without its own frequency response | Later |
| Serializer | The DAC codes are the output of the RTL; 32 symbols per clock |
