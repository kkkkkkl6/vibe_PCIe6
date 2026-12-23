# User guide

How to run, watch and debug the controller, and what software sees. How to connect it is in the [integration guide](INTEGRATION_GUIDE.md).

## 1. First run

| Step | Command | Result |
|---|---|---|
| 1 | `make setup` | Tools in `~/.vibe_pcie6_tools` ([ENV_SETUP.md](ENV_SETUP.md)) |
| 2 | `make test TEST="dv/test/core -k x4_enum_rw"` | The model of a Root Complex trains the Link, enumerates the Endpoint and does 1,000 random reads and writes; about 2 minutes |
| 3 | `WAVES=1 make test TEST="dv/test/core -k x4_enum_rw"` | The same, with `build/sim/<name>/dump.fst` for GTKWave |

Useful cases of `dv/test/core/test_core.py`:

| Case | Shows |
|---|---|
| `x4_enum_rw`, `x16_enum_rw` | Enumeration and traffic at 2.5 GT/s |
| `x4_64g_crc` | Training to 64 GT/s with equalization, then traffic with flit errors and replays |
| `x4_interrupts` | INTx, MSI, MSI-X |
| `x4_errors`, `x4_err_tlp`, `x4_err_link`, `x4_err_cpl` | Error handling and Advanced Error Reporting |
| `x4_pm`, `x4_64g_pm` | L1, D3Hot, PME, L2 |
| `x4_64g_l0p` | Link width changes under traffic |

## 2. From reset to traffic

| Phase | What happens | Signals to watch |
|---|---|---|
| 1. Detect, Polling, Configuration | The Lanes find each other at 2.5 GT/s | `ltssm_state` 0 to 9, `link_width` |
| 2. L0 | Flits run | `ltssm_state` = 10, `link_up` = 1, `flit_mode` = 1 |
| 3. Data Link Layer | Feature exchange, credits | `dl_state` 0 to 4, `dl_up` = 1 |
| 4. Speed change | With `speed_req` = 1 or by the Root Port: 32 GT/s with equalization, then 64 GT/s | `ltssm_state` 11, 12, 15, 16; `rate` 0, 4, 5 |
| 5. Ready | One Device Readiness Status Message; configuration requests are answered from then on | `ev_msg` on the other side |
| 6. Enumeration | Software reads the capabilities and writes the BARs | `cfg_own_id`, `cfg_mse`, `cfg_bme` |
| 7. Traffic | Both directions | `app_tx_*`, `app_rx_*` |

`ltssm_state`:

| Value | State | Value | State | Value | State |
|---|---|---|---|---|---|
| 0 | Detect.Quiet | 7 | Configuration.Lanenum.Accept | 14 | Hot Reset |
| 1 | Detect.Active | 8 | Configuration.Complete | 15 | Recovery.Speed |
| 2 | Polling.Active | 9 | Configuration.Idle | 16 | Recovery.Equalization |
| 3 | Polling.Configuration | 10 | L0 | 17 | L1 |
| 4 | Configuration.Linkwidth.Start | 11 | Recovery.RcvrLock | 18 | L2 |
| 5 | Configuration.Linkwidth.Accept | 12 | Recovery.RcvrCfg | | |
| 6 | Configuration.Lanenum.Wait | 13 | Recovery.Idle | | |

`dl_state`: 0 DL_Inactive, 1 DL_Feature, 2 FC_INIT1, 3 FC_INIT2, 4 DL_Active.

## 3. Sending and receiving

Signals and header fields are in [tl_arch.md](design/tl_arch.md) §3; the rules for the application in the integration guide, §6.

**A write to host memory, 32 bytes**

| Clock | `valid` | `sop` | `eop` | `app_tx_hdr` | `app_tx_data` |
|---|---|---|---|---|---|
| until `app_tx_ready` | 1 | 1 | 1 | `kind` = MWr, `len` = 8, `addr`, `first_be` = Fh, `last_be` = Fh | DW 0 to 7 in bits [255:0] |

**A read of host memory**

| Step | Side | Contents |
|---|---|---|
| 1 | `app_tx` | One beat, `sop` = `eop` = 1: `kind` = MRd, `len`, `addr`, byte enables, a free `tag` |
| 2 | `app_rx` | One or more CplD with that `tag`; `byte_count` says how many bytes are still to come, with this one |
| 3 | `app_rx` or `app_cpl_tmo` | Instead: a Cpl with `cpl_status` ≠ 0, or a timeout after 40 to 50 ms |

**A read of a BAR by the host**

| Step | Side | Contents |
|---|---|---|
| 1 | `app_rx` | `kind` = MRd, `bar` = 0 or 2, `addr`, `len`, `tag`, `req_id` |
| 2 | `app_tx` | CplD with the same `tag`, `req_id`, `tc`, `attr`, `seg_v`, `seg`; `byte_count` and `lower_addr` |

Order: a write is never passed by a later read or completion, in both directions. Anything else may be reordered between the classes.

## 4. Registers

Everything is in the 4 KB configuration space.

| Offset | Structure | Details |
|---|---|---|
| 00h | Type 0 header | [tl_arch.md](design/tl_arch.md) §6 |
| 40h | Power Management | [pm_arch.md](design/pm_arch.md) §5 |
| 50h | PCI Express | tl_arch.md §6 |
| 90h, B0h | MSI, MSI-X (Table and Pending bits in BAR4) | [err_arch.md](design/err_arch.md) §7 |
| 100h | Advanced Error Reporting | err_arch.md §5 |
| 160h, 190h, 1C0h | Secondary PCI Express, Physical Layer 32.0 and 64.0 GT/s | err_arch.md §8 |
| 1E0h | Flit Logging | err_arch.md §8 |
| 220h | Device 3 (Segment, L0p) | pm_arch.md §6 |
| 230h | Lane Margining (registers only) | err_arch.md §8 |

Software that knows PCI Express needs no driver change for: enumeration, MPS, MRRS, MSI and MSI-X, AER, ASPM L1, D3Hot, L0p.

## 5. Common tasks

| Task | How |
|---|---|
| Stay at 2.5 GT/s | `speed_req` = 0 and a Root Port that does not ask for more |
| Go to Recovery | Pulse `retrain_req` |
| Fewer Lanes to save power | Software: Target Link Width in Device Control 3 (228h) with L0p Enable. Application: `app_l0p_req` with `app_l0p_wl` (0 to 4 for x1 to x16) |
| Never fewer Lanes | Hardware Autonomous Width Disable (Link Control bit 9), or `app_l0p_nak` = 1 |
| ASPM L1 | Link Control bits [1:0] = 10b, at the Root Port first |
| Wake the host from D3Hot | Pulse `app_pme`, with PME_En set |
| Measure the bit error rate | Flit Logging: FBER Measurement Control at 1F0h, counters from 1F4h on |
| An interrupt when the Link gets worse | Flit Error Counter at 1ECh |

## 6. Debugging

| What you see | Look at | Often the reason |
|---|---|---|
| `ltssm_state` goes 0, 1, 0, 1 | `rx_status` during receiver detection | No partner, or the PHY does not answer TxDetectRx |
| Stops at 2 | `rx_valid`, `rx_elec_idle` | No symbol lock; the wrong `rx_clk` |
| Falls back from 15 to 2.5 GT/s | Equalization status at 19Ch and 1CCh | Equalization failed; FS, LF or presets of the PHY |
| `dl_state` stops at 2 | `ev_rx_invalid`, `ev_protocol_err` | Flits arrive damaged |
| `ev_replay` often | Flit Error Log at 1E4h | Bit errors: see which Lanes in the FBER counters |
| `ev_rollover`, then Recovery | — | The same flit failed four times |
| A read gets status UR | `ev_ur`, Header Log at 11Ch | Outside the BARs, MSE = 0, or D3Hot |
| `app_tx_ready` stays 0 | `cfg_bme`, `pm_d3`, `dl_up`, credits | Bus Master Enable not set; D3Hot; the Root Port gives no credits |
| `ev_malformed` | Uncorrectable Error Status at 104h, Header Log | MPS set differently at both ends |
| `ev_rx_overflow` | — | The partner sent more than the credits given |
| No interrupt | MSI or MSI-X enable, mask, BME | BME = 0 also stops MSI and MSI-X |

The error registers and the events that lead to them are listed in [err_arch.md](design/err_arch.md) §3. For a simulation, `P6_CHECKS` turns on the assertions inside the RTL.

## 7. What is not there

| Item | Note |
|---|---|
| 5, 8 and 16 GT/s; Non-Flit Mode | A partner that needs them stays at 2.5 GT/s in Flit Mode, or does not link up |
| Loopback, Polling.Compliance, Disabled | Needed for compliance tests; later |
| Equalization again on request | The first equalization is used |
| Several Functions, SR-IOV, FLR, AtomicOps, IDE, TPH, PTM | Later or optional |
| Timing in a real cell library | After v1.0 |

The full list, with the reason for each requirement of the spec, is in [dv/reqs/summary.md](../dv/reqs/summary.md) and `dv/reqs/requirements.csv`.
