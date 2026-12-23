# VIP architecture (M4: PIPE agent, link partner, link channel; M6: flit layer and DLL; M7: Transaction Layer and Root Complex; M8: Recovery, Hot Reset)

The VIP is the controller's test partner. It is written in Python (cocotb + pyuvm) and shares no code with the RTL. It uses the Python reference models (`refmodel/`) for 8b/10b, the scrambler, flits and the generated field definitions.

## 1. Structure

```
            ┌──────────── tb_vip_pipe (Verilator) ────────────┐
 MAC side   │                     PIPE                        │   PHY side
 M4: VIP partner (PipeMacComp) ──▶ signals ◀── PIPE PHY agent (PipePhyAgent)
 M5: RTL controller (DUT)          │            driver = PipePhyModel, monitor = PipeMonitor
            └─────────────────────────────────────────────────┘        │
                                                                 link channel (side a)
                                                                       │  skew, polarity,
                                                                       │  lane reversal, BER
                                                                 link channel (side b)
                                                                       │
                                                         far link partner (LinkPartnerComp)
                                                         LTSSM + 8b/10b + flits, Root Port or Endpoint
```

| Folder | Contents | Needs a simulator |
|---|---|---|
| `dv/vip/link/` | Link partner (LTSSM, lanes, deskew, flits), channel model, configuration | No: runs in plain Python too |
| `dv/vip/pipe/` | PIPE signal bundle, PIPE PHY model, PIPE MAC adapter, PIPE monitor, pyuvm components | Yes (cocotb) |
| `dv/vip/tl/` | Transaction Layer (credits, ordering, packing), Root Complex agent with scoreboard, Endpoint model, memory completer | No: runs in plain Python too |
| `dv/test/vip/` | VIP-against-VIP tests and the PIPE testbench top `tb_vip_pipe.sv` | Partly |

## 2. Components

| Component | File | UVM role | Synopsys VIP equivalent | What it does |
|---|---|---|---|---|
| `LinkPartner` | `link/partner.py` | Behavioral model | PCIe VIP device (link partner) | A full logical PHY at 2.5, 32 and 64 GT/s: LTSSM, TS1/TS2, SKP, lane deskew, polarity, lane reversal, IDLE Flits / Idle data. Root Port (`Role.DOWNSTREAM`) or Endpoint (`Role.UPSTREAM`) |
| `LaneRx`, `LaneParser`, `LaneTx` | `link/lane.py` | — | Serial/PIPE receiver of the VIP | Comma alignment, polarity inversion, 8b/10b decode with disparity check, Ordered Set parsing, descrambling |
| `HsRx`, `HsTx` | `link/hs.py` | — | 128b/130b and 1b/1b receiver / transmitter of the VIP | Block alignment, Ordered Sets, TS, Data Stream slots, EIEOS / SKP / SDS / EIOS order. Coding by the reference lanes, in the table-driven form of `link/fast128.py` |
| `start_pclk` | `pipe/pclk.py` | — | Clock agent | PCLK generator: changes the period 3 to 20 cycles after a new `pclk_sel`, then reports it on `pclk_cur` |
| `LinkChannel` | `link/channel.py` | — | Serial link / interconnect model | Bit streams per lane with skew, polarity, lane reversal, missing lanes, random bit errors |
| `FlitLink` | `link/flitlink.py` | Behavioral model (plugs into `LinkPartner.flit_link`) | DLL / flit layer of the PCIe VIP | Flit retry (handshake phases, Flit Sequence Numbers, Ack, Standard and Selective Nak, TX and RX Retry Buffers, Standard and Selective Replay, replay timeout) and the Data Link Layer (DL states, Feature Exchange, InitFC1/InitFC2). M8: `enter_idle_handshake()` (called by the partner in Configuration.Idle / Recovery.Idle), `recovery_req` on REPLAY_NUM rollover and after 256 flits (1b/1b: 512) in the Sequence Number Handshake; `sel_nak` = probability that a Nak that may be Selective is. `late_nak` starts a replay on the third Explicit flit of a group. Hooks: `tlp_source`, `delivered`, `tx_corrupt` / `rx_corrupt` for error injection. See [link_arch.md](link_arch.md) |
| `DspPm` | `link/pm.py` | Behavioral model + checker | Power management of the PCIe VIP | Downstream Port: answers PM DLLPs, L1 and L2, checks the Endpoint's rules |
| `L0p` | `link/l0p.py` | Behavioral model + checker | L0p of the PCIe VIP | Either port type: width changes in L0; checks the other end; knobs to lose DLLPs, refuse, or not train |
| `FlitChecker` | `link/flitcheck.py` | Scoreboard / checker | Protocol checker of the PCIe VIP | Checks every flit a device sends: CRC, reserved bits, IDLE Flit contents, sequence numbers against what was sent before, explicit-number runs, Prior Flit bit, Ack / Nak contents (Standard and Selective), no Explicit flit after only one or two Nak Flits, no replay started on the third Explicit flit of a group (`dut_rules`, our design rule), DLLP type for the DL state. An IDLE Flit (Configuration.Idle, Recovery.Idle) breaks the Prior Flit and Explicit runs and restarts the Sequence Number Handshake pattern. Written apart from `FlitLink` |
| `TransactionLayer` | `tl/tl.py` | Behavioral model (on `FlitLink`'s TL hooks) | TL of the PCIe VIP | P / NP / Cpl queues with the ordering rules (§2.4.1), shared credit gate in blocks of 4, packing with `refmodel.flit.FlitPacker`, TLP extraction, receive credit accounting and overflow check, `break_credits` (error injection: Posted TLPs without credits), UpdateFC in every flit, UpdateFC / Optimized_Update_FC handling. An infinite shared type is advertised and recognized as scale 00b / value 0 (Table 3-2 row 3); any other value 0 is reported as an error. Knobs: credits advertised, random NOPs, slow receiver |
| `RootComplex` | `tl/rc.py` | Sequencer + scoreboard | Root Complex model / requester + PCIe VIP scoreboard | Config and memory requests, tags, completion checks (Requester ID, Completer ID, status, Byte Count, Lower Address). Sequences are generators: `enumerate_ep()` (IDs, capability walk, PCI Express Capability, BAR sizing and assignment, MSE / BME) and `random_rw()` (random reads / writes checked against a shadow memory). Serves Endpoint DMA from host memory. Checks the format of messages from the Endpoint and keeps them in `messages`; memory writes to `msi_ranges` are kept as interrupts in `msi`. `cpl_hook` changes or drops completions to the Endpoint. Gives a Segment with every Configuration Write and checks it in completions (`flit_ep`); checks the DRS Message (`need_drs`) |
| `EndpointModel` | `tl/ep_model.py` | Behavioral model | Endpoint model | Type 0 config space written from the spec, BAR decode, memory, UR. Used to test the Root Complex VIP-against-VIP |
| `read_completions`, `Memory` | `tl/completer.py` | — | Completer model | Byte Count / Lower Address rules and random legal RCB / MPS splitting; also used by the application agent of the RTL tests |
| `DirectPort` | `link/channel.py` | — | Serial interface of the VIP | Connects a partner straight to the channel |
| `PipePhyModel` | `pipe/phy_model.py` | Driver of `PipePhyAgent` | PIPE PHY model of the VIP ("PHY mode") | Plays the PHY for a MAC: reset, PowerDown, receiver detection, TxData → channel, channel → RxData / RxCLK |
| `PipeMacAdapter` + `PipeMacPort` | `pipe/mac_adapter.py` | Driver of `PipeMacComp` | PIPE MAC model of the VIP ("MAC mode") | Lets a `LinkPartner` drive the MAC side of PIPE. M4 stand-in for the controller; PH4 PIPE MAC agent for the PHY |
| `PipeMonitor` | `pipe/monitor.py` | Monitor (analysis port `ap`) | PIPE monitor / protocol checker | Reports PIPE handshakes as `PipeEvent`s and checks the PIPE rules in §5 |
| `PipePhyAgent` | `pipe/agents.py` | Agent (active / passive) | PIPE agent | Monitor always; PHY driver when active (`is_active` in ConfigDB) |
| `LinkPartnerComp`, `PipeMacComp` | `pipe/agents.py` | Components | — | pyuvm wrappers of the far and near partners |

**Time base.** One tick is 4 ns (one Symbol time at 2.5 GT/s). Each line rate has its step: 10 bits per lane per tick at 2.5 GT/s, 64 bits per half tick at 32 GT/s, 64 bits per quarter tick at 64 GT/s (`link/rates.py`). The PIPE PHY model owns line time: it moves 80 bits per lane every 2 PCLKs at 2.5 GT/s, 64 bits every PCLK at 32 and 64 GT/s, and calls `channel.advance(ticks)`, which runs the far partner for the same time at its own rate.

## 3. Link partner LTSSM

| State | Spec | Sends | Leaves when | Status |
|---|---|---|---|---|
| Detect.Quiet | 4.2.7.1.1 | Electrical Idle | 12 ms or Electrical Idle exit on any lane | ✅ |
| Detect.Active | 4.2.7.1.2 | Receiver detection | All lanes found → Polling; none → Quiet; some → wait 12 ms, detect again, same lanes → Polling | ✅ |
| Polling.Active | 4.2.7.2.1 | TS1, PAD/PAD | ≥ 1024 TS1 sent and 8 consecutive TS1/TS2 (PAD) on all lanes; 24 ms timeout path | ✅ (Compliance path → Detect, logged) |
| Polling.Configuration | 4.2.7.2.3 | TS2, PAD/PAD | 8 consecutive TS2 on any lane and 16 TS2 sent after the first one received; records the partner's Flit Mode bit | ✅ |
| Configuration.Linkwidth.Start | 4.2.7.3.1 | DSP: TS1 Link N / PAD. USP: TS1 PAD / PAD, then echoes N | DSP: 2 TS1 with its Link number; USP: 2 TS1 with a Link number on its lanes | ✅ |
| Configuration.Linkwidth.Accept | 4.2.7.3.2 | DSP: Lane numbers 0..w-1 (widest group with lane 0, or the top lane with reversal). USP: received numbers, or its own when it cannot reverse | Link formed → Lanenum.Wait; Flit_Mode_Enabled set here | ✅ |
| Configuration.Lanenum.Wait | 4.2.7.3.4 | TS1 with Link and Lane numbers | Lane numbers changed (DSP, USP), or TS2 received (USP) | ✅ |
| Configuration.Lanenum.Accept | 4.2.7.3.3 | TS1 | DSP: numbers match, or are reversed and it can reverse → Complete; subset → narrower Link. USP: 2 TS2 that match → Complete | ✅ |
| Configuration.Complete | 4.2.7.3.5 | TS2 with the agreed numbers; unused lanes go idle | 8 TS2 with matching numbers and same rate ID on all lanes, 16 TS2 sent, deskew done | ✅ |
| Configuration.Idle | 4.2.7.3.6 | IDLE Flits (Flit Mode) or Idle data | Flit Mode: 2 IDLE Flits received and 4 sent after the first; Non-Flit: 8 Idle symbol times and 16 sent | ✅ |
| L0 | 4.2.7.5 | IDLE Flits / Idle data, SKP every 1180 Symbol times at a flit boundary | TS1/TS2 on a configured lane, `retrain()`, `set_hot_reset(True)` (Downstream Port), `FlitLink.recovery_req`, or no signal on the configured lanes for 128 µs → Recovery.RcvrLock | ✅ (M8) |
| Recovery.RcvrLock | 4.2.7.4.1 | TS1, configured Link / Lane numbers | 8 consecutive TS1/TS2 with our numbers, speed_change 0, on all configured lanes → RcvrCfg; 24 ms → Configuration (a TS with our numbers came) or Detect | ✅ (M8) |
| Recovery.RcvrCfg | 4.2.7.4.4 | TS2; Hot Reset bit when a Downstream Port is directed to Hot Reset (Flit Mode) | 8 consecutive TS2 with our numbers, one rate ID, on all configured lanes, 16 TS2 sent after one received, deskew done → Recovery.Idle (notes the Hot Reset bit); 48 ms → Detect | ✅ (M8) |
| Recovery.Idle | 4.2.7.4.5 | IDLE Flits / Idle data | Hot Reset (directed, TS2 bit in Flit Mode, 2 TS1 with it in Non-Flit Mode); 2 TS1 with Lane PAD → Configuration; L0 like Configuration.Idle; 2 ms → RcvrLock once, then Detect | ✅ (M8) |
| Hot Reset | 4.2.7.11 | TS1 with the Hot Reset bit; LinkUp = 0 (FlitLink back to DL_Inactive) | Directed: 2 TS1 with the bit → Detect unless still directed; not directed: those TS1 restart the 2 ms timer, 2 ms without → Detect | ✅ (M8) |
| Recovery.Speed | 4.2.7.4.3 | EIOS, then Electrical Idle | Own transmitters and all receive lanes idle → new rate: highest common rate after a successful negotiation, else the rate at entry to Recovery, else 2.5 GT/s (32 GT/s from 64 GT/s). Then 800 ns (6 µs if not successful) → RcvrLock; 48 ms → Detect | ✅ (M8) |

| Recovery.Equalization | 4.2.7.4.2 | TS1, or TS0 at 64 GT/s (Table 4-51), with the equalization fields | `link/eq.py`: Phases 0–3 (USP) or 1–3 (DSP) with their time limits → RcvrLock, or Recovery.Speed on a timeout | ✅ (M8) |

Polling.Configuration (M8 fix): "eight consecutive TS2 are received" counts once seen in the state, even when the partner already sends the TS1 of Configuration. The RTL had the same race (see [mac_arch.md](mac_arch.md) §3).

**Lane rules used by the partner**

| Rule | Spec | How |
|---|---|---|
| Polarity inversion | 4.2.5.5 | TS identifiers decode as D21.5 (TS1) or the inverted D5.2 (TS2) → flip that lane, re-lock |
| Lane-to-lane deskew | 4.2.5.12 | Arrival time of each lane's TS2 COM (before the deskew FIFO) → delay the early lanes; checked on the next TS2. Limit `max_deskew` = 8 Symbols (spec: 20 ns = 5) |
| Lane reversal | 4.2.5.11, 4.2.7.3 | Optional on each side (`lane_reversal`). Logical lane of a physical lane = the Lane number agreed in Configuration.Complete |
| Skew settling | 4.2.7.3.1 | When some lanes meet a Configuration condition, wait `settle_ticks` for the others before picking the width |
| Flit striping | 4.2.3 | Flit byte k on logical lane k mod width; flits start after the last TS2 / SKP Ordered Set |
| SKP | 4.2.8.1, 4.2.8.4 | COM + 3 SKP every `skp_interval` Symbol times; received SKP Ordered Sets may have 1–5 SKPs |

**Not modeled yet**

| Feature | Spec | Planned |
|---|---|---|
| 5, 8 and 16 GT/s; speed change in Non-Flit Mode; equalization redo | 4.2.4, 4.2.7.4.2 | Tier 2 |
| Disabled, Loopback, Polling.Compliance, width change through Recovery | 4.2.7.2.2, 4.2.7.9–4.2.7.10 | With the RTL features that need them |
| Modified TS1/TS2, Alternate Protocols, upconfigure, crosslinks | 4.2.5.1, 4.2.5.2 | Not in v1.0 |
| Clock offset (ppm) and SKP removal by an elastic buffer | 4.2.8 | With the RTL elastic buffer (M5) |

## 4. Link channel

| Knob (`ChannelConfig`) | Meaning | Default |
|---|---|---|
| `lanes_a`, `lanes_b` | Lanes on each side; wires = the smaller number. Lanes without a wire see no receiver | — |
| `reversal` | Side-a lane i ↔ side-b lane n-1-i | off |
| `skew_ab`, `skew_ba` | Extra delay per wire and direction, in UI | 0 |
| `invert_ab`, `invert_ba` | D+/D- swapped per wire and direction | off |
| `ber` | Random bit error rate on every wire | 0 |
| `_Wire.set_fber(fber, burst)` (per wire, set by the test) | First bit error rate with bursts, as a receiver with a DFE makes them (§4.2.3.1.4 note). 64 GT/s: the PAM4 level moves by one; the next UI is wrong with probability `burst`, with the opposite sign, until a level cannot move. Below 64 GT/s: flipped bits | 0, 0 |
| `base_delay_ui` | Flight time common to all lanes | 40 UI (400 ps each) |
| `ChannelConfig.random(...)` | Random skew 0–50 UI (20 ns, Table 8-11 LRX-SKEW at 2.5 GT/s) and random polarity | — |

Each end has its own line rate. A wire keeps line time, so delays in ns stay the same at every rate. A receiver at another rate than the bits on the wire sees activity with random contents.

## 5. PIPE PHY agent

| Handshake | PIPE | VIP PHY model behavior |
|---|---|---|
| Reset | §8.2 | PhyStatus = 1 while Reset# is low, drops 8 PCLKs after Reset# rises |
| PowerDown change | §8.3 | New state after 4 PCLKs, then one PhyStatus pulse. P0, P1, P2 accepted |
| Receiver detection | §8.7 | TxDetectRx in P1 → after 6 PCLKs one PhyStatus pulse with RxStatus = 011b on lanes the channel connects |
| Transmit | Tables 3-1, 6-1 | In P0, TxData sent when TxDataValid = 1; each TxElecIdle bit idles 2 symbols |
| Receive | §6.2.1, Table 6-8 | RxData every 2 PCLKs with RxCLK; raw bits, not symbol-aligned (the MAC aligns); RxElecIdle when the whole word is idle; RxValid = 1 in P0 |
| Message bus | §6.1.4, phy_arch.md §6 | `pipe/msgbus.py`, one per Lane: preset table (FS 24, LF 8), FS / LF written before the PhyStatus of a rate change, TxDeemph applied within 128 ns, `RxEqEval` answered after 0.2–1.5 µs with a figure of merit |
| Rate / width | §8.4.1, phy_arch.md §4 | Rates 0, 4, 5 with PCLK Rates 0, 3, 4, width 80. After a new `Rate`: PclkChangeOk after 5 PCLKs, waits for PclkChangeAck (and checks the PCLK period), PhyStatus 20 PCLKs later. Lines idle and RxValid = 0 meanwhile; until PhyStatus the RxCLK of each Lane comes and goes on its own |

**PIPE monitor checks** (each one is broken on purpose in `dv/test/vip/test_pipe_monitor.py`)

| ID | Rule | PIPE |
|---|---|---|
| PIPE-RST | PhyStatus deasserts within 1000 PCLKs after Reset# | §8.2 |
| PIPE-PD | PowerDown does not change again before the PhyStatus of the last change | §8.3 |
| PIPE-EI | P0 is left only with TxElecIdle = 1 on every lane | Table 6-5 |
| PIPE-DET | TxDetectRx only in P1 and held until PhyStatus | §8.7 |
| PIPE-RXST | RxStatus "receiver detected" only with PhyStatus | §8.7 |
| PIPE-TXV | TxDataValid in P0 toggles every PCLK at 2.5 GT/s and stays 1 at 32 and 64 GT/s (80 bits) | Table 3-1 |
| PIPE-RATE | Rate and PCLK Rate change together to a legal pair, only in Electrical Idle, with RxStandby in P0 and nothing else pending; PowerDown stays during the change | §8.4.1 |
| PIPE-PCK | PclkChangeAck rises only while PclkChangeOk = 1 and stays until it drops | §8.4.1 |

**Message bus checks** (`pipe/msgbus.py`, reported as PHY model errors)

| Item | Rule |
|---|---|
| Bus | Only legal commands; no write before the write_ack; at most 5 writes per group; no write during a rate change |
| TxDeemph | Legal coefficients (§4.2.4.1); written after a change to 32 or 64 GT/s before the Lane transmits |
| FS / LF | The values written are the partner's |
| `RxEqEval` | At 32 / 64 GT/s only, with `RxEqInProgress`, after FS / LF, one at a time; the partner's transmitter does not change meanwhile |
| `PAM4RestrictedLevels` | 1 while the partner sends TS0, 0 for an evaluation |

**Equalization checks** (`link/eq.py`, reported as partner warnings): FS / LF and starting preset in Phase 1; each answer against the setting the other transmitter really has, in time (500 ns) and value; rejects only for illegal requests; Precoding On bit; coefficients shown after equalization.

**Figure of merit.** The channel holds a random best setting per Lane, direction and rate; the value falls with the distance from it. So both ends can be checked for having found the best setting they tried.

**Link partner checks** (counters in `LinkPartner.stats`; tests require them to stay 0 in L0)

| Counter | Counts |
|---|---|
| `l0_errors` | In L0: bad flits, code errors, non-idle data, lanes out of step |
| `flits_bad` | Flits that fail CRC after FEC correction (§4.2.3.4.2 valid flit) |
| `lane_misaligned` | Symbol times where only some configured lanes had data (deskew wrong) |
| `flit_cut` | An Ordered Set arrived in the middle of a flit |
| `rx_os_errors` | Bad Ordered Sets, unexpected K symbols, 8b/10b code errors |

## 6. Configuration (`LinkConfig`)

| Field | Meaning | Default |
|---|---|---|
| `role` | `DOWNSTREAM` (Root Port) or `UPSTREAM` (Endpoint) | — |
| `num_lanes` | Physical lanes of the port | 1 |
| `flit_mode` | Advertise Flit Mode | on |
| `link_speeds` | Advertised Supported Link Speeds | up to 64 GT/s |
| `enh_link` | Enhanced Link Behavior Control sent (Table 4-25) | 10b, No Equalization Needed |
| `eq_auto` | A Downstream Port takes the Link to the highest rate by itself (§4.2.4) | on |
| `eq_fs`, `eq_precode`, `eq_usp_ts2`, `eq_partner_preset`, `eq_requests`, `eq_reject`, `eq_mute` (its answers fit no request), `eq_answer_ticks`, `eq_seed` | Equalization: own FS, precoding asked for, EQ TS2 sent by an Upstream Port, starting preset given, number of requests, presets to reject, wait for an answer, seed | see `config.py` |
| `link_number` | Link number a Downstream Port sends | 0 |
| `lane_reversal` | Lane reversal supported | on |
| `fast_sim` | Short LTSSM timeouts (Detect.Quiet 2 µs, 2 ms timers 40 µs, ...) | on |
| `ts1_polling` | TS1s sent in Polling.Active | 1024 (spec) |
| `skp_interval` | Symbol times between SKP Ordered Sets | 1180 |
| `settle_ticks`, `max_deskew` | Skew handling (§3) | 64, 8 |

## 7. Tests

| Test | File | Shows |
|---|---|---|
| `test_train_to_l0` | `test_link_train.py` | x1, x2, x4, x8, x16, clean and with skew + polarity + reversal: L0, Flit Mode, matching lane numbers, one polarity flip per inverted wire, 4000 Symbol times of error-free IDLE Flits |
| `test_train_reversed_lanes`, `test_reversal_one_side` | `test_link_train.py` | Reversed board, reversal done by either end |
| `test_width_mismatch` | `test_link_train.py` | x16↔x4, x4↔x16, x8↔x2, x16↔x1 train at the narrower width |
| `test_no_flit_mode` | `test_link_train.py` | One side without Flit Mode: both train in Non-Flit Mode |
| `test_reversal_unsupported_does_not_train`, `test_skew_too_large_is_flagged`, `test_bit_errors_in_l0_are_reported`, `test_detect_no_partner` | `test_link_train.py` | Cases that must fail are seen to fail |
| `test_pipe_selftrain` | `test_pipe_selftrain.py` | Over PIPE in Verilator: x1, x4, x8, x16; near end as Endpoint or Root Port; PIPE handshakes seen by the monitor, no monitor errors |
| `test_pipe_monitor` | `test_pipe_monitor.py` | Clean PIPE sequence passes; each PIPE check fires when broken |
| `test_link_speed` | `test_link_speed.py` | Two partners: 2.5 → 32 and 2.5 → 64 GT/s, started by either end, x1 / x4 / x16; exact LTSSM path, 800 ns of Electrical Idle, error-free IDLE Flits at the full rate, Recovery at the new rate; the EIEOS rules of §4.2.5.3 (first sequence after the change; at most 32 TS1, or 63 TS when a received TS2 restarts the count, between EIEOS); refused without No Equalization Needed; a rate that does not work falls back to 2.5 GT/s |
| `test_link_eq` | `test_link_eq.py` | Two partners: 2.5 → 32 → 64 GT/s with equalization at both rates, x1 / x4 / x16, with precoding, 32 GT/s only, a Reserved starting preset, no answer (back to 2.5 GT/s); every equalization check fires on a partner that breaks its rule |
| `test_fast128` | `test_fast128.py` | The table-driven lanes equal the reference lanes |
| `test_flit_link` | `test_flit_link.py` | `FlitLink` against itself: DL_Active, Feature and InitFC values, every Payload Flit once and in order, with FEC-corrected bytes, CRC errors both ways (Nak + replay) and a replay timeout |
| `test_flit_selective` | `test_flit_selective.py` | Selective Nak, `FlitLink` against itself flit by flit: one lost flit costs exactly one replayed flit and nothing arrives twice; random errors, round trips and buffer sizes, every receiver path reached; a replay whose first flit is lost where the jump back cannot be seen; Standard Nak after a Selective one; FLIT_REPLAY_NUM steps and rollover for both types and encodings; the handshake limit of 256 / 512 flits |
| `test_tl_vip` | `test_tl_vip.py` | Root Complex + TL against the Endpoint model + TL over the full VIP link: enumeration and 1,000 random reads / writes (x4, x16; 300 at x1) with a clean scoreboard; small credits and a slow receiver on both sides (credit stalls, UpdateFC); UR completions; wire order of each TL checked against §2.4.1; directed ordering test with credit-blocked Posted and Non-Posted TLPs |
| `test_completer` | `test_completer.py` | Completer rules: Byte Count, Lower Address, RCB / MPS splits, data reassembly |
| `test_l0p` | `test_l0p.py` | L0p between two partners: width changes under traffic, protocol, Recovery, the checks fire |
| `test_recovery` | `test_recovery.py` | M8, two partners with FlitLinks: Recovery directed on either side under traffic (x1, x4, x16), three Recoveries in one run, every TLP area once and in order, the handshake run again; REPLAY_NUM rollover (all flits one way corrupted) enters Recovery after exactly 3 replays; 256 flits in the Sequence Number Handshake ask for Recovery; Hot Reset directed by the Downstream Port in Flit and Non-Flit Mode (both ends in Hot Reset, DL_Inactive, train again, fresh traffic from sequence number 1) |

Run them with `make test TEST=dv/test/vip`. `SEED=n` changes the channel's random skew and polarity.
