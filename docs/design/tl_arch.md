# Transaction Layer and config space (M7)

`p6_core` is the full Endpoint controller: `p6_link` ([link_arch.md](link_arch.md)) plus the Transaction Layer (`p6_tl_tx`, `p6_tl_rx`) and the configuration space (`p6_cfg`). PIPE is on one side; the application interface is on the other.

## 1. Structure

```
                 ┌──────────────────────────────── p6_core ─────────────────────────────────┐
 app TX ───────▶ │ p6_tl_tx: header encode → P / NP / Cpl queues → ordering + credit gate     │
 (hdr + data)    │           (p6_tl_fc_tx) → flit packer (NOP rules, 8 TLPs per half) ─tx_tlp─▶ │   ┌────────┐
                 │    ▲ core completions (config, UR)                          ▲ InitFC,      │◀─▶│ p6_link│◀─▶ PIPE
                 │ p6_cfg ◀── Cfg requests                                     │ UpdateFC    │   │        │
 app RX ◀─────── │ p6_tl_rx: split (16 DW / clock) → P / NP / Cpl rings (p6_tl_ring) → checks │   └────────┘
 (hdr + data)    │           → route: app, config, UR completion, drop ◀────────────rx_tlp── │
                 │           CREDITS_ALLOCATED ──────────────────────────────▶ UpdateFC      │
                 └───────────────────────────────────────────────────────────────────────────┘
```

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_core` | `rtl/ctrl/top/p6_core.sv` | Top: PIPE, application TX/RX, config status, events. Holds the TL in reset while Physical LinkUp = 0 | — |
| `p6_tl_pkg` | `rtl/ctrl/tl/p6_tl_pkg.sv` | Application header struct `tl_hdr_t`, TLP size from the first DW, credit helpers | 2.2.1.2 |
| `p6_tl_tx` | `rtl/ctrl/tl/p6_tl_tx.sv` | Header encode (Flit Mode Header Base + OHC), per-class queues, ordering, arbiter, flit packing | 2.2, 2.4, 4.2.3.4.1 |
| `p6_tl_fc_tx` | `rtl/ctrl/tl/p6_tl_fc_tx.sv` | Shared credit gate: limits from InitFC / UpdateFC / Optimized_Update_FC, blocks of 4 | 2.6.1.1 |
| `p6_tl_rx` | `rtl/ctrl/tl/p6_tl_rx.sv` | Find TLPs in flits, per-class buffers, receive checks, routing, credit release | 2.3, 2.6.1.2 |
| `p6_tl_ring` | `rtl/ctrl/tl/p6_tl_ring.sv` | Banked DW ring: 16 DW written and a 16-DW window read per clock | — |
| `p6_cfg` | `rtl/ctrl/cfg/p6_cfg.sv` + generated `rtl/ctrl/cfg/gen/` | Configuration space: registers from SystemRDL, BAR size masks, Bus / Device Number capture | 7.5.1–7.5.3 |
| `p6_dll` changes | `rtl/ctrl/dll/p6_dll.sv` | UpdateFC in every flit in DL_Active; received UpdateFC passed up | 3.5, 2.6.1 |
| `p6_flit_link` changes | `rtl/ctrl/flit/p6_flit_link.sv` | Received Optimized_Update_FC passed up | 4.2.3.4.2 |

## 2. Fixed choices for M7

| Item | Choice | Why |
|---|---|---|
| Datapath width | 16 DW (64 B) per clock in both directions (`BEAT_DW`) | At x16, 2.5 GT/s and PCLK 62.5 MHz a flit arrives every 4 clocks; 59 TLP DW / 4 = 15 DW per clock |
| RX TLP split | 16 DW per clock **whatever the number of TLPs** in those DW | A flit half can hold 8 TLPs, and the receiver cannot slow the sender down except with credits, so the split must always keep up with the line |
| RX output | One TLP at a time to the application, config space or a UR completion | Slower than the line for small TLPs; the TLPs then wait in the rings and the sender is held back by credits, which is the intended back-pressure |
| TX packing | One TLP segment (up to 16 DW) per clock | Packing slower than the line only means NOP Flits; it never loses data. Faster packing comes with the 64 GT/s datapath |
| Credits used | Shared credits only | The partner must advertise Zero dedicated credits (Table 3-2 row 4), so no Flit Mode Local TLP Prefix is sent |
| Credits advertised (`p6_core` parameters) | Shared P 32 H / 128 D, NP 32 H / 4 D, Cpl 32 H / 128 D (scale 01b); dedicated Zero | Receive buffers are sized from these (§5) |
| Credit blocks | Taken in blocks of 4 (sender), released by repeating the sender's block math per freed TLP (receiver) | Releasing only after 4 credits were freed can deadlock; the Python model has a test that shows it (`refmodel/fc.py`) |
| UpdateFC | One UpdateFC (shared) in every flit in DL_Active, rotating P, NP, Cpl | Sending more often than required is allowed (§2.6.1.2); it covers every scheduling rule and the 30 µs rule |
| Optimized_Update_FC | Received and used; never sent | Optional to send |
| Merged credits (Table 3-2 rows 5–8) | Not supported: a merged Cpl InitFC raises `ev_fc_err` | P2; the VIP never merges |
| Completions for application reads | Made by the application (RCB split, Byte Count, Lower Address) | Same split as common IP. The core makes completions only for config requests and UR |
| Tag tracking, Completion Timeout | Not in M7: received completions go to the application unchecked | M9 (`tl_cpl_track`) |
| Messages | Received messages are dropped and flagged (`ev_msg`) | M9 |
| Local TLP prefixes | Removed and flagged (`ev_prefix`, once per 16-DW chunk) | We advertise Zero dedicated credits, so the Flit Mode prefix should not come |
| DRS | Config requests always get Successful Completion; the DRS Message is not sent, DRS Supported = 0 | M9 (messages) |

## 3. Application interface

All signals are on PCLK. A TLP is one or more beats; the header is valid with the first beat (`*_sop`).

**TX (application → core)**

| Signal | Width | Meaning |
|---|---|---|
| `app_tx_valid`, `app_tx_ready` | 1, 1 | Beat handshake |
| `app_tx_sop`, `app_tx_eop` | 1, 1 | First / last beat of a TLP. A TLP with no data is one beat with both set |
| `app_tx_hdr` | `tl_hdr_t` (172 bits) | Decoded header; read on every beat, used from the `sop` beat |
| `app_tx_data` | 512 | Payload, payload DW 0 in bits [31:0] of the first beat |

`tl_hdr_t` fields: `kind` (MRd, MWr, Cpl, CplD; RX also CfgRd, CfgWr, Msg, Other), `tlp_type` (RX), `tc`, `attr`, `len` (DW, 0 = 1024), `addr[63:0]` (the core uses the 32-bit format below 4 GB), `first_be`, `last_be`, `tag[13:0]`, `ep`, `req_id`, `cpl_id`, `cpl_status`, `byte_count[12:0]`, `lower_addr[6:0]`, `bar` (RX). The core fills in its own Requester / Completer ID from the captured Bus and Device Number and adds OHC only when needed. Requests wait while Bus Master Enable is Clear.

**RX (core → application)**

| Signal | Width | Meaning |
|---|---|---|
| `app_rx_valid`, `app_rx_ready` | 1, 1 | Beat handshake |
| `app_rx_sop`, `app_rx_eop` | 1, 1 | First / last beat |
| `app_rx_hdr` | `tl_hdr_t` | Decoded header, with `bar` = 0 or 2 for memory requests |
| `app_rx_data` | 512 | Payload, as on TX; DW past the end of the payload read as 0 |
| `app_rx_np_ok` | 1 | Input: the application can take a memory read now. While low, Posted requests and completions still pass (§2.4) |

**Config / status / events:** `cfg_own_id`, `cfg_mse`, `cfg_bme`, `cfg_mps`, `cfg_mrrs`; link and DL state; `tx_tlp_count`; pulses `ev_malformed`, `ev_ur`, `ev_msg`, `ev_rx_overflow`, `ev_prefix`, `ev_fc_err` and the M6 link events. M9 turns the error pulses into AER logging and error messages.

## 4. Transmit path (`p6_tl_tx`)

| Step | What happens |
|---|---|
| Header encode | `tl_hdr_t` → Header Base (3 or 4 DW) + OHC. OHC-A1 only when the byte enables differ from the implied ones (§2.2.5.2), OHC-A5 for completions when the status is not SC or Lower Address[1:0] ≠ 0 |
| Queues | P, NP and Cpl: header entries (encoded DW, sizes, data credits, ordering stamp) and payload beats, stored whole before they can be chosen. Core completions (header + 1 DW) have their own queue |
| Ordering (§2.4.1, VC0, no RO/IDO use) | Each NP and Cpl entry carries the number of Posted TLPs queued before it and goes only when that many were sent, so it never passes an older Posted request. Posted TLPs may pass blocked NP and Cpl |
| Arbiter | Among heads allowed by ordering and by the credit gate: Posted, then completions (application and core in turn), then Non-Posted |
| Credit gate | Shared Transmitter Gate, Equation 2-8, Field Size per Table 2-47 and the advertised scale; 0 at InitFC = infinite |
| Packer | Writes the TLP into the 59-DW TLP area, up to 16 DW per clock. Before a TLP that would be the 9th in a flit half, the rest of the half is left as NOPs. When nothing can be sent and the flit layer is waiting, the rest of the flit is NOPs. Two flit buffers: one being filled, one waiting for the flit layer |

## 5. Receive path (`p6_tl_rx`)

| Step | What happens |
|---|---|
| Input | Two-flit buffer; each TLP area is split in 4 clocks (16, 16, 16, 11 DW) |
| Split | For each DW: NOP (dropped), local prefix (dropped, flagged), first DW of a TLP (size from it, §2.2.1.2) or part of the TLP in progress, which may have started in an earlier flit. NP and Cpl TLPs get an ordering stamp (Posted TLPs that arrived before them) |
| Rings (`p6_tl_ring`) | One per class. The DW of each class are packed with a prefix count and written 16 per clock into 16 banks. Size = (headers + 3) × 8 DW + (data credits + 3) × 4 DW, rounded up to a power of 2 (the 3 is the credit-block slack, `refmodel/fc.py`) |
| Receiver overflow | Equation 2-14 per credit type; flagged on `ev_rx_overflow` (behaviour after it is undefined, §2.6.1.2) |
| Output order | Posted first; a Non-Posted request or a completion leaves only after every older Posted TLP. Memory reads wait while `app_rx_np_ok` is low; config requests do not |
| Checks and routing | §5.1. The header is decoded from the ring window, the TLP goes to the application, the config space (then a completion), a UR completion, or is dropped |
| Credit release | When a TLP has left its ring: 1 header credit and its data credits, released as the sender's 4-credit blocks. The new CREDITS_ALLOCATED values go out in UpdateFC |

### 5.1 Receive checks in M7

| Check | Result | Spec |
|---|---|---|
| Reserved Type encoding | Malformed (dropped, `ev_malformed`) | 2.3 |
| Payload larger than Max_Payload_Size | Malformed | 2.2.2 |
| Memory request crossing a 4 KB boundary | Malformed | 2.2.7 |
| Byte enables: Length 1 with Last DW BE ≠ 0, or Length > 1 with a zero BE field | Malformed | 2.2.5 |
| Cfg request with Length ≠ 1 or without OHC-A3 | Malformed | 2.2.7.2 |
| Memory request outside the BARs (whole request inside one BAR), or Memory Space Enable Clear | UR: Cpl with UR status for a read, dropped for a write (`ev_ur`) | 2.3.1 |
| Cfg Type 0 to a Function other than 0 | UR | 2.3.1 |
| Any other request type (I/O, AtomicOps, MRdLk, Cfg Type 1, DMWr, ...) | UR | 2.3.1 |
| Message | Dropped (`ev_msg`) | 2.2.8 |
| Poisoned request or completion | Passed to the application with `ep` set | 2.7.2 (M9) |

## 6. Configuration space (`p6_cfg`)

The registers are described in SystemRDL (`defs/regs/p6_cfg.rdl`) and generated with PeakRDL-regblock into `rtl/ctrl/cfg/gen/` (`make gen`; `make gen-check` fails if the generated files are out of date). `p6_cfg` wraps the generated block: one register access per Cfg request with its byte enables, BAR size masking, Bus / Device Number capture from Type 0 Configuration Writes, and the link-state and parameter values of the read-only fields.

| Offset | Structure | Contents in M7 |
|---|---|---|
| 00h–3Fh | Type 0 header | IDs (parameters), Command (MSE, BME, Parity Error Response, SERR# Enable, INTx Disable), Status (Capabilities List, error bits RW1C), Class Code, Header Type 00h, BAR0/1 = 64-bit prefetchable memory (2^`BAR0_BITS` bytes), BAR2 = 32-bit memory (2^`BAR2_BITS` bytes), BAR3–5 and Expansion ROM not implemented, Capabilities Pointer 40h, Interrupt Pin 0 |
| 40h | Power Management Capability | Version 011b, D0 / D3hot only, No_Soft_Reset = 1, PowerState field. Power behaviour comes in M10 |
| 50h | PCI Express Capability | Version 2, Endpoint, Flit Mode Supported; Device Capabilities (MPS 512 B, Extended Tag, Role-Based Error Reporting); Device Control / Status (MPS, MRRS, Extended Tag Enable, error enables and status); Link Capabilities / Status (2.5 GT/s, width); Device Capabilities 2 (10-bit tags); Device Control 2 (10-Bit Tag Requester Enable); Link Capabilities 2 (2.5 GT/s); Link Status 2 (Flit Mode Status) |
| 100h | Extended capabilities | None in M7 (header reads 0). The 6.0 extended capabilities come in M9 |

Link speeds advertise 2.5 GT/s only until 64 GT/s works (M8).

## 7. Verification

| Test | Level | Shows |
|---|---|---|
| `test_fc` | Python model | Shared credits in blocks of 4: sender and receiver stay in step over wrap-around, the buffer never holds more than advertised + 3, no deadlock; the "release after 4" deadlock is shown |
| `test_completer` | VIP | Completer rules: Byte Count, Lower Address, RCB / MPS splitting, data reassembly |
| `test_tl_vip` | VIP ↔ VIP | The VIP Root Complex enumerates the VIP Endpoint model and runs random reads and writes over the full VIP link, x1 / x4 / x16; small credits with a slow receiver; UR cases |
| `test_tl_tx` | RTL `p6_tl_tx` | Random application TLPs and core completions: each TLP byte for byte as the Python builders make it, NOP rule, ≤ 8 TLPs per flit half, ordering, credits never exceeded (finite and infinite) |
| `test_tl_rx` | RTL `p6_tl_rx` | Dense random TLP streams packed by the Python model, with small credits so the rings wrap: every TLP to the right place with the right fields and payload, config requests and core completions, malformed / UR / message / prefix events, ordering, all credits back at the end |
| `test_core` | RTL `p6_core` ↔ VIP over PIPE | **First light:** enumeration (IDs, capability walk, PCI Express Capability, BAR sizing and assignment, MSE / BME), then random reads and writes to both BARs with a clean scoreboard (1,000 at x4 and x16, 300 at x1); error case (UR completions, malformed write dropped, traffic fine after); back-pressure case (slow application, small credits on both sides) |
