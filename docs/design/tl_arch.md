# Transaction Layer and config space (M7)

`p6_core` is the full Endpoint controller: `p6_link` ([link_arch.md](link_arch.md)) plus the Transaction Layer (`p6_tl_tx`, `p6_tl_rx`) and the configuration space (`p6_cfg`). PIPE is on one side; the application interface is on the other. Errors, messages and interrupts (M9) are in [err_arch.md](err_arch.md).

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
| `p6_core` | `rtl/ctrl/top/p6_core.sv` | Top: PIPE, application TX/RX, config status, events. Holds the TL and the configuration registers in reset while Physical LinkUp = 0 (DL_Inactive, including Hot Reset): for an Upstream Port, DL_Down is handled as a reset of all PCI Express registers (M8; until M7 the registers were reset only by `rst_n`) | 2.9.1, 6.6.1 |
| `p6_tl_pkg` | `rtl/ctrl/tl/p6_tl_pkg.sv` | Application header struct `tl_hdr_t`, TLP size from the first DW, credit helpers | 2.2.1.2 |
| `p6_tl_tx` | `rtl/ctrl/tl/p6_tl_tx.sv` | Header encode (Flit Mode Header Base + OHC), per-class queues, ordering, arbiter, flit packing | 2.2, 2.4, 4.2.3.4.1 |
| `p6_tl_fc_tx` | `rtl/ctrl/tl/p6_tl_fc_tx.sv` | Shared credit gate: limits from InitFC / UpdateFC / Optimized_Update_FC, blocks of 4 | 2.6.1.1 |
| `p6_tl_fc_rx` | `rtl/ctrl/tl/p6_tl_fc_rx.sv` | Receive credits: CREDITS_RECEIVED with the overflow check, CREDITS_ALLOCATED released in the sender's blocks of 4 | 2.6.1.2 |
| `p6_tl_arb` | `rtl/ctrl/tl/p6_tl_arb.sv` | Round-robin arbiter over Posted / Completion / Non-Posted, used by TX and RX | 2.4.1 |
| `p6_tl_rx` | `rtl/ctrl/tl/p6_tl_rx.sv` | Find TLPs in flits, per-class buffers, receive checks, routing, credit release | 2.3, 2.6.1.2 |
| `p6_tl_ring` | `rtl/ctrl/tl/p6_tl_ring.sv` | Banked DW ring: 32 DW written and a 16-DW window read per clock | — |
| `p6_cfg` | `rtl/ctrl/cfg/p6_cfg.sv` + generated `rtl/ctrl/cfg/gen/` | Configuration space: registers from SystemRDL, BAR size masks, Bus / Device Number capture | 7.5.1–7.5.3 |
| `p6_dll` changes | `rtl/ctrl/dll/p6_dll.sv` | UpdateFC in every flit in DL_Active; received UpdateFC passed up | 3.5, 2.6.1 |
| `p6_flit_link` changes | `rtl/ctrl/flit/p6_flit_link.sv` | Received Optimized_Update_FC passed up | 4.2.3.4.2 |

## 2. Fixed choices for M7

| Item | Choice | Why |
|---|---|---|
| Datapath width | 16 DW (64 B) per clock in both directions (`BEAT_DW`) | At x16, 2.5 GT/s and PCLK 62.5 MHz a flit arrives every 4 clocks; 59 TLP DW / 4 = 15 DW per clock |
| RX TLP split | 32 DW per clock **whatever the number of TLPs** in those DW | A flit half can hold 8 TLPs, and the receiver cannot slow the sender down except with credits, so the split must always keep up with the line: one flit every 2 clocks at x16, 64 GT/s |
| RX output | One TLP at a time to the application, config space or a UR completion | Slower than the line for small TLPs; the TLPs then wait in the rings and the sender is held back by credits, which is the intended back-pressure |
| TX packing | One TLP segment (up to 16 DW) per clock | Packing slower than the line only means NOP Flits; it never loses data. This is half the line rate at x16, 64 GT/s (§8) |
| Credits used | Shared credits only | The partner must advertise Zero dedicated credits (Table 3-2 row 4), so no Flit Mode Local TLP Prefix is sent |
| Infinite credits | A shared type is infinite only when advertised as scale 00b / value 0 (Table 3-2 row 3). Value 0 with scale 01b–11b is not a legal shared advertisement: flagged on `ev_fc_err`, never read as infinite | Table 3-2 |
| Arbitration | Round robin over the classes whose head may go (ordering and credits applied first) | A Posted TLP can always pass a blocked one (§2.4.1), and no class waits for more than 3 grants (formal proof) |
| Credits advertised (`p6_core` parameters) | Shared P 32 H / 128 D, NP 32 H / 4 D, Cpl 32 H / 128 D (scale 01b); dedicated Zero | Receive buffers are sized from these (§5) |
| Credit blocks | Taken in blocks of 4 (sender), released by repeating the sender's block math per freed TLP (receiver) | Releasing only after 4 credits were freed can deadlock; the Python model has a test that shows it (`refmodel/fc.py`) |
| UpdateFC | One UpdateFC (shared) in every flit in DL_Active, rotating P, NP, Cpl | Sending more often than required is allowed (§2.6.1.2); it covers every scheduling rule and the 30 µs rule |
| Optimized_Update_FC | Received and used; never sent | Optional to send |
| Merged credits (Table 3-2 rows 5–8) | Not supported: a merged Cpl InitFC raises `ev_fc_err` | P2; the VIP never merges |
| Completions for application reads | Made by the application (RCB split, Byte Count, Lower Address) | Same split as common IP. The core makes completions only for config requests and UR |
| Tag tracking, Completion Timeout | `p6_tl_cpl_track`: only completions that match an outstanding read reach the application | [err_arch.md](err_arch.md) §6 |
| Messages | Received messages that an Endpoint supports or ignores are taken and flagged (`ev_msg`); the slot power limit goes to the Device Capabilities register. The rest are Unsupported Requests | [err_arch.md](err_arch.md) |
| Local TLP prefixes | Removed and flagged (`ev_prefix`, once per 32-DW chunk) | We advertise Zero dedicated credits, so the Flit Mode prefix should not come |
| DRS | Config requests always get Successful Completion; one DRS Message after every DL_Up | [err_arch.md](err_arch.md) §8 |

## 3. Application interface

All signals are on PCLK. A TLP is one or more beats; the header is valid with the first beat (`*_sop`).

**TX (application → core)**

| Signal | Width | Meaning |
|---|---|---|
| `app_tx_valid`, `app_tx_ready` | 1, 1 | Beat handshake |
| `app_tx_sop`, `app_tx_eop` | 1, 1 | First / last beat of a TLP. A TLP with no data is one beat with both set |
| `app_tx_hdr` | `tl_hdr_t` (181 bits) | Decoded header; read on every beat, used from the `sop` beat |
| `app_tx_data` | 512 | Payload, payload DW 0 in bits [31:0] of the first beat |
| `app_cpl_tmo`, `app_cpl_tmo_tag` | 1, 14 | Pulse: the read with this Tag got no completion in time; the Tag is free again |
| `app_irq` | `NUM_IRQ` | Interrupt sources, levels ([err_arch.md](err_arch.md) §7) |

`tl_hdr_t` fields: `kind` (MRd, MWr, Cpl, CplD; RX also CfgRd, CfgWr, Msg, Other), `tlp_type` (RX), `tc`, `attr`, `len` (DW, 0 = 1024), `addr[63:0]` (the core uses the 32-bit format below 4 GB), `first_be`, `last_be`, `tag[13:0]`, `ep`, `req_id`, `cpl_id`, `cpl_status`, `byte_count[12:0]`, `lower_addr[6:0]`, `bar` (RX), `seg_v` and `seg[7:0]` (Requester Segment of a received read: copy them into its completions, like the Tag). The core fills in its own Requester / Completer ID from the captured Bus and Device Number and adds OHC only when needed. Requests wait while Bus Master Enable is Clear.

**RX (core → application)**

| Signal | Width | Meaning |
|---|---|---|
| `app_rx_valid`, `app_rx_ready` | 1, 1 | Beat handshake |
| `app_rx_sop`, `app_rx_eop` | 1, 1 | First / last beat |
| `app_rx_hdr` | `tl_hdr_t` | Decoded header, with `bar` = 0 or 2 for memory requests |
| `app_rx_data` | 512 | Payload, as on TX; DW past the end of the payload read as 0 |
| `app_rx_np_ok` | 1 | Input: the application can take a memory read now. While low, Posted requests and completions still pass (§2.4) |

**Config / status / events:** `cfg_own_id`, `cfg_mse`, `cfg_bme`, `cfg_mps`, `cfg_mrrs`; what requests may use: `cfg_ext_tag_en`, `cfg_tag10_en`, `cfg_tag14_en`, `cfg_ro_en`, `cfg_ns_en`, `cfg_rcb128`; link and DL state; `tx_tlp_count`; pulses `ev_malformed`, `ev_ur`, `ev_msg`, `ev_rx_overflow`, `ev_prefix`, `ev_fc_err`, `ev_err_msg` (an error message was sent) and the M6 link events. The errors also go to AER and to the Root Complex as messages ([err_arch.md](err_arch.md)).

## 4. Transmit path (`p6_tl_tx`)

| Step | What happens |
|---|---|
| Header encode | `tl_hdr_t` → Header Base (3 or 4 DW) + OHC. OHC-A1 only when the byte enables differ from the implied ones (§2.2.5.2), OHC-A5 for completions when the status is not SC, Lower Address[1:0] ≠ 0, or the request came from another Segment (§2.2.1.2); OHC-C with the Requester Segment in Messages |
| Queues | P, NP and Cpl: header entries (encoded DW, sizes, data credits) and payload beats, stored whole before they can be chosen. Core completions (header + 1 DW) have their own queue |
| Ordering (§2.4.1, VC0, no RO/IDO use) | Each Posted entry carries the number of NP and Cpl entries queued before it. If as many have been sent, the next one is behind the oldest waiting Posted TLP and waits; otherwise it may go. So no NP or Cpl passes an older Posted request, and any number of Posted TLPs may pass blocked NP and Cpl |
| Arbiter | `p6_tl_arb`, round robin among heads allowed by ordering and by the credit gate; application and core completions take turns inside the Completion class |
| Credit gate | Shared Transmitter Gate, Equation 2-8, Field Size per Table 2-47 and the advertised scale; 0 at InitFC = infinite |
| Packer | Writes the TLP into the 59-DW TLP area, up to 16 DW per clock. Before a TLP that would be the 9th in a flit half, the rest of the half is left as NOPs. When nothing can be sent and the flit layer is waiting, the rest of the flit is NOPs. Two flit buffers: one being filled, one waiting for the flit layer |

## 5. Receive path (`p6_tl_rx`)

| Step | What happens |
|---|---|
| Input | Two-flit buffer; each TLP area is split in 2 clocks (32, 27 DW) |
| Split | For each DW: NOP (dropped), local prefix (dropped, flagged), first DW of a TLP (size from it, §2.2.1.2) or part of the TLP in progress, which may have started in an earlier flit. Posted TLPs get the numbers of NP and Cpl TLPs that arrived before them (ordering, as in §4) |
| Rings (`p6_tl_ring`) | One per class. The DW of each class are packed with a prefix count and written 32 per clock into 32 banks. Size = (headers + 3) × 8 DW + (data credits + 3) × 4 DW, rounded up to a power of 2 (the 3 is the credit-block slack, `refmodel/fc.py`) |
| Receiver overflow | Equation 2-14 per credit type; flagged on `ev_rx_overflow` (behaviour after it is undefined, §2.6.1.2) |
| Output order | Round robin (`p6_tl_arb`); a Non-Posted request or a completion leaves only after every older Posted TLP. Memory reads wait while `app_rx_np_ok` is low; config requests do not. Every Non-Posted request waits while the queue for the core's own completions (4 entries in `p6_tl_tx`) is full, so that Posted requests and completions are always taken, also when nothing can be sent (§2.4.1) |
| Checks and routing | §5.1. The header is decoded from the ring window, the TLP goes to the application, the config space (then a completion), a UR completion, or is dropped |
| Credit release | `p6_tl_fc_rx`, when a TLP has left its ring: 1 header credit and its data credits, released as the sender's 4-credit blocks. The new CREDITS_ALLOCATED values go out in UpdateFC |

### 5.1 Receive checks

| Check | Result | Spec |
|---|---|---|
| Reserved Type encoding | Posted: dropped, UR. Non-Posted: UR completion. FC Type CPL: dropped, Unexpected Completion | 2.2.1.2 |
| Payload larger than Max_Payload_Size Supported (512 bytes). Rx_MPS_Fixed is Set, so the Max_Payload_Size field limits only what we send | Malformed | 2.2.2, 7.5.3.3 |
| Memory request crossing a 4 KB boundary | Malformed | 2.2.7 |
| Byte enables: Length 1 with Last DW BE ≠ 0, or Length > 1 with a zero BE field | Malformed | 2.2.5 |
| Cfg request with Length ≠ 1 | Malformed | 2.2.7.2 |
| Request without the OHC its type requires (Cfg without OHC-A3) | UR | 2.2.1.2 |
| Memory request inside BAR4 | 1 or 2 DW: MSI-X registers of the core. Longer: UR | 7.7.2 |
| Completion that matches no outstanding read | Dropped. Error: Unexpected Completion | 2.3.2 |
| Memory request in D3Hot | UR | 5.3.1.4.1 |
| Memory request outside the BARs (whole request inside one BAR), or Memory Space Enable Clear | UR: Cpl with UR status for a read, dropped for a write (`ev_ur`) | 2.3.1 |
| Cfg Type 0 to a Function other than 0 | UR | 2.3.1 |
| Any other request type (I/O, AtomicOps, MRdLk, Cfg Type 1, DMWr, ...) | UR. The completion of a MRdLk is a CplLk; Byte Count of an AtomicOp is its operand size, of a MRdLk that of the read, of the others 4 | 2.3.1, 6.5.2, 2.2.9 |
| CplLk, CplDLk | Dropped. Error: Unexpected Completion (the core never sends a MRdLk) | 2.3.2 |
| Message: Unlock, PM_Active_State_Nak, PME_Turn_Off, Set_Slot_Power_Limit, the ignored messages, Vendor_Defined Type 1 | Taken (`ev_msg`) | 2.2.8, Table F-1 |
| Any other message, wrong routing, or routed by ID to a Function other than 0 | UR | 2.3.1 |
| Unlock, INTx, error, power management or slot power message with a TC other than 0 | Malformed | 2.2.8.1 to 2.2.8.5 |
| Poisoned memory write or completion | Passed to the application with `ep` set; the application must not write poisoned data. Error: Poisoned TLP Received | 2.7.2.1 |
| Poisoned Configuration Write | Not done, UR completion. Error: Poisoned TLP Received | 2.7.2.1 |
| Shared UpdateFC with another scale than InitFC | Values not used, Flow Control Protocol Error | 2.6.1 |

## 6. Configuration space (`p6_cfg`)

The registers are described in SystemRDL (`defs/regs/p6_cfg.rdl`) and generated with PeakRDL-regblock into `rtl/ctrl/cfg/gen/` (`make gen`; `make gen-check` fails if the generated files are out of date). `p6_cfg` wraps the generated block: one register access per Cfg request with its byte enables, BAR size masking, Bus / Device Number capture from Type 0 Configuration Writes, and the link-state and parameter values of the read-only fields.

| Offset | Structure | Contents in M7 |
|---|---|---|
| 00h–3Fh | Type 0 header | IDs (parameters), Command (MSE, BME, Parity Error Response, SERR# Enable, INTx Disable), Status (Capabilities List, error bits RW1C), Class Code, Header Type 00h, BAR0/1 = 64-bit prefetchable memory (2^`BAR0_BITS` bytes), BAR2 = 32-bit memory (2^`BAR2_BITS` bytes), BAR4 = 32-bit memory, 4 KB, for the MSI-X structures, BAR3, BAR5 and Expansion ROM not implemented, Capabilities Pointer 40h, Interrupt Pin 1 (INTA) |
| 40h | Power Management Capability | Version 011b, D0 / D3hot only, No_Soft_Reset = 1, PowerState field: writes of D1 / D2 are discarded (§7.5.2.2). PME from D0 and D3hot. See [pm_arch.md](pm_arch.md) |
| 50h | PCI Express Capability | Version 2, Endpoint, Flit Mode Supported; Device Capabilities (MPS 512 B, Rx_MPS_Fixed, Extended Tag, Role-Based Error Reporting); Device Control / Status (MPS, MRRS, Extended Tag Enable, error enables and status); Link Capabilities / Status (Max Link Speed 64 GT/s, current speed, width); Device Capabilities 2 (10-bit tags, Completion Timeout Disable); Device Control 2 (10-Bit Tag Requester Enable, Completion Timeout Disable); Link Capabilities 2 (2.5, 32, 64 GT/s); Link Control 2 (Target Link Speed 64 GT/s, not used by the LTSSM yet); Link Status 2 (Flit Mode Status) |
| 90h, B0h | MSI, MSI-X | [err_arch.md](err_arch.md) §7 |
| 100h | Advanced Error Reporting | [err_arch.md](err_arch.md) §5 |
| 160h–24Fh and later | Secondary PCI Express, Physical Layer 32 / 64 GT/s, Flit Logging, Device 3, Lane Margining | [err_arch.md](err_arch.md) §8 |

## 7. Verification

| Test | Level | Shows |
|---|---|---|
| `test_fc` | Python model | Shared credits in blocks of 4: sender and receiver stay in step over wrap-around, the buffer never holds more than advertised + 3, no deadlock; the "release after 4" deadlock is shown |
| `test_completer` | VIP | Completer rules: Byte Count, Lower Address, RCB / MPS splitting, data reassembly |
| `test_tl_vip` | VIP ↔ VIP | The VIP Root Complex enumerates the VIP Endpoint model and runs random reads and writes over the full VIP link, x1 / x4 / x16; small credits with a slow receiver; UR cases; the order each VIP TL put TLPs on the wire is checked against §2.4.1; a directed test blocks a Posted write on credits (a read and a completion must wait) and a read on credits (a write must pass) |
| `test_cfg` | RTL `p6_cfg` | Golden values written from §7.5 (not from the RDL): reset value of every DW of the 4 KB space, RW / RO / RW1C bits with every byte enable, BAR size masks, PowerState D1 / D2 discarded, status inputs, control outputs, Bus / Device Number capture |
| `test_tl_fc` | RTL `p6_tl_fc_tx` | Gate output of all three classes compared with `refmodel.fc.SharedTx` every clock: scales 01b / 10b / 11b, infinite types, UpdateFC, Optimized_Update_FC, wrap-around; illegal InitFC and an UpdateFC with the wrong scale flagged |
| `test_tl_tx` | RTL `p6_tl_tx` | Random application TLPs (8-, 10-, 14-bit Tags, 4 KB reads) and core completions: each TLP byte for byte as the Python builders make it, NOP rule, ≤ 8 TLPs per flit half, ordering, credits never exceeded (finite and infinite); one run with a reset in the middle of traffic, one with only 3-DW TLPs back to back (the 8-per-half rule acts in both halves) |
| `test_tl_tx_bme` | RTL `p6_tl_tx` | Bus Master Enable cleared at every beat of a write: the write ends, completions still go, new requests wait |
| `test_tl_overtake` | RTL `p6_tl_rx`, `p6_tl_tx` | A read or completion waits (application, credits) while 1 to 600 Posted TLPs pass it; it must still go afterwards. A completion of the core gets its turn while the application sends completions without a pause |
| `test_tl_rx` | RTL `p6_tl_rx` | Dense random TLP streams packed by the Python model, with small credits so the rings wrap: every TLP to the right place with the right fields and payload, config requests and core completions, exact malformed / UR / message / prefix event counts, one error record per bad TLP with its header, every message rule, every Reserved Type and every unsupported request type, poisoned TLPs, ordering, all credits back at the end; a second test resets the block in the middle of traffic |
| `test_core` | RTL `p6_core` ↔ VIP over PIPE | **First light:** enumeration (IDs, capability walk, PCI Express Capability, BAR sizing and assignment, MSE / BME), then random reads and writes to both BARs with a clean scoreboard (1,000 at x4 and x16, 300 at x1); error case (UR completions, malformed write dropped, traffic fine after); flit CRC errors both ways (Nak and replay under the TLP traffic); back-pressure case (slow application, small credits on both sides). M8: three Recoveries (VIP, DUT, VIP) during 1,000 random reads and writes, nothing lost and no credit error; Hot Reset from the Root Port after traffic: in Hot Reset MSE, BME, Bus / Device Number, LinkUp and DL_Up are 0, then the Link trains again, the Root Complex enumerates again (same BARs) and a new random read / write run is checked. The same reads and writes after training to 32 and 64 GT/s with equalization: CRC errors both ways (x4), and first bit errors at 1e-4 with bursts at 64 GT/s (x4, x16) |

The TL block tests and the core tests are built with `P6_CHECKS` defined and `--assert`, so the assertions below run on every simulated clock. The formal jobs define `P6_CHECKS` and `FORMAL`. (`FORMAL` alone is not used in these simulations: it would also turn on formal-only blocks of other modules, such as the async FIFO's multi-clock assumptions.)

### 7.1 Assertions (in the RTL under `` `ifdef P6_CHECKS ``)

| Block | Checks every clock |
|---|---|
| `p6_tl_tx` | Offered TLP area stable until taken; no queue push when full or pop when empty; a TLP is chosen only with credits and when ordering allows; flit position and TLPs per half in range |
| `p6_tl_rx` | Application, config and core-completion outputs stable until taken; input buffer never overflows; rings never overflow, pops never exceed the level; one output at a time |
| `p6_tl_fc_tx`, `p6_tl_fc_rx`, `p6_tl_arb`, `p6_tl_ring` | The proven properties of §7.2 (their environment assumptions are checked as assertions in simulation) |

### 7.2 Formal proofs (`make formal`)

| Job | Proves | Result |
|---|---|---|
| `p6_tl_arb` | One grant at a time, only to a request, a request is always served, a requesting class waits at most N − 1 grants | k-induction |
| `p6_tl_fc_tx` | Consumed never passes the limit (Equation 2-8), consumed = all charges modulo the Field Size, charges are whole blocks of 4, infinite types never count; for every scale; the gate opens exactly when the credits are there, for the TLP at the head and for the largest one; the limit is the value last received for its type; a wrong scale is reported and changes nothing | k-induction |
| `p6_tl_fc_rx` | Released credits are whole blocks of 4, released − freed = the unused part of the last block (0..3), CREDITS_ALLOCATED = advertised + released modulo the Field Size; Receiver Overflow is reported exactly when more credits arrive than the sender had | k-induction |
| `p6_tl_ring` | Level never above the depth; a DW written at any position is in memory and at its place in the read window, unchanged, until popped (32 entries, 2-bit data, 16 DW written and 8 read per clock, half the real size: every data bit and bank is handled alike) | k-induction |
| `p6_tl_order` | `p6_tl_tx`, `p6_tl_rx`: a waiting Non-Posted request or Completion leaves only when no older Posted TLP waits, and is not held back when none does, for any number of Posted TLPs that pass it (one entry followed, 4 entries per class; in `p6_tl_rx` the rings are cut away: that their head is the oldest TLP is assumed) | k-induction |
| `p6_tl_rx_accept` | Output of `p6_tl_rx`: a Posted Request, or a Completion that ordering allows, is taken after at most two other TLPs; it never waits until a completion of the core can be sent; each TLP ends (rings, parser and credit counters cut away) | k-induction |
| `p6_tl_cpl_track` | One entry of the 256, chosen freely: a read stays until its last byte, an error status or a timeout, and ends once; the bytes add up; a completion counts only for a read that is out; the timeout comes after 44 turns of the 1 ms counter and always comes | k-induction |

## 8. Gaps

| Gap | Why / plan |
|---|---|
| Merged credits (Table 3-2 rows 5–8) and dedicated credits not used | P2; flagged on `ev_fc_err` |
| TX packs one TLP segment, at most 16 DW, per clock, and the application interface is 16 DW wide. x16 at 64 GT/s needs 30 DW per clock, so about half of the flit is NOPs | Kept at 16 DW for now (project decision); full rate needs a wider application interface. Receive keeps up with the line |
| Receive rings are flip-flops (`p6_core` about 1.8M cells) | SRAM macros when a target library is chosen ([integration guide](../INTEGRATION_GUIDE.md) §8) |
| `p6_tl_tx` and `p6_tl_rx` as a whole are not formally proven | Large packer / parser datapaths: dense random simulation with the §7.1 assertions instead (DoD §5) |
