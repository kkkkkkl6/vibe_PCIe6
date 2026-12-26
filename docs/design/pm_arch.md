# Power management (M10)

How the Endpoint puts the Link into L1 and L2, changes the Link width inside L0 (L0p), what it does in D3Hot, and how it sends power management events (PME). Errors and interrupts are in [err_arch.md](err_arch.md), the LTSSM in [mac_arch.md](mac_arch.md).

## 1. Structure

| Block | File | Job | Spec |
|---|---|---|---|
| `p6_pm` | `rtl/ctrl/pm/p6_pm.sv` | Decides when to leave L0, runs the negotiation with DLLPs, blocks new TLPs, sends PM_PME and PME_TO_Ack | 5.2, 5.3, 5.4.1.3 |
| `p6_l0p` | `rtl/ctrl/mac/p6_l0p.sv` | L0p: negotiation with Link Management DLLPs, training of the Lanes that come back | 4.2.6.7 |
| `p6_tx32`, `p6_tx64` | `rtl/ctrl/mac/` | L0p: Lanes leave and join the Data Stream at an Ordered Set slot | 4.2.3.4.5, 4.2.6.7 |
| `p6_rx_deskew` | `rtl/ctrl/mac/p6_rx_deskew.sv` | L0p: the receive side of the same | 4.2.3.2 |
| `p6_ltssm` | `rtl/ctrl/mac/p6_ltssm.sv` | States L1 and L2 | 4.2.7.5, 4.2.7.7, 4.2.7.8 |
| `p6_cfg` | `rtl/ctrl/cfg/p6_cfg.sv` | PowerState, PME_En, PME_Status, ASPM Control | 7.5.2, 7.5.3.7 |
| `p6_tl_rx` | `rtl/ctrl/tl/p6_tl_rx.sv` | D3Hot: only Configuration Requests and Messages are taken | 5.3.1.4.1 |

## 2. Build order

| Stage | Content | State |
|---|---|---|
| 10.1 | L1 by ASPM and by D3Hot | done |
| 10.2 | D3Hot rules, PME, PME_Turn_Off, L2/L3 Ready | done |
| 10.3 | L0p: Link width changes inside L0, at 32 and 64 GT/s | done |

## 3. Entry to L1 and L2

| Step | `p6_pm` state | What happens |
|---|---|---|
| 1 | `S_ACT` | A reason is there (table below), nothing waits, every flit is acknowledged |
| 2 | `S_BLK` | No new TLP goes to the flit layer. Wait for credits for the largest TLP of every type |
| 3 | `S_REQ` | Request DLLP in three of four flits, an UpdateFC in the fourth, until PM_Request_Ack |
| 4 | `S_ENT` | The LTSSM ends the Data Stream with an EIOS at its next Ordered Set slot and waits for the partner's EIOS |
| 5 | `S_LOW` | LTSSM in L1 or L2, PowerDown = P1 |

| Reason | DLLP | Condition | Goes to |
|---|---|---|---|
| ASPM | PM_Active_State_Request_L1 | ASPM Control bit 1; nothing sent for 4 µs (`T_ASPM`, our choice) | L1 |
| PCI-PM | PM_Enter_L1 | PowerState = D3Hot, no PM_PME waiting to be served | L1 |
| PME_Turn_Off | PM_Enter_L23 | PME_TO_Ack sent and acknowledged | L2 |

| Case | Behaviour | Spec |
|---|---|---|
| A TLP shows up before the first request | The negotiation is dropped, the TLP goes | our choice |
| A TLP shows up after it | Waits until the Link was in L1, then wakes it up | 5.4.1.3.1 |
| Recovery interrupts the negotiation | It starts again with the request DLLPs | 5.2 |
| PM_Active_State_Nak | Back to normal; next request after 10 µs in L0. Also when the Nak is seen after Recovery started | 5.4.1.3.1 |
| An EIOS that was not agreed | Recovery (L0s is not supported) | 4.2.7.5 |

## 4. Exit

| From | Reason | Way |
|---|---|---|
| L1 | A TLP or message to send, or an exit from Electrical Idle on any configured Lane; not before 64 ns | P0, then Recovery at the same rate |
| L2 | An exit from Electrical Idle on any configured Lane | Detect, LinkUp = 0 |

`RxElecIdle` is used directly in L1 and L2, because `RxValid` is 0 in P1. A Lane that is still active 1 µs after the entry counts as an exit too: the partner came back before our receiver saw the idle time.

## 5. D3Hot and PME

| Item | Choice | Spec |
|---|---|---|
| D-states | D0 and D3Hot; No_Soft_Reset = 1, so all registers are kept | 5.3.1.4.1 |
| Received memory requests in D3Hot | Unsupported Request | 5.3.1.4.1 |
| Application in D3Hot | `app_tx_ready` = 0 at the start of a TLP, interrupts wait. `pm_d3` tells the application | 5.3.1.4.1 |
| PME_Support | D0 and D3Hot. Event input: `app_pme` (pulse), sets PME_Status | 7.5.2.1 |
| PM_PME | With PME_En. Sent again after 100 ms until software clears PME_Status; the Link stays in L0 for that time | 5.3.3.3 |
| PME_Turn_Off | PM_PME is blocked, PME_TO_Ack goes out, then L2/L3 Ready | 5.3.3.4 |

## 6. L0p

| Step | Fewer Lanes | More Lanes |
|---|---|---|
| Request | L0p Request DLLP with the width, answered with Ack or Nak | the same |
| Transmitter | In the next Ordered Set slot: EIOS on the Lanes that go away, SKP on the others | EIEOS, TS1, TS2 on the idle Lanes while flits go on; an SDS right before a slot, then a SKP on all Lanes |
| Receiver | Goes on with the Lanes that had a SKP | Stores the new Lanes from their first Data Stream word on and joins all of them at that slot |
| Who starts | Both ends by themselves after the Ack | The end that asked; the other one when it sees the Lanes leave Electrical Idle |

| Rule | Choice | Spec |
|---|---|---|
| L0p Capability | Bit 6 of symbol 4 in the TS2 of Configuration.Complete, both ways | 4.2.7.3.5 |
| Who can ask | Software (Target Link Width), the application (`app_l0p_req`), the partner | 7.7.9.3 |
| Refused with a Nak | Everything with L0p Enable = 0; fewer Lanes without priority while `app_l0p_nak` = 1 | 4.2.6.7 |
| Hardware Autonomous Width Disable | Nothing narrower is asked for; a narrower Link goes back to the configured width at once | 4.2.6.7 |
| No answer | Asked again after 2 µs, three requests at most. An EIOS on just the right Lanes counts as the Ack | 4.2.6.7 |
| Both ask at once | Priority wins; both with priority: the lower width; none: the higher width; the same: the Downstream Port | 4.2.6.7 |
| The Lanes do not train | Recovery after 24 ms | 4.2.6.7 |
| EIOS on other Lanes than agreed | Recovery | 4.2.3.2 |
| A Lane that comes back waits for the others until its FIFO is full (more skew than allowed) | Recovery | our choice |
| Recovery | Always with the configured width | 4.2.6.7 |
| L1 or L2 is being entered | No width change is started or answered: the partner asks again after L1. The Link leaves L1 with the configured width | our choice |
| Present width | `link_width` and Negotiated Link Width | 7.7.9.4 |

The Lane receivers count Data Blocks (32 GT/s) or words (64 GT/s) to the next slot, not flits, because the length of a flit on a Lane changes with the width.

## 7. Verification

| Test | Shows |
|---|---|
| `test_pm` | `p6_pm` with a flit layer, LTSSM and Downstream Port played at random speeds, at each PCLK rate: blocking, retry buffer and credits before the request, Nak timer, interruptions, PME timer, L2 |
| `test_ltssm_low` | L1 and L2 at 2.5 and 64 GT/s: both EIOS, minimum stay, each exit, an EIOS that was not agreed |
| `test_rx_align` | EIOS found at each bit position, both polarities, with one damaged IDL |
| `test_core`, cases `x4_pm`, `x4_32g_pm`, `x4_64g_pm` (`pm_case.py`) | Over the link: reads and writes of both sides with pauses, L1 in between, every read checked; TLPs that show up during a negotiation; D3Hot; PME; PME_Turn_Off, L2 and a new enumeration |
| `test_link_dll`, cases `*_l0p` | Link core with the VIP at 32 and 64 GT/s, both port types, x4 and x16: 10 to 14 width changes each, asked for by either end or both at once, while flits go both ways; every flit once and in order, no Recovery, no Nak. `x4_32g_l0p`, `x4_64g_l0p` also: lost DLLPs, priority, reserved values, wrong Lanes, no training, Recovery at a smaller width |
| `test_core`, case `x4_64g_l0p` | Requests of software, application and Root Port under traffic; Hardware Autonomous Width Disable; L0p Enable; L1 from x1; an L0p Request that arrives just when L1 is being entered |
| `test_tx_l0p` | `p6_tx32` and `p6_tx64` alone, 4 Lanes: 14 random width changes per run, training over up to 6 Ordered Set slots. Every Lane is decoded: complete EIEOSQ, at most 32 TS between them, SDS right before a SKP, idle Lanes idle, every flit striped over the present width |
| `test_l0p_nego` | `p6_l0p` alone, both port types, DLLP by DLLP: every race of two requests (widths, priorities), Ack / Nak / no answer, answers for another width, 2 µs repetition and three tries, 1 µs between changes, an EIOS as the Ack, reserved values, who starts the training |
| `test_l0p` | The VIP against itself, x2 to x16 |
| `dv/formal/p6_l0p.sby` | Lanes change only after an agreement, one direction at a time; the end that did not ask waits for the other one's signal; at least 16 TS2 before the SDS; a request in the idle state is always answered, Ack or Nak by the rules of §4.2.6.7; two requests at once: the winner of §4.2.6.7; own requests end with `ack_o`; the training of lanes ends after 24 ms at the latest |
| `dv/formal/p6_rx_deskew.sby`, task `l0p` | 4 Lanes: the Lanes in use are always logical 0 to width − 1; a Lane joins with its first Data Stream word; no word of it is lost without an error |
| `dv/formal/p6_tx32.sby`, `p6_tx64.sby` | Unit sequencing with width changes |
| `dv/formal/p6_pm.sby` | New TLPs are blocked during a negotiation; L1 and L2 only after the acknowledged request; L2 only after PME_TO_Ack; a negotiation starts exactly when one is due, with the DLLP of its level; ASPM L1 is not asked for again within 10 µs of a Nak; a TLP or message wakes L1, never L2 |
| `dv/vip/link/pm.py` | The Downstream Port. Reports a new Payload Flit during a negotiation, a request that software did not allow, and one too soon after a Nak |

## 8. Gaps

| Gap | Plan |
|---|---|
| L0p at 2.5 GT/s | Every request is ignored or refused there, also one with priority, which §4.2.6.7 does not allow. Not planned: the Link runs at 2.5 GT/s only during bring-up |
| L1 PM Substates (L1.1, L1.2) | Later (needs the deep power management signals of PIPE) |
| L2 uses P1, not P2: PCLK keeps running | P2 needs an auxiliary clock |
| WAKE# and Beacon, PME from D3Cold | Not planned: needs auxiliary power |
| A Downstream Port has no power management controller | The core is an Endpoint. The LTSSM supports L1 and L2 for both port types |
| The PME service timeout is tested over the link at 2.5 GT/s only | Block test at all rates |
