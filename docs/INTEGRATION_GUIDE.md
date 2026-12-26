# Integration guide

How to put the Endpoint controller `p6_core` into a chip or an FPGA design: files, parameters, clocks, resets, connections and what the logic around it must do. How to work with it once it runs is in the [user guide](USER_GUIDE.md).

## 1. What you get

| Item | Value |
|---|---|
| Function | PCI Express 6.0 Endpoint, one Function, Transaction Layer to PIPE |
| Link | x1 to x16 (`NUM_LANES` 1, 2, 4, 8, 16); 2.5, 32 and 64 GT/s; Flit Mode only |
| PHY interface | PIPE 7.1, SerDes architecture, PCLK as PHY input, 80 bits per Lane ([phy_arch.md](design/phy_arch.md) §4 to §6) |
| Application interface | 512-bit TLP stream each way with decoded headers ([tl_arch.md](design/tl_arch.md) §3) |
| Top module | `p6_core` |
| File list | `rtl/ctrl/top/p6_core.f` (paths from the repository root; `-f` lines include other lists; packages first) |
| Language | SystemVerilog, checked with Verilator, Verible and Yosys (slang) |

Not included: the PHY, the PCLK generator, RAM macros, DFT, and the application.

## 2. Parameters

| Parameter | Default | Meaning | When to change it |
|---|---|---|---|
| `NUM_LANES` | 4 | Lanes of the Port | Your Link width |
| `LANE_REVERSAL` | 1 | Lane reversal supported | 0 saves the multiplexers |
| `FAST_SIM` | 0 | Short LTSSM, L0p and timeout times | 1 in simulation only, **never in hardware** |
| `EQ_CTRL` | 01b | 01b: equalize at 32 and 64 GT/s. 10b: No Equalization Needed | 10b only when both ends work without it |
| `PRECODE` | 00b | Ask the partner for precoding at {64, 32} GT/s | When the receiver of your PHY has a DFE with long bursts |
| `RETRY_DEPTH` | 16 | Flits in the TX Retry Buffer | See §8 |
| `RX_RETRY_DEPTH` | 16 | Flits in the RX Retry Buffer | See §8 |
| `REPLAY_TIMEOUT` | 1500 | Flits without an Ack before a replay | Keep (§4.2.3.4.2.1) |
| `P_HDR`, `P_DATA`, `NP_HDR`, `NP_DATA`, `CPL_HDR`, `CPL_DATA` | 32, 128, 32, 4, 32, 128 | Shared credits advertised; headers of 1 TLP, data of 4 DW. The receive buffers follow | More for long round trips |
| `VENDOR_ID`, `DEVICE_ID`, `SUBSYS_VID`, `SUBSYS_ID`, `REVISION_ID`, `CLASS_CODE` | 1234h, 0006h, the same two, 01h, FF0000h | Identity | Always: the Vendor IDs come from the PCI-SIG |
| `BAR0_BITS`, `BAR2_BITS` | 20, 12 | Size of BAR0 (64-bit, prefetchable) and BAR2 (32-bit): 2^n bytes | Your address space |
| `NUM_IRQ` | 16 | Interrupt sources, and vectors of MSI and MSI-X | 1, 2, 4, 8, 16 or 32 |

Values that are fixed in `defs/regs/p6_cfg.rdl` and must be checked for a product (then run `make gen`):

| Register field | Now | Set it to |
|---|---|---|
| Endpoint L0s / L1 Acceptable Latency (Device Capabilities) | 0 | What the application can wait |
| L1 Exit Latency (Link Capabilities), L0p Exit Latency (Device 3) | 8 to 16 µs, 2 to 4 µs | The time your PHY needs |
| Slot Clock Configuration (Link Status) | 0 | 1 when the reference clock comes from the slot |

## 3. Clocks

| Clock | Frequency | Used for |
|---|---|---|
| `pclk` | 62.5 MHz at 2.5 GT/s, 500 MHz at 32 GT/s, 1 GHz at 64 GT/s | Everything, also the application interface |
| `rx_clk[l]` | Recovered clock of each Lane, same nominal rate as `pclk` | Only the write side of the elastic buffer |

The PCLK generator is outside. It follows this handshake (PIPE "PCLK as PHY input"):

| Step | Signal |
|---|---|
| 1 | `pclk_sel` changes to a new PCLK Rate code |
| 2 | The generator changes the frequency without a short pulse |
| 3 | `pclk_cur` takes the value of `pclk_sel`, synchronous to `pclk` |

The application interface runs on `pclk`, so its clock changes with the Link rate. An application with a clock of its own needs an asynchronous FIFO on each stream (`p6_fifo_async` can be used).

**Clock crossings.** All of them are in `p6_rx_lane`: one `p6_fifo_async` (Gray-coded pointers) for each Lane. Constraints:

| Path | Constraint |
|---|---|
| Gray pointers of `p6_fifo_async` between `rx_clk` and `pclk` | Maximum delay of one cycle of the faster clock, data path only; no more skew than that between the bits |
| Memory of `p6_fifo_async`, read side | Same maximum delay |
| Inputs of `p6_sync_2ff` | False path; keep the two flip-flops together |
| `rx_elec_idle`, `phy_status` before the first PCLK | See phy_arch.md §4: asynchronous signals pass a `p6_sync_2ff` |

## 4. Resets

| Item | Rule |
|---|---|
| `rst_n` | Fundamental Reset, active low. Assert at any time; release synchronously to `pclk` (use `p6_rst_sync`). It resets everything, sticky registers too |
| `pclk` during reset | Must run for at least a few cycles before the release |
| PERST# | Drives `rst_n` through `p6_rst_sync` |
| Time | The Port enters Detect within microseconds after `rst_n`, once the PHY has released `phy_status` (the limit is 100 ms, §6.6.1) |
| `reset_n` (output) | Reset of the PHY: low for the first PCLK cycles after `rst_n` |
| Hot Reset, DL_Down | The core resets its Transaction Layer and registers by itself, except the sticky ones. `hot_reset` and `link_up` = 0 tell the application to do the same |

Rule for the application: when `link_up` is 0, drop everything in flight. Tags are free again, no completion comes for older reads, and none may be sent for older requests.

## 5. PIPE connections

| Core | PHY | Note |
|---|---|---|
| `tx_data`, `rx_data` | 80 bits per Lane | 10 bits per symbol; at 32 and 64 GT/s only the low 8 bits of each symbol position are used (phy_arch.md §5) |
| `tx_elec_idle[4*l+:4]` | TxElecIdle | One bit for each 16 bits of data |
| `power_down` | PowerDown | P0 and P1 are used. L2 also uses P1: PCLK must keep running |
| `rate`, `pclk_rate`, `width` | Rate, PCLK Rate, Width | Change together; `width` is constant |
| `pclk_change_ok`, `pclk_change_ack` | PclkChangeOk, PclkChangeAck | Rate change handshake |
| `m2p_message_bus`, `p2m_message_bus` | Message bus, 8 bits per Lane | Presets, FS and LF, RxEqEval and the figure of merit, precoding |

The PHY must train its receiver by itself after `rx_standby` drops, and must report the same FS, LF and preset table on every Lane.

## 6. Application: what it must do

The core checks received TLPs, but it trusts the application on the transmit side. These are duties of the application; the spec sections say why.

| Duty | Rule | Spec |
|---|---|---|
| Payload size | At most `cfg_mps` (128 << value) bytes in each write and completion | 2.2.2 |
| Read size | At most `cfg_mrrs` (128 << value) bytes | 7.5.3.4 |
| 4 KB | No request may cross a 4 KB address boundary | 2.2.7 |
| Tags | Unique among the reads in flight. `cfg_ext_tag_en` = 0: 0 to 31; 1: 0 to 255. `cfg_tag10_en` = 1: also 256 to 1023. `cfg_tag14_en` = 1: also 256 to 16383, with Tag[13:8] ≠ 0 | 2.2.6.2 |
| Completions for reads | One or more CplD for each read, in address order; split only at multiples of the Read Completion Boundary (64 bytes) and with at most `cfg_mps` bytes in each; right Byte Count and Lower Address. Copy `tag`, `req_id`, `tc`, `attr`, `seg_v` and `seg` from the request | 2.3.1.1 |
| A read it cannot serve | One Cpl with status UR or CA | 2.3.1 |
| Received write | Take it within 10 µs. Do not write poisoned data (`ep` = 1) | 2.3.1, 2.7.2.1 |
| Memory reads it cannot take now | `app_rx_np_ok` = 0. Keep `app_rx_ready` able to go high, so writes and completions still pass | 2.4.1 |
| No dependence between streams | `app_rx_ready` for writes and completions must not wait for `app_tx_ready` | 2.4.1 |
| Data of a read that timed out | Throw it away when `app_cpl_tmo` names its Tag | 2.8 |
| Attributes | `attr[0]` No Snoop only with `cfg_ns_en` = 1, `attr[1]` Relaxed Ordering only with `cfg_ro_en` = 1. The core sends what `attr` says | 2.2.6.4, 2.2.6.5 |
| Bus Master Enable = 0, D3Hot | `app_tx_ready` stays 0 for a new request (`cfg_bme` = 0 or `pm_d3` = 1); a request whose first beat was taken can be finished. A waiting request also blocks what is behind it on `app_tx`, so do not offer one then: completions must still go out (§7.5.1.1.3 stops requests only). A request that is waiting may be taken back as long as its first beat was not taken | 5.3.1.4.1 |
| Before L2 | Be ready for loss of power when the core sends PME_TO_Ack (`pm_d3` = 1 before it) | 5.3.2.3 |
| Interrupts | Hold `app_irq[n]` high until software has served the source | 6.1.4 |
| Software-readable data | No secrets of the last use after a reset | 6.6.1 |

## 7. Unused inputs

| Input | Tie to |
|---|---|
| `app_irq` | 0 |
| `app_pme` | 0 |
| `app_l0p_req`, `app_l0p_wl`, `app_l0p_prio` | 0. Software can still change the width |
| `app_l0p_nak` | 0 (1: this Port never agrees to fewer Lanes, except for priority requests) |
| `retrain_req` | 0 |
| `speed_req` | 1: go to the highest common rate; 0: stay at 2.5 GT/s until the Root Port starts the change |
| `app_rx_np_ok` | 1 |

## 8. Size and memories

Yosys, generic gates, x4, default parameters (`make syn`, `build/syn/*.stat`):

| Unit | Cells |
|---|---|
| `p6_core` | 1,836,000 |
| of which `p6_link` (MAC, flit layer, DLL) | 670,000 |
| of which `p6_mac` | 375,000 |

There is no timing number yet: a run with a real cell library is planned after v1.0.

All buffers are written as flip-flop arrays. For silicon, replace the large ones with RAM macros:

| Buffer | Module | Size (default) | Ports |
|---|---|---|---|
| TX Retry Buffer | `p6_flit_link` | `RETRY_DEPTH` × 236 bytes | 1 write, 1 read |
| RX Retry Buffer | `p6_flit_rx_buf` | `RX_RETRY_DEPTH` × 236 bytes | 1 write, 1 read |
| Receive rings | `p6_tl_ring`, three of them | (headers + 3) × 8 DW + (data credits + 3) × 4 DW, rounded up to a power of 2 | 32 banks, 32 DW in, a window of DW out |
| Transmit queues | `p6_tl_tx` | Header and payload queues per class | 1 write, 1 read |

A Link is only as fast as its retry buffer allows: at x16 and 64 GT/s about 256 flits are in flight, so `RETRY_DEPTH` = 256 is needed for the full rate. With less the core is correct but waits for Acks. The 512-bit application interface carries about half of x16 at 64 GT/s; up to x8 it is not the limit.

## 9. Checks after integration

| # | Check | How |
|---|---|---|
| 1 | Lint of your top with the core | Your lint tool; `make lint` shows the expected result for the core alone |
| 2 | The assertions in the RTL | Define `P6_CHECKS` in simulation (not in synthesis) |
| 3 | Link up and enumeration | `dv/test/core/test_core.py`, case `x4_enum_rw`, with your top in place of `p6_core` |
| 4 | Each rate your product uses | Cases `x4_32g_crc`, `x4_64g_crc`, `x4_64g_fber` |
| 5 | PIPE rules | `PipeMonitor` of the VIP on your PIPE signals ([vip_arch.md](design/vip_arch.md)) |
| 6 | Clock crossings | Your CDC tool: only the crossings of §3 |
| 7 | `FAST_SIM` = 0 | In the synthesis scripts |
