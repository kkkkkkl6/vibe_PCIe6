// VIP self-test top: one PIPE interface (SerDes architecture, PIPE 7.1, see docs/design/phy_arch.md §5)
// between a MAC and a PHY. In M4 both sides are driven from Python: the MAC side by a VIP link
// partner (stand-in for the controller), the PHY side by the VIP PIPE PHY agent. In M5 the RTL
// controller takes the MAC side. All signals are top-level inputs so cocotb can drive them.
module tb_vip_pipe #(
    parameter int unsigned NUM_LANES = 1
) (
    // clocks
    input logic                      pclk,
    // MAC -> PHY (command)
    input logic                      reset_n,
    input logic [               3:0] power_down,
    input logic [               3:0] rate,
    input logic [               2:0] width,
    input logic [               4:0] pclk_rate,
    input logic                      tx_detect_rx,
    input logic [ 4*NUM_LANES-1 : 0] tx_elec_idle,    // 1 bit per 2 symbols at 2.5 GT/s
    input logic [80*NUM_LANES-1 : 0] tx_data,
    input logic [   NUM_LANES-1 : 0] tx_data_valid,
    input logic [   NUM_LANES-1 : 0] rx_standby,
    input logic                      pclk_change_ack,
    input logic [ 8*NUM_LANES-1 : 0] m2p_message_bus,
    // PHY -> MAC (status)
    input logic                      phy_status,
    input logic [80*NUM_LANES-1 : 0] rx_data,
    input logic [   NUM_LANES-1 : 0] rx_clk,
    input logic [   NUM_LANES-1 : 0] rx_valid,
    input logic [   NUM_LANES-1 : 0] rx_elec_idle,
    input logic [ 3*NUM_LANES-1 : 0] rx_status,
    input logic                      pclk_change_ok,
    input logic [ 8*NUM_LANES-1 : 0] p2m_message_bus
);

  // Cycle counter, handy as a time base in waveforms.
  logic [31:0] cycle_q;
  always_ff @(posedge pclk) cycle_q <= cycle_q + 32'd1;

  // verilator lint_off UNUSEDSIGNAL
  // The PIPE signals are only observed from Python in M4.
  logic unused;
  assign unused = ^{reset_n, power_down, rate, width, pclk_rate, tx_detect_rx, tx_elec_idle, tx_data, tx_data_valid,
                    rx_standby, phy_status, rx_data, rx_clk, rx_valid, rx_elec_idle, rx_status, pclk_change_ok,
                    pclk_change_ack, m2p_message_bus, p2m_message_bus, cycle_q};
  // verilator lint_on UNUSEDSIGNAL

endmodule
