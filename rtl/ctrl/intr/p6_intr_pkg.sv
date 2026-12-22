// Interrupt registers of the configuration space, as p6_intr reads them (§7.7.1, §7.7.2, §7.5.1.1.3).
package p6_intr_pkg;

  typedef struct packed {
    logic        intx_dis;    // Command: Interrupt Disable
    logic        bme;         // Command: Bus Master Enable (MSI and MSI-X are memory writes)
    logic        msi_en;
    logic [2:0]  msi_mme;     // Multiple Message Enable: 2^n vectors allocated
    logic [63:0] msi_addr;    // [1:0] = 0
    logic [15:0] msi_data;
    logic [31:0] msi_mask;
    logic        msix_en;
    logic        msix_fmask;  // Function Mask
  } intr_regs_t;

endpackage
