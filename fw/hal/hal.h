// Access to the hardware: Lane registers and time. The target version is in hal/target.c, the test version in test/.
#ifndef HAL_H
#define HAL_H

#include <stddef.h>
#include <stdint.h>
#include "gen/phy_csr.h"

uint32_t hal_read(unsigned lane, uint32_t offset);
void hal_write(unsigned lane, uint32_t offset, uint32_t value);
uint32_t hal_now_ns(void);              // wraps after 4.29 s: compare differences only
void hal_sleep_ns(uint32_t ns);

#define REG(name) ((uint32_t)offsetof(phy_csr_t, name))

// Field of a register value: GET(v, PIPE_STATUS, RATE); FIELD(PIPE_FOM, SEQ, 3): a value in its place
#define MASK(reg, field) ((uint32_t)PHY_CSR__##reg##__##field##_bm)
#define GET(v, reg, field) (((v) & MASK(reg, field)) >> PHY_CSR__##reg##__##field##_bp)
#define FIELD(reg, field, v) (((uint32_t)(v) << PHY_CSR__##reg##__##field##_bp) & MASK(reg, field))

#endif
