// Firmware of the PHY CPU: one endless loop that serves the Lanes (docs/design/phy_seq.md).
#include "hal/hal.h"
#include "seq/phy_fw.h"

#ifndef PHY_LANES
#define PHY_LANES 16
#endif

static struct phy_fw lanes[PHY_LANES];

int main(void)
{
    for (unsigned l = 0; l < PHY_LANES; l++)
        phy_fw_init(&lanes[l], l);
    for (;;) {
        uint32_t ns = phy_fw_poll(lanes, PHY_LANES);
        if (ns)
            hal_sleep_ns(ns);
    }
}
