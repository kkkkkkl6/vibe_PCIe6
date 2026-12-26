// Host build of the firmware for tests: the hardware access functions call back into Python (dv/phy/firmware_c.py).
// Each thread has its own callbacks, so that two PHYs can run in one simulation.
#include <stdlib.h>

#include "../hal/hal.h"
#include "../seq/phy_fw.h"

typedef uint32_t (*read_fn)(unsigned lane, uint32_t offset);
typedef void (*write_fn)(unsigned lane, uint32_t offset, uint32_t value);
typedef uint32_t (*now_fn)(void);
typedef void (*sleep_fn)(uint32_t ns);

static _Thread_local read_fn on_read;
static _Thread_local write_fn on_write;
static _Thread_local now_fn on_now;
static _Thread_local sleep_fn on_sleep;

void host_connect(read_fn r, write_fn w, now_fn n, sleep_fn s)
{
    on_read = r;
    on_write = w;
    on_now = n;
    on_sleep = s;
}

uint32_t hal_read(unsigned lane, uint32_t offset) { return on_read(lane, offset); }
void hal_write(unsigned lane, uint32_t offset, uint32_t value) { on_write(lane, offset, value); }
uint32_t hal_now_ns(void) { return on_now(); }
void hal_sleep_ns(uint32_t ns) { on_sleep(ns); }

struct phy_fw *host_new(unsigned n)
{
    struct phy_fw *f = calloc(n, sizeof *f);
    for (unsigned l = 0; f && l < n; l++)
        phy_fw_init(&f[l], l);
    return f;
}

void host_free(struct phy_fw *f) { free(f); }
uint32_t host_poll(struct phy_fw *f, unsigned n) { return phy_fw_poll(f, n); }

// State of one Lane for the tests
struct host_state {
    uint32_t rate, trained, pam4, attempt, ctle, stopped, running, eq_mode;
};

void host_state(const struct phy_fw *f, unsigned l, struct host_state *s)
{
    *s = (struct host_state){f[l].rate, f[l].trained, f[l].pam4, f[l].attempt, f[l].ctle, f[l].stopped, f[l].running, f[l].eq_mode};
}
