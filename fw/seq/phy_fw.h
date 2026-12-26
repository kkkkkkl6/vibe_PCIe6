// Sequences of the PHY firmware (docs/design/phy_seq.md). Reference: dv/phy/firmware_model.py.
//
// One CPU serves all Lanes. A sequence that waits gives the CPU back, so the Lanes run at the same time. There is no
// operating system and one stack: each Lane keeps its place in the sequence in `pc` and its variables in `struct phy_fw`.
#ifndef PHY_FW_H
#define PHY_FW_H

#include <stdbool.h>
#include <stdint.h>

#include "../drivers/lane.h"

#define PHY_FW_LEVELS 3

struct phy_fw {
    struct lane lane;
    unsigned rate;                 // PIPE Rate: 0, 4, 5
    bool trained;                  // the receiver works at this rate
    bool pam4;
    unsigned attempt;              // number of the training attempt at this rate
    unsigned ctle;
    int offset;                    // of the ADC, 1/16 LSB: kept over rate changes
    int seq;                       // number of the evaluation in progress, -1: none
    unsigned train_seq;            // number of the RxEqTraining in progress
    struct rx_values good;         // values of the training: every evaluation starts from them
    bool eq_mode;                  // equalization mode: the frequency is held
    bool eq_seen;                  // RxEqInProgress was 1
    uint32_t eq_since;             // time of the last evaluation or training
    uint32_t stopped;              // sequences that ended early

    // place in the sequence that runs
    uint8_t running;               // enum sequence in phy_fw.c, 0: none
    uint16_t pc[PHY_FW_LEVELS];
    uint32_t wake;                 // time to go on
    bool waiting;
    uint32_t wait_start, wait_ns;
    // variables of the sequences
    unsigned i;
    unsigned start;
    int step, setting;
    int64_t freq_sum;
    uint32_t err, best_err;
    struct rx_values first, best;
};

void phy_fw_init(struct phy_fw *f, unsigned lane);

// Serves every Lane that is due. Returns the time until the next one is due, in ns (0: at once).
uint32_t phy_fw_poll(struct phy_fw *lanes, unsigned n);

// Figure of merit from the rms error of the slicer in 1/64 (phy_arch.md §10)
unsigned phy_figure_of_merit(uint32_t rms64, bool pam4);
uint32_t phy_isqrt(uint64_t v);

#endif
