// Receiver of one Lane: settings, status and measurements in terms of the registers (docs/design/phy_csr.md).
#ifndef LANE_H
#define LANE_H

#include <stdbool.h>
#include <stdint.h>

enum detector { DET_OFF = 0, DET_BANG_BANG = 1, DET_MUELLER_MULLER = 2 };

#define N_TAPS 12

// What a trained receiver has found; can be loaded back.
struct rx_values {
    int8_t taps[N_TAPS];
    int8_t d1;
    uint8_t vga;
    int32_t freq;
};

// Copies of the registers the firmware writes: a change of one field keeps the others.
struct lane {
    unsigned id;
    uint32_t rx_ctrl;
    uint32_t rx_start;
};

void lane_init(struct lane *l, unsigned id);
uint32_t lane_status(const struct lane *l);                                 // pipe_status
unsigned lane_eval_seq(const struct lane *l);                               // number of the evaluation

// rx_ctrl: replaces the fields in `mask` by `value` (both in register position)
void lane_ctrl(struct lane *l, uint32_t mask, uint32_t value);
void lane_ctle(struct lane *l, unsigned setting);
void lane_offset(struct lane *l, int offset);                               // of the ADC, 1/16 LSB
void lane_gain_limits(const struct lane *l, uint32_t hi, uint32_t lo);
void lane_write_taps(const struct lane *l, const int8_t taps[N_TAPS]);
void lane_start(struct lane *l, int d1, unsigned vga);                      // start values; keeps CTLE setting and offset
void lane_start_freq(const struct lane *l, int32_t freq);
void lane_load(const struct lane *l);                                       // command: take the start values
bool lane_gain_settled(const struct lane *l);
int32_t lane_freq(const struct lane *l);
struct rx_values lane_values(const struct lane *l);

void lane_eye_setup(const struct lane *l, unsigned length, unsigned offset);
void lane_eye_start(const struct lane *l);
bool lane_eye_done(const struct lane *l);
uint64_t lane_eye_mse(const struct lane *l);
int32_t lane_eye_sum(const struct lane *l);
int lane_tap_sum(const struct lane *l);

void lane_answer_fom(const struct lane *l, unsigned fom, unsigned seq);
void lane_train_done(const struct lane *l, unsigned seq);
void lane_cal_done(const struct lane *l);

#endif
