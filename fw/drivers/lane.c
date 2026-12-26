#include "lane.h"

#include "../hal/hal.h"

static int32_t sign_extend(uint32_t v, unsigned bits)
{
    uint32_t top = 1u << (bits - 1);
    return (int32_t)((v ^ top) - top);
}

void lane_init(struct lane *l, unsigned id)
{
    l->id = id;
    l->rx_ctrl = 0;
    l->rx_start = 0;
}

uint32_t lane_status(const struct lane *l)
{
    return hal_read(l->id, REG(pipe_status));
}

unsigned lane_eval_seq(const struct lane *l)
{
    return GET(hal_read(l->id, REG(pipe_eval)), PIPE_EVAL, SEQ);
}

void lane_ctrl(struct lane *l, uint32_t mask, uint32_t value)
{
    l->rx_ctrl = (l->rx_ctrl & ~mask) | (value & mask);
    hal_write(l->id, REG(rx_ctrl), l->rx_ctrl);
}

void lane_ctle(struct lane *l, unsigned setting)
{
    l->rx_start = (l->rx_start & ~MASK(RX_START, CTLE)) | FIELD(RX_START, CTLE, setting);
    hal_write(l->id, REG(rx_start), l->rx_start);
}

void lane_offset(struct lane *l, int offset)
{
    l->rx_start = (l->rx_start & ~MASK(RX_START, OFFSET)) | FIELD(RX_START, OFFSET, offset);
    hal_write(l->id, REG(rx_start), l->rx_start);
}

void lane_gain_limits(const struct lane *l, uint32_t hi, uint32_t lo)
{
    hal_write(l->id, REG(agc_hi), hi);
    hal_write(l->id, REG(agc_lo), lo);
}

void lane_write_taps(const struct lane *l, const int8_t taps[N_TAPS])
{
    for (unsigned r = 0; r < N_TAPS / 4; r++) {
        uint32_t v = 0;
        for (unsigned i = 0; i < 4; i++)
            v |= (uint32_t)(uint8_t)taps[4 * r + i] << (8 * i);
        hal_write(l->id, REG(rx_taps) + 4 * r, v);
    }
}

void lane_start(struct lane *l, int d1, unsigned vga)
{
    l->rx_start = (l->rx_start & (MASK(RX_START, CTLE) | MASK(RX_START, OFFSET))) | FIELD(RX_START, D1, d1)
                  | FIELD(RX_START, VGA, vga);
    hal_write(l->id, REG(rx_start), l->rx_start);
}

void lane_start_freq(const struct lane *l, int32_t freq)
{
    hal_write(l->id, REG(rx_freq), FIELD(RX_FREQ, INTEG, freq));
}

void lane_load(const struct lane *l)
{
    hal_write(l->id, REG(rx_cmd), MASK(RX_CMD, LOAD));
}

bool lane_gain_settled(const struct lane *l)
{
    return (hal_read(l->id, REG(rx_status)) & MASK(RX_STATUS, AGC_SETTLED)) != 0;
}

int32_t lane_freq(const struct lane *l)
{
    return sign_extend(hal_read(l->id, REG(cdr_freq)), PHY_CSR__CDR_FREQ__INTEG_bw);
}

struct rx_values lane_values(const struct lane *l)
{
    struct rx_values v;
    for (unsigned r = 0; r < N_TAPS / 4; r++) {
        uint32_t x = hal_read(l->id, REG(rx_taps_now) + 4 * r);
        for (unsigned i = 0; i < 4; i++)
            v.taps[4 * r + i] = (int8_t)(x >> (8 * i));
    }
    uint32_t now = hal_read(l->id, REG(rx_now));
    v.d1 = (int8_t)sign_extend(GET(now, RX_NOW, D1), PHY_CSR__RX_NOW__D1_bw);
    v.vga = (uint8_t)GET(now, RX_NOW, VGA);
    v.freq = lane_freq(l);
    return v;
}

void lane_eye_setup(const struct lane *l, unsigned length, unsigned offset)
{
    hal_write(l->id, REG(eye_ctrl), FIELD(EYE_CTRL, LEN, length) | FIELD(EYE_CTRL, OFF, offset));
}

void lane_eye_start(const struct lane *l)
{
    hal_write(l->id, REG(rx_cmd), MASK(RX_CMD, EYE_START));
}

bool lane_eye_done(const struct lane *l)
{
    return (hal_read(l->id, REG(rx_status)) & MASK(RX_STATUS, EYE_DONE)) != 0;
}

uint64_t lane_eye_mse(const struct lane *l)
{
    uint32_t lo = hal_read(l->id, REG(eye_mse_lo));
    return (uint64_t)hal_read(l->id, REG(eye_mse_hi)) << 32 | lo;
}

int32_t lane_eye_sum(const struct lane *l)
{
    return sign_extend(hal_read(l->id, REG(eye_sum)), PHY_CSR__EYE_SUM__ERR_bw);
}

int lane_tap_sum(const struct lane *l)
{
    int sum = 0;
    for (unsigned r = 0; r < N_TAPS / 4; r++) {
        uint32_t x = hal_read(l->id, REG(rx_taps_now) + 4 * r);
        for (unsigned i = 0; i < 4; i++)
            sum += (int8_t)(x >> (8 * i));
    }
    return sum;
}

void lane_answer_fom(const struct lane *l, unsigned fom, unsigned seq)
{
    hal_write(l->id, REG(pipe_fom), FIELD(PIPE_FOM, VALUE, fom) | FIELD(PIPE_FOM, SEQ, seq));
    hal_write(l->id, REG(pipe_cmd), MASK(PIPE_CMD, FOM));
}

void lane_train_done(const struct lane *l, unsigned seq)
{
    hal_write(l->id, REG(pipe_train), FIELD(PIPE_TRAIN, SEQ, seq));
    hal_write(l->id, REG(pipe_cmd), MASK(PIPE_CMD, TRAIN_DONE));
}

void lane_cal_done(const struct lane *l)
{
    hal_write(l->id, REG(pipe_cmd), MASK(PIPE_CMD, CAL_DONE));
}
