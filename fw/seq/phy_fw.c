#include "phy_fw.h"

#include "../hal/hal.h"

// Constants: the same as in dv/phy/firmware_model.py. Times in blocks of 32 symbols.
enum {
    N_STARTS = 3,
    RELEARN = 4,                   // ADC offset found, 1/16 LSB: learn the taps again
    TRAIN_LIMIT = 20 * 64,         // rms error, 1/64: a good receiver has 4 to 9, a lost clock 31 or more
    T_LOCK = 600,
    T_LMS = 2500,
    T_CTLE = 700,
    T_PAM4 = 2500,
    T_EVAL_GAIN = 1800,
    T_EVAL_LMS = 3500,
    T_EVAL_FINE = 2000,
    T_2G5 = 200,
    FOLLOW_LIMIT = 9 * 64,         // PAM4, rms error in 1/64: above it the preset has changed
    EVAL_TRIES = 2,
    FREQ_READS = 16,
    EYE_LEN = 9,
    EYE_LEN_EVAL = 11,
    EYE_OFFSET = 16,
    AGC_WINDOW = 64,
    AGC_STEPS = 140,
    AGC_HI = 46500,
    AGC_LO = 41500,
    AGC_HI_TWO = 64200,            // while only levels 0 and 3 are sent
    AGC_LO_TWO = 57300,
    KP_BB = 13,
    KI_BB = 13,
    KP_PAM4 = 7,
    KI_PAM4 = 9,
    KP_TWO = 6,
    KI_TWO = 8,
    KI_EQ = 1,
    SHORT_CTLE = 5,                // the first attempt ends at this CTLE setting or lower: a channel with little loss
    SHORT_POINT = 0,               // lock point (beta) for it
    SLICER_TARGET = 32,
    CHECK_NS = 400,
    IDLE_NS = 100,
    EQ_END_NS = 2000000,
};

static const int8_t MAIN_ONLY[N_TAPS] = {0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0};
static const uint8_t CTLE_STARTS[N_STARTS] = {9, 5, 1};       // one per attempt of the training
static const int8_t LOCK_POINTS[N_STARTS] = {4, -2, -2};      // beta of the Mueller-Müller detector

#define F(field, v) FIELD(RX_CTRL, field, v)
#define M(field) MASK(RX_CTRL, field)

enum result { BUSY, DONE, STOPPED };      // STOPPED: the state of the PIPE interface has changed, the sequence ends
enum sequence { NONE, TRAIN, TO_PAM4, EVALUATE, RETRAIN, FOLLOW, EQ_END };

// A function between BEGIN and END can wait: it returns BUSY and goes on at the same place when it is called again.
// Its local variables are lost then. `level` is its depth in the calls.
#define BEGIN(level)              \
    uint16_t *const pc = &f->pc[level]; \
    switch (*pc) {                \
    case 0:
#define END                       \
    default:                      \
        break;                    \
    }                             \
    *pc = 0;                      \
    return DONE
#define RETURN_DONE               \
    do {                          \
        *pc = 0;                  \
        return DONE;              \
    } while (0)
#define AWAIT(call)               \
    do {                          \
        *pc = __LINE__;           \
        __attribute__((fallthrough)); \
    case __LINE__: {              \
        enum result r = (call);   \
        if (r == BUSY)            \
            return BUSY;          \
        if (r == STOPPED) {       \
            *pc = 0;              \
            return STOPPED;       \
        }                         \
    }                             \
    } while (0)

uint32_t phy_isqrt(uint64_t v)
{
    uint64_t root = 0;
    for (uint64_t bit = 1ull << 62; bit; bit >>= 2) {
        if (v >= root + bit) {
            v -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
    }
    return (uint32_t)root;
}

unsigned phy_figure_of_merit(uint32_t rms64, bool pam4)
{
    uint32_t full = 4 * 64 * SLICER_TARGET * (pam4 ? 1 : 3);
    uint32_t loss = 19 * rms64;                       // 4.75 = 19 / 4: distance for an error rate of 1e-6
    return loss >= full ? 0 : 255 * (full - loss) / full;
}

// ------------------------------------------------------------------ waiting
static bool may_go_on(const struct phy_fw *f)
{
    uint32_t st = lane_status(&f->lane);
    if (GET(st, PIPE_STATUS, CAL) || GET(st, PIPE_STATUS, STANDBY) || GET(st, PIPE_STATUS, RX_IDLE)
        || !GET(st, PIPE_STATUS, P0))
        return false;
    if ((f->running == FOLLOW || f->running == EQ_END) && GET(st, PIPE_STATUS, EVAL))
        return false;
    if (f->seq >= 0 && !(GET(st, PIPE_STATUS, EVAL) && (int)lane_eval_seq(&f->lane) == f->seq))
        return false;
    return true;
}

static enum result wait_blocks(struct phy_fw *f, uint32_t blocks)
{
    if (!f->waiting) {
        f->waiting = true;
        f->wait_start = hal_now_ns();
        f->wait_ns = blocks * (f->rate == 0 ? 13 : 1);
    } else if (!may_go_on(f)) {
        f->waiting = false;
        return STOPPED;
    }
    uint32_t now = hal_now_ns();
    uint32_t gone = now - f->wait_start;
    if (gone >= f->wait_ns) {
        f->waiting = false;
        return DONE;
    }
    uint32_t left = f->wait_ns - gone;
    f->wake = now + (left < CHECK_NS ? left : CHECK_NS);
    return BUSY;
}

// ------------------------------------------------------------------ parts of the sequences
static void start_values(struct phy_fw *f)
{
    f->pam4 = false;
    f->eq_mode = false;
    f->ctle = CTLE_STARTS[f->attempt % N_STARTS];
    lane_ctrl(&f->lane, ~0u, F(BETA, LOCK_POINTS[f->attempt % N_STARTS]));
    lane_write_taps(&f->lane, MAIN_ONLY);
    f->lane.rx_start = FIELD(RX_START, CTLE, f->rate ? f->ctle : 0) | FIELD(RX_START, OFFSET, f->offset);
    lane_start(&f->lane, 0, 0);
    lane_start_freq(&f->lane, 0);
    lane_gain_limits(&f->lane, AGC_HI_TWO, AGC_LO_TWO);
    lane_eye_setup(&f->lane, EYE_LEN, EYE_OFFSET);
}

static void load(struct phy_fw *f, const struct rx_values *v)
{
    lane_start_freq(&f->lane, v->freq);
    lane_write_taps(&f->lane, v->taps);
    lane_start(&f->lane, v->d1, v->vga);
    lane_load(&f->lane);
}

// ---- level 2
// ADC offset, from the mean error of the last measurement (EYE_LEN). Error and offset are seen through the sum of the taps.
// Returns the change.
static int trim(struct phy_fw *f)
{
    int sum = lane_tap_sum(&f->lane);
    int64_t gain = (int64_t)(sum > 16 ? sum : 16) << EYE_LEN;
    int64_t num = 8 * (int64_t)lane_eye_sum(&f->lane) + gain;
    int64_t steps = num / (2 * gain);
    if (num % (2 * gain) < 0)
        steps--;                                      // rounded down, as in Python
    const int old = f->offset;
    int64_t offset = old - steps;
    f->offset = (int)(offset > 127 ? 127 : offset < -127 ? -127 : offset);
    lane_offset(&f->lane, f->offset);
    return f->offset - old;
}

static enum result gain(struct phy_fw *f)
{
    BEGIN(2);
    lane_ctrl(&f->lane, M(RUN_AGC), M(RUN_AGC));
    AWAIT(wait_blocks(f, 3 * AGC_WINDOW));
    for (f->i = 0; f->i < AGC_STEPS && !lane_gain_settled(&f->lane); f->i++)
        AWAIT(wait_blocks(f, AGC_WINDOW));
    lane_ctrl(&f->lane, M(RUN_AGC), 0);
    END;
}

// rms error of the slicer in 1/64 over 2^length blocks, into f->err
static enum result measure(struct phy_fw *f, unsigned length)
{
    BEGIN(2);
    lane_eye_setup(&f->lane, length, EYE_OFFSET);
    lane_eye_start(&f->lane);
    while (!lane_eye_done(&f->lane))
        AWAIT(wait_blocks(f, 64));
    f->err = phy_isqrt((lane_eye_mse(&f->lane) << 12) / (32u << length));
    END;
}

// ---- level 1
// CTLE setting with the smallest error, from the first one outwards. f->err above TRAIN_LIMIT afterwards: the receiver
// does not work at the first setting. With much more CTLE than the channel needs, the Mueller-Müller detector has no
// stable point and the frequency runs away.
static enum result sweep(struct phy_fw *f)
{
    BEGIN(1);
    AWAIT(measure(f, EYE_LEN));
    if (f->err > TRAIN_LIMIT)
        RETURN_DONE;
    f->step = trim(f);
    if (f->step >= RELEARN || f->step <= -RELEARN) {  // what the LMS has learned with an offset is not good
        f->first = lane_values(&f->lane);
        for (unsigned i = 0; i < N_TAPS; i++)
            f->first.taps[i] = MAIN_ONLY[i];
        f->first.d1 = 0;
        load(f, &f->first);
        AWAIT(wait_blocks(f, T_LMS));
    }
    AWAIT(measure(f, EYE_LEN));                       // without the offset: the errors are compared
    f->best_err = f->err;
    f->start = f->ctle;
    f->first = lane_values(&f->lane);
    f->best = f->first;
    for (f->step = 2; f->step >= -2; f->step -= 4) {                  // up, then down
        load(f, &f->first);
        for (f->setting = (int)f->start + f->step; f->setting > 0 && f->setting < 16; f->setting += f->step) {
            lane_ctle(&f->lane, (unsigned)f->setting);
            AWAIT(wait_blocks(f, T_CTLE));
            AWAIT(measure(f, EYE_LEN));
            if (f->err < f->best_err) {
                f->best_err = f->err;
                f->ctle = (unsigned)f->setting;
                f->best = lane_values(&f->lane);
            }
            if (2 * f->err > 3 * f->best_err)
                break;
        }
    }
    lane_ctle(&f->lane, f->ctle);
    load(f, &f->best);
    // Little loss leaves a small post-cursor: with the lock point of a long channel the receiver samples too early, on the
    // slope. Not during the sweep: the errors would no longer compare.
    if (f->ctle <= SHORT_CTLE && f->attempt % N_STARTS == 0) {
        lane_ctrl(&f->lane, M(BETA), F(BETA, SHORT_POINT));
        AWAIT(wait_blocks(f, T_LMS));
    }
    AWAIT(wait_blocks(f, T_CTLE));
    AWAIT(measure(f, EYE_LEN));
    (void)trim(f);
    f->err = f->best_err;
    END;
}

// End of the training: keep the values for the evaluations, hold the frequency; no LMS until PAM4 is announced
static enum result enter_eq_mode(struct phy_fw *f)
{
    BEGIN(1);
    f->good = lane_values(&f->lane);
    f->freq_sum = 0;
    for (f->i = 0; f->i < FREQ_READS; f->i++) {
        f->freq_sum += lane_freq(&f->lane);
        AWAIT(wait_blocks(f, 50));
    }
    f->good.freq = (int32_t)(f->freq_sum >> 4);       // floor of the mean of 16
    uint32_t mask = M(MU) | M(KI);
    if (f->rate == 5)
        mask |= M(RUN_FFE) | M(RUN_DFE);
    lane_ctrl(&f->lane, mask, F(MU, 11) | F(KI, KI_EQ));
    load(f, &f->good);
    f->eq_since = hal_now_ns();
    f->eq_mode = true;
    f->eq_seen = false;
    END;
}

// From the values of the training to the preset the partner sends now
static enum result adapt(struct phy_fw *f)
{
    BEGIN(1);
    load(f, &f->good);
    lane_ctrl(&f->lane, M(KI) | M(MU) | M(RUN_AGC), F(KI, KI_EQ) | F(MU, 9) | M(RUN_AGC));
    AWAIT(wait_blocks(f, T_EVAL_GAIN));
    lane_ctrl(&f->lane, M(MU) | M(RUN_AGC), F(MU, 7));
    AWAIT(wait_blocks(f, T_EVAL_LMS));
    END;
}

// ------------------------------------------------------------------ sequences, level 0
// One attempt; f->trained tells if it worked
static enum result train(struct phy_fw *f)
{
    const uint32_t loop = M(DET) | M(KP) | M(KI);
    BEGIN(0);
    start_values(f);
    lane_load(&f->lane);
    if (f->rate == 0) {                               // no equalizer at 2.5 GT/s
        lane_ctrl(&f->lane, loop, F(DET, DET_BANG_BANG) | F(KP, KP_BB) | F(KI, KI_BB));
        AWAIT(wait_blocks(f, T_2G5));
    } else {
        AWAIT(gain(f));
        lane_ctrl(&f->lane, loop, F(DET, DET_BANG_BANG) | F(KP, KP_BB) | F(KI, KI_BB));
        AWAIT(wait_blocks(f, T_LOCK));
        AWAIT(gain(f));
        lane_ctrl(&f->lane, loop | M(RUN_FFE) | M(RUN_DFE) | M(MU),
                  F(DET, DET_MUELLER_MULLER) | F(KP, KP_TWO) | F(KI, KI_TWO) | M(RUN_FFE) | M(RUN_DFE) | F(MU, 7));
        AWAIT(wait_blocks(f, T_LMS));
        AWAIT(sweep(f));
        if (f->err > TRAIN_LIMIT) {
            f->attempt++;
            RETURN_DONE;
        }
        AWAIT(enter_eq_mode(f));
    }
    lane_ctrl(&f->lane, M(STABLE), M(STABLE));
    f->trained = true;
    END;
}

static enum result to_pam4(struct phy_fw *f)
{
    BEGIN(0);
    lane_ctrl(&f->lane, M(PAM4) | M(KP) | M(KI) | M(MU) | M(RUN_FFE) | M(RUN_DFE),
              M(PAM4) | F(KP, KP_PAM4) | F(KI, KI_EQ) | F(MU, 9) | M(RUN_FFE) | M(RUN_DFE));
    f->pam4 = true;
    lane_gain_limits(&f->lane, AGC_HI, AGC_LO);
    AWAIT(wait_blocks(f, T_PAM4));
    lane_ctrl(&f->lane, M(MU), F(MU, 11));
    END;
}

static enum result evaluate(struct phy_fw *f)
{
    BEGIN(0);
    if (!f->eq_mode)                                  // equalization once more: hold the frequency again
        f->eq_seen = false;
    f->eq_mode = true;
    f->eq_since = hal_now_ns();
    for (f->i = 0; f->i < EVAL_TRIES; f->i++) {
        AWAIT(adapt(f));
        lane_ctrl(&f->lane, M(MU), F(MU, 10));        // small steps: the taps move less during the measurement
        AWAIT(wait_blocks(f, T_EVAL_FINE));
        AWAIT(measure(f, EYE_LEN_EVAL));
        if (f->i == 0 || f->err < f->best_err) {
            f->best_err = f->err;
            f->best = lane_values(&f->lane);
        }
    }
    if (f->err != f->best_err)
        load(f, &f->best);
    lane_answer_fom(&f->lane, phy_figure_of_merit(f->best_err, f->pam4), (unsigned)f->seq);
    lane_ctrl(&f->lane, M(MU), F(MU, 11));
    f->eq_since = hal_now_ns();
    END;
}

static enum result retrain(struct phy_fw *f)
{
    BEGIN(0);
    lane_ctrl(&f->lane, M(MU), F(MU, 8));
    AWAIT(wait_blocks(f, T_EVAL_LMS));
    lane_ctrl(&f->lane, M(MU), F(MU, 11));
    lane_train_done(&f->lane, f->train_seq);
    END;
}

// Equalization mode, no evaluation: the partner may change its preset at any time, and the MAC must read its answer. The
// last request of the MAC (the best preset again) comes without an evaluation.
static enum result follow(struct phy_fw *f)
{
    BEGIN(0);
    lane_ctrl(&f->lane, M(MU) | M(RUN_AGC), F(MU, 8) | M(RUN_AGC));
    AWAIT(measure(f, EYE_LEN));
    if (f->err > (f->pam4 ? FOLLOW_LIMIT : TRAIN_LIMIT))
        AWAIT(adapt(f));
    END;
}

// The preset stays from now on: finer steps, then the normal gains
static enum result eq_end(struct phy_fw *f)
{
    BEGIN(0);
    f->eq_mode = false;
    lane_ctrl(&f->lane, M(KI) | M(MU) | M(RUN_AGC), F(KI, f->pam4 ? KI_PAM4 : KI_TWO) | F(MU, 10));
    AWAIT(wait_blocks(f, T_EVAL_FINE));
    lane_ctrl(&f->lane, M(MU), F(MU, 11));
    END;
}

// ------------------------------------------------------------------ main loop
void phy_fw_init(struct phy_fw *f, unsigned lane)
{
    *f = (struct phy_fw){.ctle = CTLE_STARTS[0], .seq = -1, .wake = hal_now_ns()};
    lane_init(&f->lane, lane);
}

// One look at the requests of the Lane. Short work is done here, a sequence is started. False: nothing to do.
static bool look(struct phy_fw *f)
{
    uint32_t st = lane_status(&f->lane);

    if (GET(st, PIPE_STATUS, CAL)) {
        f->rate = GET(st, PIPE_STATUS, RATE);
        f->trained = false;
        f->attempt = 0;
        start_values(f);
        lane_cal_done(&f->lane);
    } else if (GET(st, PIPE_STATUS, STANDBY) || GET(st, PIPE_STATUS, RX_IDLE) || !GET(st, PIPE_STATUS, P0)) {
        if (f->trained && GET(st, PIPE_STATUS, RX_IDLE)) {      // the signal is gone: RxValid = 0, train again later
            f->trained = false;
            start_values(f);
        }
        return false;
    } else if (!f->trained) {
        f->running = TRAIN;
    } else if (f->rate == 5 && !f->pam4 && !GET(st, PIPE_STATUS, RESTRICTED)) {
        f->running = TO_PAM4;
    } else if (GET(st, PIPE_STATUS, EVAL) && f->rate != 0) {      // RxEqEval does not exist at 2.5 GT/s
        f->seq = (int)lane_eval_seq(&f->lane);
        f->running = EVALUATE;
    } else if (GET(st, PIPE_STATUS, TRAIN)) {
        f->train_seq = GET(st, PIPE_STATUS, TRAIN_SEQ);
        f->running = RETRAIN;
    } else if (f->eq_mode) {
        bool eq = GET(st, PIPE_STATUS, EQ);
        f->eq_seen |= eq;
        if ((f->eq_seen && !eq) || hal_now_ns() - f->eq_since > EQ_END_NS)
            f->running = EQ_END;
        else if (f->rate == 4 || f->pam4)
            f->running = FOLLOW;
        else
            return false;
    } else {
        return false;
    }
    return true;
}

// Goes on with the Lane until it has to wait; f->wake is the time to come back
static void serve(struct phy_fw *f)
{
    if (f->running == NONE) {
        f->wake = hal_now_ns() + (look(f) ? 0 : IDLE_NS);
        if (f->running == NONE)
            return;
    }
    enum result r = f->running == TRAIN      ? train(f)
                    : f->running == TO_PAM4  ? to_pam4(f)
                    : f->running == EVALUATE ? evaluate(f)
                    : f->running == RETRAIN  ? retrain(f)
                    : f->running == FOLLOW   ? follow(f)
                                             : eq_end(f);
    if (r == BUSY)
        return;
    f->running = NONE;
    f->seq = -1;
    f->wake = hal_now_ns();
    if (r == STOPPED) {
        f->stopped++;
        if (f->trained)                               // an evaluation or RxEqTraining: back to slow tracking
            lane_ctrl(&f->lane, M(RUN_AGC) | M(MU), F(MU, 11));
    }
}

uint32_t phy_fw_poll(struct phy_fw *lanes, unsigned n)
{
    uint32_t next = IDLE_NS;
    for (unsigned l = 0; l < n; l++)
        if ((int32_t)(hal_now_ns() - lanes[l].wake) >= 0)
            serve(&lanes[l]);
    uint32_t now = hal_now_ns();
    for (unsigned l = 0; l < n; l++) {
        int32_t left = (int32_t)(lanes[l].wake - now);
        if (left <= 0)
            return 0;
        if ((uint32_t)left < next)
            next = (uint32_t)left;
    }
    return next;
}
