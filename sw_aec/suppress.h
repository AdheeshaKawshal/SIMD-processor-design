/*
 * Residual echo suppressor, integer only. It works on the output of the adaptive filter and does not feed
 * back into it, so the filter and its bit-exact reference are untouched.
 *
 * Idea: e = d - y is the cancelled output and y is the filter's estimate of the echo. While the far end talks,
 * y is loud. If e is then much quieter than y (power ratio at least `ratio`), e holds only the leftover echo
 * and noise, so the output is turned down. If e is NOT much quieter than y, something else is in e (the near-end
 * voice), so the output is passed unchanged. The gain falls slowly and recovers quickly, so near-end speech that
 * starts while the gain is low is not cut for long.
 *
 *   pe, py   smoothed powers of e and y (leaky average, time constant 2^pow_shift samples)
 *   quiet    y is above min_far (the far end is active) and pe * ratio < py
 *   gain     Q1.15, moves down by `down` per sample towards g_low while quiet, up by `up` per sample otherwise
 */
#ifndef SUPPRESS_H
#define SUPPRESS_H

#include <stdint.h>

typedef struct {
    /* settings */
    int      pow_shift;       /* power smoothing: time constant 2^pow_shift samples (8 = 32 ms at 8 kHz) */
    int      ratio;           /* suppress when pe * ratio < py (16 = e is more than 12 dB below y) */
    int64_t  min_far;         /* far end counts as active when py > min_far (units: Q1.15 value squared) */
    int      g_low;           /* lowest gain, Q1.15 (20675 = 0.63 = -4 dB; deeper makes the noise floor "breathe") */
    int      down, up;        /* gain change per sample, Q1.15 */

    /* state */
    int64_t  pe, py;
    int      gain;            /* Q1.15, 32767 = unity */

    /* statistics */
    uint64_t attenuated;      /* samples where gain < 0.9 */
} suppress_t;

void    suppress_init(suppress_t *s);                      /* default settings */
int16_t suppress_step(suppress_t *s, int16_t e, int16_t y);
int     suppress_gain_q15(const suppress_t *s);            /* current gain, Q1.15, for logging */

#endif /* SUPPRESS_H */
