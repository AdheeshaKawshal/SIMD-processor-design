/*
 * Two-filter ("foreground / background") echo canceller, integer only.
 *
 *   background filter   adapts all the time with the same fixed mu, and is allowed to be disturbed
 *   foreground filter   produces the real output y, e; it never adapts by itself
 *
 * Both filter the same input. Their error powers are tracked (leaky average). When the background filter is clearly
 * better (its error power is below copy_num/copy_den of the foreground's) its weights are copied into the foreground
 * filter. A near-end voice disturbs the background weights, so its error gets worse and nothing is copied: the output
 * filter keeps the last good weights, whatever the detector decides.
 *
 * Cost: two dot products and one weight update per sample instead of one of each.
 */
#ifndef DUAL_H
#define DUAL_H

#include <stdint.h>
#include "lms.h"

typedef struct {
    lms_t    fg, bg;
    int64_t  pf, pb;               /* smoothed error powers, units of (Q1.15 integer)^2 */
    int      pow_shift;            /* power smoothing: time constant 2^pow_shift samples */
    int      copy_num, copy_den;   /* copy when pb * copy_den < pf * copy_num */
    int64_t  min_power;            /* do not copy while the foreground error is below this (nothing worth fixing) */
    uint64_t copies;
} dual_t;

/* wide_frac = 0 keeps 16-bit weights, otherwise both filters keep wide weights */
int  dual_init(dual_t *s, int taps, int pe_count, int mu_q15, int g_shift, round_mode_t rnd, int wide_frac);
void dual_free(dual_t *s);

/* freeze_bg = 1 stops the background filter adapting for this sample (0 = it always adapts) */
void dual_step(dual_t *s, int16_t x, int16_t d, int freeze_bg, int16_t *y_out, int16_t *e_out);

#endif /* DUAL_H */
