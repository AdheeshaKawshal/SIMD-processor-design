/*
 * Plain LMS adaptive filter in Q1.15, integer arithmetic only.
 *
 * Per sample:
 *     y = narrow( sum w[i] * x[i] )               wide accumulate, narrowed once (shift 15)
 *     e = sat( d - y )
 *     g = narrow( mu * e )                        Q30, optionally narrowed by g_shift bits
 *     w[i] = narrow( w[i] + g * x[i] )            wide sum, narrowed once
 *           only when freeze == 0
 *
 * g_shift = 0 keeps g at full precision (Q30), which is what the Python "mitigated" model does.
 * g_shift = 15 narrows g to Q1.15 (16 bits) before it is multiplied by x.
 *
 * Wide weights (lms_enable_wide): each weight is also kept with `frac_bits` fractional bits (for example 23, a
 * 32-bit value). The weight update is added to that wide copy, so updates smaller than one Q1.15 step are not lost.
 * w[] stays the Q1.15 view (the top 16 bits, rounded) and is what the dot product multiplies.
 *
 * The dot product is done in chunks of `pe_count` lanes, the way the SIMD hardware will do it.
 */
#ifndef LMS_H
#define LMS_H

#include <stdint.h>
#include "fixed.h"

typedef struct {
    int           taps;
    int           pe_count;        /* lanes per chunk */
    int           mu_q15;          /* step size, Q1.15 integer (655 = 0.0200) */
    int           g_shift;         /* bits dropped from g = mu*e (0 .. 29) */
    round_mode_t  rnd;
    int16_t      *w;               /* weights, taps entries (the Q1.15 view) */
    int16_t      *xbuf;            /* history, xbuf[0] = newest sample */
    int32_t      *wh;              /* wide weights (NULL = off), Q1.wide_frac */
    int           wide_frac;       /* fractional bits of the wide weights */

    /* statistics */
    uint64_t sat_y, sat_e, sat_w;  /* values clipped to 16 bits */
    uint64_t upd_nonzero;          /* tap updates whose g*x term was not zero ... */
    uint64_t upd_lost;             /* ... but that changed nothing after narrowing (rounded away) */
    uint64_t g_nonzero;            /* samples where mu*e was not zero ... */
    uint64_t g_zero;               /* ... but g became 0 after narrowing */
    uint64_t updates;              /* samples with a weight update */
    int64_t  max_abs_acc;          /* largest |dot-product accumulator| seen (Q30) */
    int64_t  max_abs_upd;          /* largest |weight-update accumulator| seen */
} lms_t;

int  lms_init(lms_t *f, int taps, int pe_count, int mu_q15, int g_shift, round_mode_t rnd);
void lms_free(lms_t *f);

/* keep the weights with frac_bits fractional bits (16 .. 30); call right after lms_init */
int  lms_enable_wide(lms_t *f, int frac_bits);

/* copy the weights of `from` into `to` (same taps and settings) */
void lms_copy_weights(lms_t *to, const lms_t *from);

/* one sample: x = far-end, d = microphone, freeze = 1 skips the weight update */
void lms_step(lms_t *f, int16_t x, int16_t d, int freeze, int16_t *y_out, int16_t *e_out);

#endif /* LMS_H */
