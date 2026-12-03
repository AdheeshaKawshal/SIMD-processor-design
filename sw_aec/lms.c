#include "lms.h"

#include <stdlib.h>
#include <string.h>

static int64_t abs64(int64_t v) { return v < 0 ? -v : v; }

int lms_init(lms_t *f, int taps, int pe_count, int mu_q15, int g_shift, round_mode_t rnd)
{
    if (taps <= 0 || pe_count <= 0 || taps % pe_count != 0 || g_shift < 0 || g_shift > 29)
        return -1;

    memset(f, 0, sizeof *f);
    f->taps     = taps;
    f->pe_count = pe_count;
    f->mu_q15   = mu_q15;
    f->g_shift  = g_shift;
    f->rnd      = rnd;
    f->w        = calloc((size_t)taps, sizeof(int16_t));
    f->xbuf     = calloc((size_t)taps, sizeof(int16_t));
    if (!f->w || !f->xbuf) {
        lms_free(f);
        return -1;
    }
    return 0;
}

void lms_free(lms_t *f)
{
    free(f->w);
    free(f->xbuf);
    free(f->wh);
    f->w = NULL;
    f->xbuf = NULL;
    f->wh = NULL;
}

int lms_enable_wide(lms_t *f, int frac_bits)
{
    if (frac_bits < 16 || frac_bits > 30 || f->wh) return -1;
    f->wh = calloc((size_t)f->taps, sizeof(int32_t));
    if (!f->wh) return -1;
    f->wide_frac = frac_bits;
    return 0;
}

void lms_copy_weights(lms_t *to, const lms_t *from)
{
    memcpy(to->w, from->w, (size_t)from->taps * sizeof(int16_t));
    if (to->wh && from->wh)
        memcpy(to->wh, from->wh, (size_t)from->taps * sizeof(int32_t));
}

void lms_step(lms_t *f, int16_t x, int16_t d, int freeze, int16_t *y_out, int16_t *e_out)
{
    const int taps = f->taps;

    /* delay line: xbuf[0] = x[n], xbuf[1] = x[n-1], ... (a ring buffer avoids the move in hardware) */
    memmove(&f->xbuf[1], &f->xbuf[0], (size_t)(taps - 1) * sizeof(int16_t));
    f->xbuf[0] = x;

    /* y = dot(w, xbuf): chunks of pe_count lanes into one wide accumulator (Q2.30) */
    int64_t acc = 0;
    for (int c = 0; c < taps / f->pe_count; c++)
        for (int lane = 0; lane < f->pe_count; lane++) {
            int i = c * f->pe_count + lane;
            acc += (int64_t)f->w[i] * f->xbuf[i];
        }
    if (abs64(acc) > f->max_abs_acc) f->max_abs_acc = abs64(acc);

    int16_t y = sat16(shr_round(acc, 15, f->rnd), &f->sat_y);       /* Q2.30 -> Q1.15, once */
    int16_t e = sat16((int64_t)d - y, &f->sat_e);                    /* e = d - y */

    if (!freeze) {
        /* g = mu * e is Q30; g_shift drops its low bits (0 = keep it whole) */
        const int64_t mu_e = (int64_t)f->mu_q15 * e;
        const int64_t g    = shr_round(mu_e, f->g_shift, f->rnd);   /* Q(30 - g_shift) */

        f->updates++;
        if (mu_e != 0) {
            f->g_nonzero++;
            if (g == 0) f->g_zero++;
        }

        if (f->wh) {
            /* wide weights: add the update to the Q1.wide_frac copy, then refresh the Q1.15 view */
            const int     wsh = (45 - f->g_shift) - f->wide_frac;   /* product format -> weight format */
            const int64_t lim = (int64_t)1 << f->wide_frac;          /* the range is [-1, 1) like Q1.15 */

            for (int i = 0; i < taps; i++) {
                int64_t prod = g * f->xbuf[i];                       /* Q(45 - g_shift) */
                int64_t nw   = (int64_t)f->wh[i] + shr_round(prod, wsh, f->rnd);
                if (nw >= lim)  nw = lim - 1;
                if (nw < -lim)  nw = -lim;
                if (prod != 0) {
                    f->upd_nonzero++;
                    if (nw == f->wh[i]) f->upd_lost++;
                }
                f->wh[i] = (int32_t)nw;
                f->w[i]  = sat16(shr_round(nw, f->wide_frac - 15, f->rnd), &f->sat_w);
            }
        } else {
            const int sh = 30 - f->g_shift;                         /* w is aligned to g*x by this shift */

            for (int i = 0; i < taps; i++) {
                int64_t prod = g * f->xbuf[i];                      /* Q(45 - g_shift) */
                int64_t sum  = ((int64_t)f->w[i] << sh) + prod;     /* w aligned to the same format */
                if (abs64(sum) > f->max_abs_upd) f->max_abs_upd = abs64(sum);

                int16_t w_new = sat16(shr_round(sum, sh, f->rnd), &f->sat_w);   /* narrowed once */
                if (prod != 0) {
                    f->upd_nonzero++;
                    if (w_new == f->w[i]) f->upd_lost++;
                }
                f->w[i] = w_new;
            }
        }
    }

    *y_out = y;
    *e_out = e;
}
