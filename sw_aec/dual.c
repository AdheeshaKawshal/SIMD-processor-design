#include "dual.h"

#include <string.h>

int dual_init(dual_t *s, int taps, int pe_count, int mu_q15, int g_shift, round_mode_t rnd, int wide_frac)
{
    memset(s, 0, sizeof *s);
    if (lms_init(&s->fg, taps, pe_count, mu_q15, g_shift, rnd)) return -1;
    if (lms_init(&s->bg, taps, pe_count, mu_q15, g_shift, rnd)) { lms_free(&s->fg); return -1; }
    if (wide_frac > 0 && (lms_enable_wide(&s->fg, wide_frac) || lms_enable_wide(&s->bg, wide_frac))) {
        dual_free(s);
        return -1;
    }
    s->pow_shift = 10;                      /* 128 ms at 8 kHz */
    s->copy_num  = 3;                       /* copy when the background error power is below 60% of the foreground's */
    s->copy_den  = 5;
    s->min_power = 1074;                    /* about -60 dBFS: 1e-6 * 2^30 */
    return 0;
}

void dual_free(dual_t *s)
{
    lms_free(&s->fg);
    lms_free(&s->bg);
}

void dual_step(dual_t *s, int16_t x, int16_t d, int freeze_bg, int16_t *y_out, int16_t *e_out)
{
    int16_t yb, eb, yf, ef;

    lms_step(&s->bg, x, d, freeze_bg, &yb, &eb);     /* adapts */
    lms_step(&s->fg, x, d, 1, &yf, &ef);             /* only filters: never updates itself */

    s->pf += ((int64_t)ef * ef - s->pf) >> s->pow_shift;
    s->pb += ((int64_t)eb * eb - s->pb) >> s->pow_shift;

    if (s->pf > s->min_power && s->pb * s->copy_den < s->pf * s->copy_num) {
        lms_copy_weights(&s->fg, &s->bg);            /* the background filter is clearly better: take its weights */
        s->pf = s->pb;                               /* do not copy again until it proves better than this */
        s->copies++;
    }

    *y_out = yf;
    *e_out = ef;
}
