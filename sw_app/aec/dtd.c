#include "dtd.h"

#include <string.h>

int dtd_init(dtd_t *s, int window, int hangover, int thr_num, int thr_den, int floor_q15)
{
    if (window < 0 || window > DTD_MAX_WINDOW || hangover < 0 || thr_num <= 0 || thr_den <= 0 || floor_q15 < 0)
        return -1;

    memset(s, 0, sizeof *s);
    s->window   = window;
    s->hangover = hangover;
    s->thr_num  = thr_num;
    s->thr_den  = thr_den;
    s->floor    = floor_q15;
    return 0;
}

int dtd_step(dtd_t *s, int16_t x, int16_t d)
{
    const int size = s->window + 1;

    /* |x| of the newest sample goes into the ring, replacing the oldest */
    s->ring[s->pos] = (uint16_t)(x < 0 ? -(int32_t)x : x);
    s->pos = (s->pos + 1) % size;
    if (s->count < size) s->count++;

    /* max |x| over the window (it includes the current sample) */
    uint32_t xmax = 0;
    for (int i = 0; i < s->count; i++)
        if (s->ring[i] > xmax) xmax = s->ring[i];
    if (xmax < (uint32_t)s->floor) xmax = (uint32_t)s->floor;      /* far end silent: use the minimum level */

    uint32_t dabs = (uint32_t)(d < 0 ? -(int32_t)d : d);
    int flagged = (int64_t)dabs * s->thr_den > (int64_t)s->thr_num * (int64_t)xmax;

    if (flagged)
        s->counter = s->hangover;
    else if (s->counter > 0)
        s->counter--;

    return s->counter > 0;
}
