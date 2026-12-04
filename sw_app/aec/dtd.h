/*
 * Double-talk detector (Geigel) with hangover counter, integer arithmetic.
 *
 *   flag[n]   = |d[n]| > T * max(|x[n-W]| .. |x[n]|, floor)     (the window includes the current sample)
 *
 * `floor` is a minimum far-end level (Q1.15 units, 0 = none). Without it, when the far end pauses and
 * max|x| is close to zero, even the microphone noise exceeds T * max|x| and the detector fires falsely.
 *   counter   = H            if flag[n]
 *             = counter - 1  otherwise, floored at 0
 *   freeze[n] = counter > 0
 *
 * T is a ratio thr_num / thr_den (1.4 = 1400 / 1000), so the comparison is exact:
 *   |d| * thr_den > thr_num * max
 *
 * This runs on the ARM. The window maximum is a plain scan of a small ring buffer: W + 1 compares per
 * sample, about 200 at W = 200, which is trivial against the 125 us per sample budget at 8 kHz.
 */
#ifndef DTD_H
#define DTD_H

#include <stdint.h>

#define DTD_MAX_WINDOW 1024

typedef struct {
    int      window;                       /* W: look back this many samples before the current one */
    int      hangover;                     /* H: samples the freeze is held after the last trigger */
    int      thr_num, thr_den;             /* T = thr_num / thr_den */
    int      floor;                        /* minimum far-end level, Q1.15 units (0 = none) */
    uint16_t ring[DTD_MAX_WINDOW + 1];     /* |x| of the last W + 1 samples */
    int      count;                        /* valid entries, up to W + 1 */
    int      pos;                          /* next write position */
    int      counter;                      /* hangover counter */
} dtd_t;

int  dtd_init(dtd_t *s, int window, int hangover, int thr_num, int thr_den, int floor_q15);

/* feed one sample pair; returns 1 when the weight update must be frozen */
int  dtd_step(dtd_t *s, int16_t x, int16_t d);

#endif /* DTD_H */
