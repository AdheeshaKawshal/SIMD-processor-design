/*
 * Fixed-point helpers for the Q1.15 LMS model.
 *
 * Formats used:
 *   data, weights, y, e : Q1.15 in int16_t   (value = integer / 2^15)
 *   product             : Q2.30              (Q1.15 x Q1.15)
 *   weight update       : Q4.45              (mu x e x x, three Q1.15 factors)
 * Wide values are int64_t, standing in for the 48-bit accumulator of the hardware.
 */
#ifndef FIXED_H
#define FIXED_H

#include <stdint.h>

#define Q15_MAX   32767
#define Q15_MIN   (-32768)

typedef enum {
    RND_HALF_EVEN = 0,      /* ties go to the even neighbour (what numpy's round does; matches Python) */
    RND_HALF_UP   = 1       /* add half a step, then shift (the cheap hardware choice) */
} round_mode_t;

/* Arithmetic shift right by `sh` bits with rounding. v is a wide signed value. */
static inline int64_t shr_round(int64_t v, int sh, round_mode_t mode)
{
    if (sh <= 0) return v;

    const int64_t half = (int64_t)1 << (sh - 1);

    if (mode == RND_HALF_UP)
        return (v + half) >> sh;

    int64_t q   = v >> sh;                              /* floor */
    int64_t rem = v & (((int64_t)1 << sh) - 1);         /* the dropped bits, 0 .. 2^sh - 1 */
    if (rem > half || (rem == half && (q & 1)))
        q++;
    return q;
}

/* Saturate to the 16-bit range. *sat is incremented when the value had to be clipped. */
static inline int16_t sat16(int64_t v, uint64_t *sat)
{
    if (v > Q15_MAX) { if (sat) (*sat)++; return (int16_t)Q15_MAX; }
    if (v < Q15_MIN) { if (sat) (*sat)++; return (int16_t)Q15_MIN; }
    return (int16_t)v;
}

#endif /* FIXED_H */
