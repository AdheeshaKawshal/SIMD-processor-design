#include "suppress.h"

#include <string.h>

#define UNITY 32767

void suppress_init(suppress_t *s)
{
    memset(s, 0, sizeof *s);
    s->pow_shift = 8;                       /* 32 ms */
    s->ratio     = 16;                      /* e more than 12 dB below the echo estimate */
    s->min_far   = 107374;                  /* about -40 dBFS: 1e-4 * 2^30 */
    /* The depth must stay shallow. The leftover echo is only a few dB above the microphone's own noise, so a deep
     * cut (-20 dB) pushes the output below that noise whenever the far end talks and lets it come back during the
     * far end's pauses: the hiss "breathes" (envelope roughness 9.3 dB instead of 2.4 dB) and soft near-end speech
     * gets cut. -4 dB keeps the output as smooth as with no suppressor and still removes 2 to 3 dB of echo. */
    s->g_low     = 20675;                   /* 0.63 = -4 dB */
    s->down      = 82;                      /* UNITY / 400 samples: 50 ms to reach the lowest gain */
    s->up        = 819;                     /* UNITY / 40 samples: 5 ms to recover */
    s->gain      = UNITY;
}

int suppress_gain_q15(const suppress_t *s)
{
    return s->gain;
}

int16_t suppress_step(suppress_t *s, int16_t e, int16_t y)
{
    /* leaky power estimates, in units of (Q1.15 integer)^2 */
    s->pe += ((int64_t)e * e - s->pe) >> s->pow_shift;
    s->py += ((int64_t)y * y - s->py) >> s->pow_shift;

    int quiet  = (s->py > s->min_far) && (s->pe * s->ratio < s->py);
    int target = quiet ? s->g_low : UNITY;

    if (target < s->gain) {
        s->gain -= s->down;
        if (s->gain < target) s->gain = target;
    } else if (target > s->gain) {
        s->gain += s->up;
        if (s->gain > target) s->gain = target;
    }

    if (s->gain < (UNITY * 9) / 10) s->attenuated++;
    if (s->gain >= UNITY) return e;                          /* unity: pass the sample through untouched */

    return (int16_t)(((int32_t)e * s->gain + 16384) >> 15);  /* Q1.15 x Q1.15, rounded */
}
