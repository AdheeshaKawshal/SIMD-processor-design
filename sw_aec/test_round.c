/* Unit test of shr_round: the two rounding modes must differ on ties, and agree elsewhere. */
#include <stdio.h>
#include "fixed.h"

static int failures = 0;

static void check(int64_t v, int sh, round_mode_t m, int64_t want)
{
    int64_t got = shr_round(v, sh, m);
    if (got != want) {
        printf("FAIL: shr_round(%lld, %d, %s) = %lld, want %lld\n", (long long)v, sh,
               m == RND_HALF_EVEN ? "even" : "up", (long long)got, (long long)want);
        failures++;
    }
}

int main(void)
{
    /* shift by 3: one step = 8, so v/8 */
    check(11, 3, RND_HALF_EVEN, 1);  check(11, 3, RND_HALF_UP, 1);     /* 1.375 */
    check(13, 3, RND_HALF_EVEN, 2);  check(13, 3, RND_HALF_UP, 2);     /* 1.625 */
    check(4,  3, RND_HALF_EVEN, 0);  check(4,  3, RND_HALF_UP, 1);     /* 0.5 tie: even -> 0, up -> 1 */
    check(12, 3, RND_HALF_EVEN, 2);  check(12, 3, RND_HALF_UP, 2);     /* 1.5 tie: both 2 */
    check(20, 3, RND_HALF_EVEN, 2);  check(20, 3, RND_HALF_UP, 3);     /* 2.5 tie: even -> 2, up -> 3 */
    check(-4, 3, RND_HALF_EVEN, 0);  check(-4, 3, RND_HALF_UP, 0);     /* -0.5 tie: both 0 */
    check(-12, 3, RND_HALF_EVEN, -2); check(-12, 3, RND_HALF_UP, -1);  /* -1.5 tie: even -> -2, up -> -1 */
    check(-11, 3, RND_HALF_EVEN, -1); check(-11, 3, RND_HALF_UP, -1);  /* -1.375 */
    check(-13, 3, RND_HALF_EVEN, -2); check(-13, 3, RND_HALF_UP, -2);  /* -1.625 */

    /* the two real shifts */
    check((int64_t)1 << 14, 15, RND_HALF_EVEN, 0);  check((int64_t)1 << 14, 15, RND_HALF_UP, 1);
    check((int64_t)3 << 14, 15, RND_HALF_EVEN, 2);  check((int64_t)3 << 14, 15, RND_HALF_UP, 2);
    check((int64_t)1 << 29, 30, RND_HALF_EVEN, 0);  check((int64_t)1 << 29, 30, RND_HALF_UP, 1);

    printf(failures ? "round test: %d FAILED\n" : "round test: all passed\n", failures);
    return failures != 0;
}
