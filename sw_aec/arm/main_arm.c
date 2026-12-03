/*
 * Bare-metal ARM test (Zybo Z7 / Zynq-7000): the Q1.15 LMS filter and the double-talk detector, in C on the
 * ARM, checked against the golden output from the Python model.
 *
 * It runs the detector and the filter on the x[n], d[n] samples in aec_test_data.h and checks that every
 * output e[n] equals the golden one (bit-exact). It also times each sample: at 8 kHz the budget is 125 us.
 *
 * Build in Vitis: add this file, ../lms.c, ../dtd.c and aec_test_data.h (made by ../make_header.py), and put
 * the parent folder (sw_aec) on the include path. lms.c uses calloc, so the heap must be big enough:
 * 2 x taps x 2 bytes (about 1 KB at 256 taps), well under the default 8 KB.
 */
#include "xil_printf.h"
#include "xtime_l.h"

#include "lms.h"
#include "dtd.h"
#include "aec_test_data.h"

static dtd_t dtd;                       /* about 2 KB, kept out of the stack */

/* ticks -> microseconds x 10, so one decimal can be printed without floating point */
static unsigned int us_x10(XTime ticks)
{
    return (unsigned int)((ticks * 10000000ULL) / COUNTS_PER_SECOND);
}

int main(void)
{
    lms_t f;
    int   bad = 0, first_bad = -1;
    XTime total = 0, worst = 0, t0, t1;

    xil_printf("\r\nQ1.15 LMS + double-talk detector on the ARM\r\n");
    xil_printf(" %d samples, %d taps, mu = %d/32768\r\n", AEC_N, AEC_TAPS, AEC_MU_Q15);

    if (dtd_init(&dtd, AEC_DTD_WINDOW, AEC_DTD_HANGOVER, AEC_DTD_NUM, AEC_DTD_DEN, AEC_DTD_FLOOR) ||
        lms_init(&f, AEC_TAPS, AEC_PE_COUNT, AEC_MU_Q15, 0, RND_HALF_EVEN)) {
        xil_printf(" init failed (heap too small?)\r\n");
        while (1);
    }

    for (int k = 0; k < AEC_N; k++) {
        int16_t y, e;

        XTime_GetTime(&t0);
        int freeze = dtd_step(&dtd, aec_x[k], aec_d[k]);     /* double-talk detector */
        lms_step(&f, aec_x[k], aec_d[k], freeze, &y, &e);    /* filter and weight update */
        XTime_GetTime(&t1);

        XTime dt = t1 - t0;
        total += dt;
        if (dt > worst) worst = dt;

        if (e != aec_e_golden[k]) {
            if (first_bad < 0) first_bad = k;
            bad++;
        }
    }

    unsigned int avg = us_x10(total / AEC_N);
    unsigned int max = us_x10(worst);
    unsigned int budget_x10 = (unsigned int)(10000000u / AEC_FS);

    xil_printf("\r\n output e[n] differing from the golden values: %d of %d", bad, AEC_N);
    if (first_bad >= 0) xil_printf("  (first at n = %d)", first_bad);
    xil_printf("\r\n time per sample: average %u.%u us, worst %u.%u us, budget %u.%u us\r\n",
               avg / 10, avg % 10, max / 10, max % 10, budget_x10 / 10, budget_x10 % 10);
    xil_printf(" saturated: y %d, e %d, w %d\r\n", (int)f.sat_y, (int)f.sat_e, (int)f.sat_w);
    xil_printf("\r\n %s\r\n", bad ? "FAIL" : "PASS (bit-exact with the Python model)");

    lms_free(&f);
    while (1);
}
