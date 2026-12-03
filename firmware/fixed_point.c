// qfmt_demo.c - compare fixed-point Q formats (16-bit storage, signed)
// Convention: Qm.n has m integer bits INCLUDING sign, n fractional bits, m+n = 16.
// Build: gcc -O2 -o qfmt_demo qfmt_demo.c -lm
#include <stdio.h>
#include <stdint.h>
#include <math.h>

typedef struct { const char *name; int n; } QFmt;

// float -> fixed (round to nearest, saturate to int16)
static int16_t to_q(double x, int n) {
    double v = round(x * (double)(1 << n));
    if (v > 32767.0)  return INT16_MAX;
    if (v < -32768.0) return INT16_MIN;
    return (int16_t)v;
}

static double from_q(int64_t q, int n) { return (double)q / (double)(1 << n); }

// narrow wide value: add round constant, arithmetic shift right, saturate to 16 bit.
// (>> on negative int64 is arithmetic shift on gcc/clang)
static int16_t narrow(int64_t acc, int shift, int do_round, int *ovf) {
    if (do_round && shift > 0) acc += (int64_t)1 << (shift - 1);
    acc >>= shift;
    if (acc > INT16_MAX) { if (ovf) *ovf = 1; return INT16_MAX; }
    if (acc < INT16_MIN) { if (ovf) *ovf = 1; return INT16_MIN; }
    return (int16_t)acc;
}

// single multiply: shift = na + nb - nout
static int16_t qmul(int16_t a, int na, int16_t b, int nb, int nout, int do_round, int *ovf) {
    int64_t p = (int64_t)a * b;              // full 32-bit product
    return narrow(p, na + nb - nout, do_round, ovf);
}

// change format by shifting (n1 -> n2)
static int16_t qconv(int16_t q, int n1, int n2, int *ovf) {
    int64_t v = q;
    if (n2 > n1) {                            // more fractional bits: shift left
        v <<= (n2 - n1);
        if (v > INT16_MAX) { if (ovf) *ovf = 1; return INT16_MAX; }
        if (v < INT16_MIN) { if (ovf) *ovf = 1; return INT16_MIN; }
        return (int16_t)v;
    }
    return narrow(v, n1 - n2, 1, ovf);        // fewer fractional bits: round + shift
}

int main(void) {
    const QFmt fmts[] = { {"Q1.15", 15}, {"Q4.12", 12}, {"Q8.8", 8} };
    const int NF = 3;

    // ---------- 1. single multiply ----------
    double x = 0.3, y = -0.7, ref = x * y;
    printf("== 1. multiply %.2f * %.2f (true %.6f) ==\n", x, y, ref);
    printf("%-6s %7s %8s %12s %7s %10s %10s\n",
           "fmt", "a", "b", "product", "result", "value", "error");
    for (int i = 0; i < NF; i++) {
        int n = fmts[i].n;
        int16_t a = to_q(x, n), b = to_q(y, n);
        int ovf = 0;
        int16_t r = qmul(a, n, b, n, n, 1, &ovf);
        printf("%-6s %7d %8d %12ld %7d %10.6f %10.2e%s\n", fmts[i].name, a, b,
               (long)((int64_t)a * b), r, from_q(r, n), fabs(from_q(r, n) - ref),
               ovf ? "  OVF" : "");
    }

    // ---------- 2. truncate vs round (Q1.15) ----------
    printf("\n== 2. truncate vs round (Q1.15) ==\n");
    {
        int n = 15; int ovf = 0;
        int16_t a = to_q(x, n), b = to_q(y, n);
        int16_t t = qmul(a, n, b, n, n, 0, &ovf);
        int16_t r = qmul(a, n, b, n, n, 1, &ovf);
        printf("truncate: %d -> %.6f  error %.2e\n", t, from_q(t, n), fabs(from_q(t, n) - ref));
        printf("round   : %d -> %.6f  error %.2e\n", r, from_q(r, n), fabs(from_q(r, n) - ref));
    }

    // ---------- 3. dot product: round each product vs accumulate once ----------
    printf("\n== 3. dot product, L=4, each 0.01*0.01 (Q1.15) ==\n");
    {
        int n = 15, L = 4, ovf = 0;
        int16_t a = to_q(0.01, n), b = to_q(0.01, n);
        int64_t acc = 0; int32_t sum_each = 0;
        for (int i = 0; i < L; i++) {
            acc += (int64_t)a * b;                           // exact, wide accumulator
            sum_each += qmul(a, n, b, n, n, 1, &ovf);        // narrowed every time
        }
        int16_t once = narrow(acc, n, 1, &ovf);
        double truth = L * 0.01 * 0.01;
        printf("true            : %.6e (%.2f LSB)\n", truth, truth * (1 << n));
        printf("round each      : %d LSB  error %.2f LSB\n", sum_each, fabs(sum_each - truth * (1 << n)));
        printf("accumulate once : %d LSB  error %.2f LSB\n", once, fabs(once - truth * (1 << n)));
    }

    // ---------- 4. resolution and range ----------
    printf("\n== 4. representing 0.001 and 100 ==\n");
    const double tests[] = { 0.001, 100.0 };
    for (int t = 0; t < 2; t++) {
        for (int i = 0; i < NF; i++) {
            int16_t q = to_q(tests[t], fmts[i].n);
            printf("%-6s x=%-8.3f -> q=%6d -> %10.6f%s\n", fmts[i].name, tests[t], q,
                   from_q(q, fmts[i].n),
                   (fabs(from_q(q, fmts[i].n) - tests[t]) > 0.5 * tests[t]) ? "   <-- bad" : "");
        }
    }

    // ---------- 5. format conversion is a shift ----------
    printf("\n== 5. convert 0.5 between formats (shift only) ==\n");
    {
        int ovf = 0;
        int16_t q15 = to_q(0.5, 15);
        printf("Q1.15 = %d\n", q15);
        printf("-> Q4.12 = %d (>>3)\n", qconv(q15, 15, 12, &ovf));
        printf("-> Q8.8  = %d (>>7)\n", qconv(q15, 15, 8, &ovf));
        int16_t q88 = to_q(0.5, 8);
        printf("Q8.8  = %d -> Q1.15 = %d (<<7)\n", q88, qconv(q88, 8, 15, &ovf));
    }

    // ---------- 6. the -1 * -1 edge case ----------
    printf("\n== 6. edge case: -1 * -1 in Q1.15 ==\n");
    {
        int ovf = 0;
        int16_t m1 = INT16_MIN;
        int16_t r = qmul(m1, 15, m1, 15, 15, 1, &ovf);
        printf("result %d (%.6f), overflow flag = %d\n", r, from_q(r, 15), ovf);
    }
    return 0;
}