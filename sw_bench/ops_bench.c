/*
 * Vector and matrix operation benchmark (Zybo Z7 / Zynq-7000), bare metal:  ARM alone  against  ARM + SIMD processor.
 *
 * Operations   VADD, VSUB, VMUL (element-wise), VMUL.S (scalar x vector), VDOT      16 .. 4096 elements
 *              MADD, MSUB                                                           4x4 .. 64x64
 *              MMUL (matrix x matrix)                                               4x4 .. 64x64
 *
 * Both sides do the same arithmetic on the same random 16-bit data: add / subtract wrap, products are Q1.15 with
 * round half up (a dot product or matrix product rounds once, after the sum). Every hardware result is compared
 * with the ARM result.
 *
 * Three times per line (mean of many runs):
 *   ARM          plain C on the Cortex-A9, caches on, no NEON / no auto-vectorisation
 *   SIMD run     START to DONE: load from DDR, compute, store to DDR
 *   SIMD total   what an application pays for one call: flush the inputs out of the cache, write the program,
 *                START, wait, invalidate the result
 * speed-up = ARM / SIMD total   (above 1.00 the processor helps, below 1.00 it is slower)
 * Before every SIMD run the inputs are written again (untimed), so they are in the ARM cache as after real use.
 *
 * Vitis: this file plus sw_lib/simd.h, simd_driver.c, simd_ops.c. Optimisation -O2. Only one file with main().
 */
#include "xil_types.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd.h"

#define MAXE 4096                                /* elements: 1024 words, one full buffer */

static s16 A[MAXE]     __attribute__((aligned(32)));
static s16 B[MAXE]     __attribute__((aligned(32)));
static s16 R_arm[MAXE] __attribute__((aligned(32)));
static s16 R_hw[MAXE]  __attribute__((aligned(32)));

enum { K_VADD, K_VSUB, K_VMUL, K_VMULS, K_VDOT, K_MADD, K_MSUB, K_MMUL, K_COUNT };

static const char *const kname[K_COUNT] = {
    "VADD    vector add          ", "VSUB    vector subtract     ", "VMUL    element-wise product",
    "VMUL.S  scalar x vector     ", "VDOT    dot product         ", "MADD    matrix add          ",
    "MSUB    matrix subtract     ", "MMUL    matrix multiply     " };

static const u32 kop[K_COUNT] = { SIMD_OP_VADD, SIMD_OP_VSUB, SIMD_OP_VMUL, SIMD_OP_VMUL, SIMD_OP_VDOT,
                                  SIMD_OP_MADD, SIMD_OP_MSUB, SIMD_OP_MMUL };

/* ------------------------------------------------------------------ the ARM versions */
#define PLAIN __attribute__((noinline, optimize("no-tree-vectorize")))
static inline s16 q15(long long v) { return (s16)((v + 0x4000) >> 15); }    /* round half up, keep 16 bits */

PLAIN static void arm_add(int n)  { for (int i = 0; i < n; i++) R_arm[i] = (s16)(A[i] + B[i]); }
PLAIN static void arm_sub(int n)  { for (int i = 0; i < n; i++) R_arm[i] = (s16)(A[i] - B[i]); }
PLAIN static void arm_mul(int n)  { for (int i = 0; i < n; i++) R_arm[i] = (s16)(((s32)A[i] * B[i] + 0x4000) >> 15); }
PLAIN static void arm_muls(int n) { s32 s = A[0]; for (int i = 0; i < n; i++) R_arm[i] = (s16)((s * B[i] + 0x4000) >> 15); }

PLAIN static void arm_dot(int n)
{
    long long sum = 0;
    for (int i = 0; i < n; i++) sum += (s32)A[i] * B[i];
    R_arm[0] = q15(sum);
    R_arm[1] = R_arm[2] = R_arm[3] = 0;          /* the other lanes of the hardware's result word */
}

PLAIN static void arm_mmul(int n)                /* n x n times n x n */
{
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            long long sum = 0;
            for (int k = 0; k < n; k++) sum += (s32)A[i * n + k] * B[k * n + j];
            R_arm[i * n + j] = q15(sum);
        }
}

static void run_arm(int kind, int elems, int n)
{
    switch (kind) {
    case K_VADD: case K_MADD: arm_add(elems);  break;
    case K_VSUB: case K_MSUB: arm_sub(elems);  break;
    case K_VMUL:              arm_mul(elems);  break;
    case K_VMULS:             arm_muls(elems); break;
    case K_VDOT:              arm_dot(elems);  break;
    default:                  arm_mmul(n);     break;
    }
    __asm__ volatile("" ::: "memory");           /* the repetitions must not be merged */
}

/* ------------------------------------------------------------------ helpers */
static u32 rng = 0x2545F491u;
static s16 rnd16(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (s16)(rng >> 8); }

static u64 timer_cost;

static void measure_timer(void)
{
    XTime a, b;
    u64 sum = 0;
    for (int i = 0; i < 1000; i++) { XTime_GetTime(&a); XTime_GetTime(&b); sum += b - a; }
    timer_cost = sum / 1000;
}

static u32 to_ns(u64 ticks, u32 count)
{
    u64 own = timer_cost * count;
    ticks = ticks > own ? ticks - own : 0;
    return (u32)((ticks * 1000000000ull) / ((u64)COUNTS_PER_SECOND * count));
}

static void put_num(u32 v, int width)            /* right aligned unsigned number */
{
    char buf[12];
    int n = 0;
    do { buf[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static void touch(volatile s16 *p, int n) { for (int i = 0; i < n; i++) p[i] = p[i]; }   /* make the lines dirty */

/* ------------------------------------------------------------------ one line of the table */
static int failures = 0;

static void bench(int kind, int rows, int cols, int reps)
{
    int elems   = rows * cols;
    int matrix  = (kind >= K_MADD);
    int a_elems = (kind == K_VMULS) ? 4 : elems;               /* a scalar occupies one word */
    int r_elems = (kind == K_VDOT) ? 4 : elems;
    simd_prog_t p;
    XTime t0, t1, t2, t3;
    u64 sum_arm = 0, sum_run = 0, sum_total = 0;

    for (int i = 0; i < elems; i++) { A[i] = rnd16(); B[i] = rnd16(); R_hw[i] = (s16)0x5A5A; }

    /* d0 = A (pool A), d1 = B (pool B), d2 = result (output buffer) */
    simd_prog_init(&p);
    int rc = simd_emit_desc(&p, 0, (u32)(UINTPTR)A, 0, 0, (kind == K_VMULS) ? 1 : rows, (kind == K_VMULS) ? 1 : cols);
    if (!rc) rc = simd_emit_desc(&p, 1, (u32)(UINTPTR)B, 0, 0, rows, cols);
    if (!rc) rc = simd_emit_dst(&p, 2, (u32)(UINTPTR)R_hw, 0, 0, 0);
    if (!rc) rc = simd_emit(&p, SIMD_I_LOAD_PAIR(0, 1));
    if (!rc) rc = simd_emit(&p, (kind == K_VMULS) ? SIMD_I_COMP_S(kop[kind], 2, 0, 1) : SIMD_I_COMP(kop[kind], 2, 0, 1));
    if (!rc) rc = simd_emit(&p, SIMD_I_STORE(2));
    if (!rc) rc = simd_emit(&p, SIMD_I_WAIT_IDLE(2));
    if (rc) { xil_printf(" cannot build the program: %s\r\n", simd_strerror(rc)); failures++; return; }

    /* ARM */
    run_arm(kind, elems, rows);                                /* warm the caches */
    XTime_GetTime(&t0);
    for (int r = 0; r < reps; r++) run_arm(kind, elems, rows);
    XTime_GetTime(&t1);
    sum_arm = t1 - t0;

    /* SIMD */
    Xil_DCacheFlushRange((INTPTR)R_hw, sizeof R_hw);           /* no dirty result line may overwrite the DMA's data */
    for (int r = 0; r < reps; r++) {
        touch(A, a_elems);
        touch(B, elems);

        XTime_GetTime(&t0);
        Xil_DCacheFlushRange((INTPTR)A, a_elems * 2);
        Xil_DCacheFlushRange((INTPTR)B, elems * 2);
        rc = simd_load_program(&p);
        XTime_GetTime(&t1);
        if (!rc) { simd_start(); rc = simd_wait(100000000u); }
        XTime_GetTime(&t2);
        Xil_DCacheInvalidateRange((INTPTR)R_hw, r_elems * 2);
        XTime_GetTime(&t3);

        if (rc) {
            xil_printf(" %s %d x %d: %s, processor error code %d\r\n", kname[kind], rows, cols, simd_strerror(rc), (int)simd_get_error());
            simd_clear_error();
            failures++;
            return;
        }
        sum_run   += t2 - t1;
        sum_total += (t3 - t0);
    }

    int bad = 0;
    for (int i = 0; i < r_elems; i++) bad += (R_hw[i] != R_arm[i]);
    if (bad) failures++;

    u32 ns_arm   = to_ns(sum_arm, (u32)reps);                  /* one timer pair around all repetitions */
    u32 ns_run   = to_ns(sum_run, (u32)reps);
    u32 ns_total = to_ns(sum_total > 2 * timer_cost * reps ? sum_total - 2 * timer_cost * reps : 0, (u32)reps);
    u32 x100     = ns_total ? (u32)(((u64)ns_arm * 100u) / ns_total) : 0;

    xil_printf(" %s ", kname[kind]);
    if (matrix) { put_num((u32)rows, 4); xil_printf("x"); put_num((u32)cols, 0); if (cols < 10) xil_printf(" "); }
    else        { put_num((u32)elems, 7); }
    put_num(ns_arm, 11);
    put_num(ns_run, 11);
    put_num(ns_total, 11);
    put_num(x100 / 100, 7);
    xil_printf(".%d%d", (int)((x100 / 10) % 10), (int)(x100 % 10));
    if (bad) xil_printf("   FAIL (%d wrong)\r\n", bad);
    else     xil_printf("   ok\r\n");
}

int main(void)
{
    static const int vsize[5] = { 16, 64, 256, 1024, 4096 };
    static const int msize[5] = { 4, 8, 16, 32, 64 };

    xil_printf("\r\n Vector / matrix benchmark: ARM (plain C) against ARM + SIMD processor. Times in ns per operation.\r\n");
    if (simd_busy()) {
        xil_printf(" the SIMD processor is still busy (a JUMP loop is waiting): reset the PL and run again\r\n");
        while (1);
    }
    measure_timer();

    xil_printf("\r\n operation                      size        ARM   SIMD run SIMD total  speed-up  check\r\n");
    xil_printf(" -----------------------------------------------------------------------------------------\r\n");
    for (int kind = K_VADD; kind <= K_VDOT; kind++) {
        for (int s = 0; s < 5; s++) {
            int n = vsize[s];
            int rows = (n > 1024) ? n / 1024 : 1;              /* a row holds at most 2047 elements */
            bench(kind, rows, n / rows, n > 1024 ? 100 : 500);
        }
        xil_printf("\r\n");
    }
    for (int kind = K_MADD; kind <= K_MMUL; kind++) {
        for (int s = 0; s < 5; s++) {
            int n = msize[s];
            int reps = (kind == K_MMUL) ? (n >= 64 ? 20 : n >= 32 ? 100 : 500) : (n >= 64 ? 100 : 500);
            bench(kind, n, n, reps);
        }
        xil_printf("\r\n");
    }

    if (failures == 0) xil_printf(" all hardware results equal the ARM results\r\n");
    else               xil_printf(" %d line(s) FAILED\r\n", failures);
    while (1);
}
