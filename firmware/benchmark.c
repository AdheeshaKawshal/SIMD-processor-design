/*
 * Operation benchmark: ARM alone against ARM + SIMD processor, for different operations and sizes.
 *
 *   VADD, VSUB, VMUL, VMUL.S, VDOT      16 .. 4096 elements
 *   MADD, MSUB, MMUL                    4x4 .. 64x64
 *   MTRANS                              4x4 .. 128x128   (needs a bitstream with transpose)
 *
 * Columns (mean of many runs, in ns):
 *   ARM          plain C on the Cortex-A9, caches on
 *   SIMD run     START to DONE: load from DDR, compute, store to DDR
 *   SIMD total   one whole call: flush the inputs, write the program, START, wait, invalidate the result
 *   speed-up     ARM / SIMD total
 *
 * Vitis: this file with accel.h, driver.c and ops.c.
 * Build with compiler optimisation None (-O0); the table header says which build is running.
 * Every hardware result is compared with the ARM result.
 */
#include "accel.h"
#include "xil_printf.h"
#include "xtime_l.h"

/* ---------------------------------------------------------------- sizes: change them here */
static const int vector_sizes[] = { 16, 64, 256, 1024, 4096 };     /* multiples of 16; above 2047: of 1024 */
static const int matrix_sizes[] = { 4, 8, 16, 32, 64 };            /* n x n */
static const int trans_sizes[]  = { 4, 8, 16, 32, 64, 128 };       /* n x n; 128 x 128 fills a buffer */

#define COUNT(a)  ((int)(sizeof(a) / sizeof((a)[0])))
#define MAXE      16384                                            /* elements of one full local buffer */

/* Operands, ARM result and processor result in DDR, aligned to 32 bytes as the DMA engines need. */
static s16 A[MAXE]     __attribute__((aligned(32)));
static s16 B[MAXE]     __attribute__((aligned(32)));
static s16 R_arm[MAXE] __attribute__((aligned(32)));
static s16 R_hw[MAXE]  __attribute__((aligned(32)));

/* One row of the operation list below; the benchmark runs every row for several sizes. */
typedef struct {
    const char *name;
    u32 op;
    u32 scalar;                                                    /* 1: VMUL.S */
    u32 matrix;                                                    /* 1: sizes are n x n */
} operation_t;

static const operation_t operations[] = {
    { "VADD  ", SIMD_OP_VADD, 0, 0 },
    { "VSUB  ", SIMD_OP_VSUB, 0, 0 },
    { "VMUL  ", SIMD_OP_VMUL, 0, 0 },
    { "VMUL.S", SIMD_OP_VMUL, 1, 0 },
    { "VDOT  ", SIMD_OP_VDOT, 0, 0 },
    { "MADD  ", SIMD_OP_MADD, 0, 1 },
    { "MSUB  ", SIMD_OP_MSUB, 0, 1 },
    { "MMUL  ", SIMD_OP_MMUL, 0, 1 },
    { "MTRANS", SIMD_OP_MTRANS, 0, 1 },
};

/* ---------------------------------------------------------------- the ARM versions
 * Matrices are rows x cols with every row padded to `pitch` elements, as the processor stores them. */
static s16 q15(long long v) { return (s16)((v + 0x4000) >> 15); }  /* round half up, keep 16 bits */

/* The same operations in plain C. They are both the speed reference and the expected result, so they
 * use the same rounding and the same wrap-around as the hardware.
 */
static void arm_elementwise(u32 op, u32 scalar, int rows, int cols, int pitch)
{
    for (int r = 0; r < rows; r++) {
        const s16 *a = A + r * pitch;
        const s16 *b = B + r * pitch;
        s16 *y = R_arm + r * pitch;

        if (op == SIMD_OP_VADD || op == SIMD_OP_MADD)
            for (int c = 0; c < cols; c++) y[c] = (s16)(a[c] + b[c]);
        else if (op == SIMD_OP_VSUB || op == SIMD_OP_MSUB)
            for (int c = 0; c < cols; c++) y[c] = (s16)(a[c] - b[c]);
        else if (scalar) {
            s32 s = A[0];
            for (int c = 0; c < cols; c++) y[c] = (s16)((s * b[c] + 0x4000) >> 15);
        } else
            for (int c = 0; c < cols; c++) y[c] = (s16)(((s32)a[c] * b[c] + 0x4000) >> 15);
    }
}

static void arm_dot(int rows, int cols, int pitch)
{
    long long sum = 0;
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < cols; c++) sum += (s32)A[r * pitch + c] * B[r * pitch + c];
    R_arm[0] = q15(sum);
}

static void arm_mmul(int n, int pitch)                             /* n x n times n x n */
{
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            long long sum = 0;
            for (int k = 0; k < n; k++) sum += (s32)A[i * pitch + k] * B[k * pitch + j];
            R_arm[i * pitch + j] = q15(sum);
        }
}

static void arm_transpose(int n, int pitch)                        /* n x n */
{
    for (int r = 0; r < n; r++)
        for (int c = 0; c < n; c++) R_arm[c * pitch + r] = A[r * pitch + c];
}

/* Runs the ARM version of one operation. */
static void run_arm(const operation_t *o, int rows, int cols, int pitch)
{
    if (o->op == SIMD_OP_MTRANS)    arm_transpose(rows, pitch);
    else if (o->op == SIMD_OP_VDOT) arm_dot(rows, cols, pitch);
    else if (o->op == SIMD_OP_MMUL) arm_mmul(rows, pitch);
    else                            arm_elementwise(o->op, o->scalar, rows, cols, pitch);
    __asm__ volatile("" ::: "memory");                             /* the repetitions must not be merged */
}

/* ---------------------------------------------------------------- helpers */
/* Small pseudo-random generator for the test data (the same data in every run). */
static u32 rng = 0x2545F491u;
static s16 rnd16(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (s16)(rng >> 8); }

static u64 timer_cost;                                             /* ticks of one pair of timer reads */

/* Reading the timer takes time itself. Its average cost is measured once and subtracted later. */
static void measure_timer(void)
{
    XTime a, b;
    u64 sum = 0;
    for (int i = 0; i < 1000; i++) { XTime_GetTime(&a); XTime_GetTime(&b); sum += b - a; }
    timer_cost = sum / 1000;
}

/* mean time in ns: `ticks` measured with `pairs` pairs of timer reads, over `reps` repetitions */
static u32 to_ns(u64 ticks, u32 pairs, u32 reps)
{
    u64 own = timer_cost * pairs;
    ticks = ticks > own ? ticks - own : 0;
    return (u32)((ticks * 1000000000ull) / ((u64)COUNTS_PER_SECOND * reps));
}

static void put_num(u32 v, int width)                              /* right aligned unsigned number */
{
    char buf[12];
    int n = 0;
    do { buf[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static void touch(volatile s16 *p, int n) { for (int i = 0; i < n; i++) p[i] = p[i]; }   /* make the lines dirty */

static void print_size(const operation_t *o, int size)
{
    if (!o->matrix) { put_num((u32)size, 8); return; }
    xil_printf(size < 100 ? "   " : " ");
    put_num((u32)size, 2);
    xil_printf("x");
    put_num((u32)size, 0);
    if (size < 10) xil_printf(" ");
}

/* ---------------------------------------------------------------- one line of the table */
/* Measures one operation at one size:
 *   1. fill the operands with random data
 *   2. build the program
 *   3. time the ARM version (many repetitions)
 *   4. time the processor: flush + load program, run, invalidate
 *   5. compare the two results and print one line of the table
 * Returns 1 if anything failed.
 */
static int bench_one(const operation_t *o, int size, int reps)
{
    u32 rows = (u32)size, cols = (u32)size;

    if (!o->matrix && simd_vector_shape((u32)size, &rows, &cols) != SIMD_OK) {
        xil_printf(" %s: unsupported vector size %d\r\n", o->name, size);
        return 1;
    }

    int pitch = (int)SIMD_PITCH(cols);
    u32 ar = o->scalar ? 1 : rows;                                 /* shape of operand A */
    u32 ac = o->scalar ? 1 : cols;
    u32 rr = (o->op == SIMD_OP_VDOT) ? 1 : rows;                   /* shape of the result */
    u32 rc = (o->op == SIMD_OP_VDOT) ? 1 : cols;

    if (rows * (u32)pitch > MAXE) {
        xil_printf(" %s: size %d does not fit the arrays\r\n", o->name, size);
        return 1;
    }

    u32 a_bytes = simd_words(ar, ac) * 32u;
    u32 b_bytes = o->op == SIMD_OP_MTRANS ? 0 : simd_words(rows, cols) * 32u;   /* transpose: one source */
    u32 r_bytes = simd_words(rr, rc) * 32u;

    for (int r = 0; r < (int)rows; r++)
        for (int c = 0; c < pitch; c++) {
            int i = r * pitch + c;
            A[i] = (c < (int)cols) ? rnd16() : 0;
            B[i] = (c < (int)cols) ? rnd16() : 0;
            R_hw[i] = (s16)0x5A5A;
        }

    simd_prog_t prog;
    int status = o->op == SIMD_OP_MTRANS
               ? simd_gen_transpose(&prog, (u32)(UINTPTR)A, (u32)(UINTPTR)R_hw, rows, cols)
               : simd_gen_compute(&prog, o->op, o->scalar, (u32)(UINTPTR)A, ar, ac,
                                  (u32)(UINTPTR)B, rows, cols, (u32)(UINTPTR)R_hw);
    if (status != SIMD_OK) {
        xil_printf(" %s: cannot build the program: %s\r\n", o->name, simd_strerror(status));
        return 1;
    }

    /* t0..t1: flush and program write    t1..t2: START to DONE    t2..t3: invalidate
     * SIMD run = t2 - t1, SIMD total = t3 - t0.
     */
    XTime t0, t1, t2, t3;
    u64 sum_run = 0, sum_total = 0;

    /* ARM: one pair of timer reads around all repetitions */
    run_arm(o, (int)rows, (int)cols, pitch);                       /* warm the caches */
    XTime_GetTime(&t0);
    for (int r = 0; r < reps; r++) run_arm(o, (int)rows, (int)cols, pitch);
    XTime_GetTime(&t1);
    u32 ns_arm = to_ns(t1 - t0, 1, (u32)reps);

    /* SIMD */
    simd_flush(R_hw, sizeof R_hw);                                 /* no dirty result line may overwrite DMA data */
    for (int r = 0; r < reps; r++) {
        touch(A, (int)(a_bytes / 2));                              /* untimed: inputs in the cache, as in real use */
        touch(B, (int)(b_bytes / 2));

        XTime_GetTime(&t0);
        simd_flush(A, a_bytes);
        if (b_bytes) simd_flush(B, b_bytes);
        status = simd_load_program(&prog);
        XTime_GetTime(&t1);
        if (status == SIMD_OK) { simd_start(); status = simd_wait(100000000u); }
        XTime_GetTime(&t2);
        simd_invalidate(R_hw, r_bytes);
        XTime_GetTime(&t3);

        if (status != SIMD_OK) {
            xil_printf(" %s size %d: %s, processor error code %d\r\n", o->name, size,
                       simd_strerror(status), (int)simd_get_error());
            simd_clear_error();
            return 1;
        }
        sum_run   += t2 - t1;
        sum_total += t3 - t0;
    }

    /* Compare every element of the result with the ARM result. */
    int wrong = 0;
    for (int r = 0; r < (int)rr; r++)
        for (int c = 0; c < (int)rc; c++)
            wrong += (R_hw[r * pitch + c] != R_arm[r * pitch + c]);
    if (o->op == SIMD_OP_MTRANS)                                   /* the padding of the result has to be 0 */
        for (int r = 0; r < (int)rr; r++)
            for (int c = (int)rc; c < pitch; c++) wrong += (R_hw[r * pitch + c] != 0);

    u32 ns_run   = to_ns(sum_run, (u32)reps, (u32)reps);           /* one pair per run */
    u32 ns_total = to_ns(sum_total, 3u * (u32)reps, (u32)reps);    /* the reads at t1, t2 and t3 lie inside */
    u32 x100     = ns_total ? (u32)(((u64)ns_arm * 100u) / ns_total) : 0;

    xil_printf(" %s ", o->name);
    print_size(o, size);
    put_num(ns_arm, 12);
    put_num(ns_run, 12);
    put_num(ns_total, 12);
    put_num(x100 / 100, 7);
    xil_printf(".%d%d", (int)((x100 / 10) % 10), (int)(x100 % 10));
    if (wrong) xil_printf("   FAIL (%d wrong)\r\n", wrong);
    else       xil_printf("   ok\r\n");
    return wrong != 0;
}

/* fewer repetitions for the slow cases */
static int repetitions(const operation_t *o, int size)
{
    if (o->op == SIMD_OP_MTRANS) return size >= 64 ? 100 : 500;
    if (o->op == SIMD_OP_MMUL) return size >= 64 ? 20 : size >= 32 ? 100 : 500;
    if (o->matrix)             return size >= 64 ? 100 : 500;
    return size > 1024 ? 100 : 500;
}

/* Goes through all operations and sizes and returns the number of failed cases. */
static int benchmark_run(void)
{
    int failures = 0;

    measure_timer();

#ifdef __OPTIMIZE__
    xil_printf("\r\n Benchmark (ARM code compiled WITH optimisation). Times in ns.\r\n");
#else
    xil_printf("\r\n Benchmark (ARM code compiled without optimisation). Times in ns.\r\n");
#endif
    xil_printf("\r\n op         size         ARM    SIMD run  SIMD total  speed-up  check\r\n");
    xil_printf(" -----------------------------------------------------------------------\r\n");

    for (int k = 0; k < COUNT(operations); k++) {
        const operation_t *o = &operations[k];
        const int *sizes = o->matrix ? matrix_sizes : vector_sizes;
        int count = o->matrix ? COUNT(matrix_sizes) : COUNT(vector_sizes);
        if (o->op == SIMD_OP_MTRANS) { sizes = trans_sizes; count = COUNT(trans_sizes); }

        for (int s = 0; s < count; s++)
            failures += bench_one(o, sizes[s], repetitions(o, sizes[s]));
        xil_printf("\r\n");
    }
    return failures;
}

/* The application stops in an endless loop at the end, as there is no operating system to return to. */
int main(void)
{
    xil_printf("\r\n SIMD processor: operation benchmark\r\n");
    if (simd_busy()) {
        xil_printf(" the processor is still busy (a JUMP loop is waiting): reset the PL and run again\r\n");
        while (1);
    }

    int failures = benchmark_run();

    if (failures) xil_printf("\r\n %d CHECK(S) FAILED\r\n", failures);
    else          xil_printf("\r\n ALL CHECKS PASSED\r\n");
    while (1);
}
