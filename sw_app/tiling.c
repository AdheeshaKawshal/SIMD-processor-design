/*
 * Tiling application: operations on data that is larger than the local buffers (1024 words = 16384 elements),
 * cut into tiles by the ARM, and compared with the ARM alone.
 *
 *   VADD   32K .. 128K elements    one library call per block of 16384 elements
 *   VDOT   32K .. 128K elements    one dot product per block, the ARM adds the partial results
 *   MMUL   128x128, 256x256        64x64 tiles, loaded from the big matrices with SET_STRIDE
 *   MTRANS 256x256, 512x512        128x128 tiles, loaded and stored with SET_STRIDE (needs a bitstream
 *                                  with transpose; exact, no rounding)
 *
 * Rounding: every partial result is narrowed to 16 bits before it is added, so VDOT and MMUL can differ by a few
 * LSB from a computation that rounds only once. "check" compares the processor with an ARM reference that rounds
 * in the same places (must match exactly); "max diff" is the distance from rounding once.
 *
 * Times are in us. ARM: plain C, rounding once, no tiling. SIMD: the whole tiled operation, with cache handling.
 *
 * Vitis: this file with accel.h, driver.c and ops.c; optimisation None (-O0).
 */
#include "accel.h"
#include "xil_printf.h"
#include "xtime_l.h"

#define ALIGNED   __attribute__((aligned(32)))
#define TRY(x)    do { int rc_ = (x); if (rc_) return rc_; } while (0)
#define ADDR(p)   ((u32)(UINTPTR)(p))

#define BLOCK     16384u                      /* elements of one full buffer */
#define MAX_VEC   131072u
#define MAX_N     256u
#define T         64u                         /* matrix tile: T x T elements */
#define TW        (T * T / SIMD_LANES)        /* words of one tile: 256 */

static s16 va[MAX_VEC] ALIGNED, vb[MAX_VEC] ALIGNED;
static s16 vr_arm[MAX_VEC] ALIGNED, vr_hw[MAX_VEC] ALIGNED;
static s16 dot_word[16] ALIGNED;

static s16 ma[MAX_N * MAX_N] ALIGNED, mb[MAX_N * MAX_N] ALIGNED;
static s16 mc_hw[MAX_N * MAX_N] ALIGNED;
static s16 mc_once[MAX_N * MAX_N];            /* ARM, rounded once */
static s16 mc_tiled[MAX_N * MAX_N];           /* ARM, rounded per K tile: what the processor must give */
static s16 part0[T * T] ALIGNED, part1[T * T] ALIGNED;  /* partial result tiles in DDR; only the DMAs use them */

static s16 q15(long long v) { return (s16)((v + 0x4000) >> 15); }

static u32 rng = 0x2545F491u;
static u32 rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static s16 rnd_range(int limit) { return (s16)((int)((rnd() >> 8) % (u32)(2 * limit + 1)) - limit); }

static u32 to_us(u64 ticks, u32 reps) { return (u32)((ticks * 1000000ull) / ((u64)COUNTS_PER_SECOND * reps)); }

static void put_num(u32 v, int width)
{
    char buf[12];
    int n = 0;
    do { buf[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static void put_line(const char *name, u32 size, u32 tiles, u64 t_arm, u32 arm_reps, u64 t_hw, u32 hw_reps,
                     u32 wrong, int max_diff)
{
    u32 x100 = t_hw ? (u32)((t_arm * hw_reps * 100ull) / (t_hw * arm_reps)) : 0;

    xil_printf(" %s", name);
    put_num(size, 9);
    put_num(tiles, 7);
    put_num(to_us(t_arm, arm_reps), 10);
    put_num(to_us(t_hw, hw_reps), 10);
    put_num(x100 / 100, 7);
    xil_printf(".%d%d", (int)((x100 / 10) % 10), (int)(x100 % 10));
    if (max_diff < 0) xil_printf("         -");
    else              put_num((u32)max_diff, 10);
    if (wrong) xil_printf("   FAIL (%d wrong)\r\n", (int)wrong);
    else       xil_printf("   ok\r\n");
}

static int failed(const char *what, int rc)
{
    xil_printf(" %s: %s, processor error code %d\r\n", what, simd_strerror(rc), (int)simd_get_error());
    simd_clear_error();
    return 1;
}

/* ---------------------------------------------------------------- vector addition */
static void arm_vadd(u32 n)
{
    for (u32 i = 0; i < n; i++) vr_arm[i] = (s16)(va[i] + vb[i]);
    __asm__ volatile("" ::: "memory");
}

static int tiled_vadd(u32 n)
{
    for (u32 o = 0; o < n; o += BLOCK)
        TRY(simd_vadd((const u16 *)&va[o], (const u16 *)&vb[o], (u16 *)&vr_hw[o], BLOCK));
    return SIMD_OK;
}

static int test_vadd(u32 n, u32 reps)
{
    XTime t0, t1;
    u64 t_arm, t_hw = 0;

    for (u32 i = 0; i < n; i++) { va[i] = (s16)(rnd() >> 8); vb[i] = (s16)(rnd() >> 8); vr_hw[i] = 0x5A5A; }

    XTime_GetTime(&t0);
    for (u32 r = 0; r < reps; r++) arm_vadd(n);
    XTime_GetTime(&t1);
    t_arm = t1 - t0;

    for (u32 r = 0; r < reps; r++) {
        XTime_GetTime(&t0);
        int rc = tiled_vadd(n);
        XTime_GetTime(&t1);
        if (rc) return failed("VADD", rc);
        t_hw += t1 - t0;
    }

    u32 wrong = 0;
    for (u32 i = 0; i < n; i++) wrong += vr_hw[i] != vr_arm[i];
    put_line("VADD", n, n / BLOCK, t_arm, reps, t_hw, reps, wrong, -1);
    return wrong != 0;
}

/* ---------------------------------------------------------------- dot product */
static s16 arm_dot(u32 n)                               /* rounded once */
{
    long long sum = 0;
    for (u32 i = 0; i < n; i++) sum += (s32)va[i] * vb[i];
    __asm__ volatile("" ::: "memory");
    return q15(sum);
}

static s16 arm_dot_blocks(u32 n)                        /* rounded per block, as the tiled operation does */
{
    s32 total = 0;
    for (u32 o = 0; o < n; o += BLOCK) {
        long long sum = 0;
        for (u32 i = o; i < o + BLOCK; i++) sum += (s32)va[i] * vb[i];
        total += q15(sum);
    }
    return (s16)total;
}

static int tiled_vdot(u32 n, s16 *result)
{
    s32 total = 0;
    for (u32 o = 0; o < n; o += BLOCK) {
        TRY(simd_vdot((const u16 *)&va[o], (const u16 *)&vb[o], (u16 *)dot_word, BLOCK));
        total += dot_word[0];
    }
    *result = (s16)total;
    return SIMD_OK;
}

static int test_vdot(u32 n, u32 reps)
{
    XTime t0, t1;
    u64 t_arm, t_hw = 0;
    volatile s16 once = 0;
    s16 hw = 0;

    /* small values, so that the sum over 131072 elements stays inside Q1.15 */
    for (u32 i = 0; i < n; i++) { va[i] = rnd_range(1024); vb[i] = rnd_range(1024); }

    XTime_GetTime(&t0);
    for (u32 r = 0; r < reps; r++) once = arm_dot(n);
    XTime_GetTime(&t1);
    t_arm = t1 - t0;

    for (u32 r = 0; r < reps; r++) {
        XTime_GetTime(&t0);
        int rc = tiled_vdot(n, &hw);
        XTime_GetTime(&t1);
        if (rc) return failed("VDOT", rc);
        t_hw += t1 - t0;
    }

    s16 expected = arm_dot_blocks(n);
    int diff = hw - once;
    put_line("VDOT", n, n / BLOCK, t_arm, reps, t_hw, reps, hw != expected, diff < 0 ? -diff : diff);
    return hw != expected;
}

/* ---------------------------------------------------------------- matrix multiplication
 * C(i,j) = sum over k of A(i,k) x B(k,j), all tiles T x T. One program handles two K tiles:
 *
 *   descriptors            local buffer (word address)
 *     d0, d1   A(i,k0), A(i,k1)     A, 0 and TW
 *     d2, d3   B(k0,j), B(k1,j)     B, 0 and TW
 *     d4       P0 = A(i,k0) B(k0,j) A, 2 TW
 *     d5       P1 = A(i,k1) B(k1,j) B, 2 TW
 *     d6       P0 + P1              output buffer, stored to C or to a partial tile in DDR
 *     d7, d8   two partial tiles    A, 0 and B, 0       (merge program, only when there are more than 2 K tiles)
 *     d9       their sum            output buffer
 */
static int mm_setup(u32 n)
{
    simd_prog_t p;

    simd_prog_init(&p);
    TRY(simd_emit_desc(&p, 0, ADDR(ma), 0,  n / SIMD_LANES, T, T));
    TRY(simd_emit_desc(&p, 1, ADDR(ma), TW, n / SIMD_LANES, T, T));
    TRY(simd_emit_desc(&p, 2, ADDR(mb), 0,  n / SIMD_LANES, T, T));
    TRY(simd_emit_desc(&p, 3, ADDR(mb), TW, n / SIMD_LANES, T, T));
    TRY(simd_run(&p));

    simd_prog_init(&p);
    TRY(simd_emit_dst(&p, 4, 0, 2 * TW, 1, 0));
    TRY(simd_emit_dst(&p, 5, 0, 2 * TW, 2, 0));
    TRY(simd_emit_dst(&p, 6, ADDR(part0), 0, 0, 0));
    TRY(simd_emit_desc(&p, 7, ADDR(part0), 0, 0, T, T));
    TRY(simd_emit_desc(&p, 8, ADDR(part1), 0, 0, T, T));
    TRY(simd_emit_dst(&p, 9, ADDR(part0), 0, 0, 0));
    return simd_run(&p);
}

static int emit_addr(simd_prog_t *p, u32 d, u32 addr)
{
    TRY(simd_emit(p, SIMD_I_DDR_HI(d, addr)));
    return simd_emit(p, SIMD_I_DDR_LO(d, addr));
}

static int mm_pair(u32 n, u32 i, u32 j, u32 k, u32 dst, u32 dst_stride)
{
    simd_prog_t p;

    simd_prog_init(&p);
    TRY(emit_addr(&p, 0, ADDR(&ma[i * n + k])));
    TRY(emit_addr(&p, 1, ADDR(&ma[i * n + k + T])));
    TRY(emit_addr(&p, 2, ADDR(&mb[k * n + j])));
    TRY(emit_addr(&p, 3, ADDR(&mb[(k + T) * n + j])));
    TRY(emit_addr(&p, 6, dst));
    TRY(simd_emit(&p, SIMD_I_STRIDE(6, dst_stride)));
    TRY(simd_emit(&p, SIMD_I_LOAD_PAIR(0, 2)));
    TRY(simd_emit(&p, SIMD_I_LOAD_PAIR(1, 3)));
    TRY(simd_emit(&p, SIMD_I_COMP(SIMD_OP_MMUL, 4, 0, 2)));
    TRY(simd_emit(&p, SIMD_I_COMP(SIMD_OP_MMUL, 5, 1, 3)));
    TRY(simd_emit(&p, SIMD_I_COMP(SIMD_OP_MADD, 6, 4, 5)));
    TRY(simd_emit(&p, SIMD_I_STORE(6)));
    TRY(simd_emit(&p, SIMD_I_WAIT_IDLE(6)));
    return simd_run(&p);
}

static int mm_merge(u32 dst, u32 dst_stride)           /* dst = part0 + part1 */
{
    simd_prog_t p;

    simd_prog_init(&p);
    TRY(emit_addr(&p, 9, dst));
    TRY(simd_emit(&p, SIMD_I_STRIDE(9, dst_stride)));
    TRY(simd_emit(&p, SIMD_I_LOAD_PAIR(7, 8)));
    TRY(simd_emit(&p, SIMD_I_COMP(SIMD_OP_MADD, 9, 7, 8)));
    TRY(simd_emit(&p, SIMD_I_STORE(9)));
    TRY(simd_emit(&p, SIMD_I_WAIT_IDLE(9)));
    return simd_run(&p);
}

/* n must be a multiple of 2 T */
static int tiled_mmul(u32 n)
{
    u32 bytes = n * n * 2u;
    u32 c_stride = n / SIMD_LANES;

    simd_flush(ma, bytes);
    simd_flush(mb, bytes);
    simd_flush(mc_hw, bytes);
    TRY(mm_setup(n));

    for (u32 i = 0; i < n; i += T)
        for (u32 j = 0; j < n; j += T) {
            u32 c = ADDR(&mc_hw[i * n + j]);

            if (n == 2 * T) {                           /* one pair of K tiles: straight into C */
                TRY(mm_pair(n, i, j, 0, c, c_stride));
                continue;
            }
            TRY(mm_pair(n, i, j, 0, ADDR(part0), 0));
            for (u32 k = 2 * T; k < n; k += 2 * T) {
                int last = (k + 2 * T >= n);
                TRY(mm_pair(n, i, j, k, ADDR(part1), 0));
                TRY(mm_merge(last ? c : ADDR(part0), last ? c_stride : 0));
            }
        }

    simd_invalidate(mc_hw, bytes);
    return SIMD_OK;
}

static void arm_mmul(u32 n)                             /* rounded once, no tiling */
{
    for (u32 i = 0; i < n; i++)
        for (u32 j = 0; j < n; j++) {
            long long sum = 0;
            for (u32 k = 0; k < n; k++) sum += (s32)ma[i * n + k] * mb[k * n + j];
            mc_once[i * n + j] = q15(sum);
        }
    __asm__ volatile("" ::: "memory");
}

static void arm_mmul_reference(u32 n)                   /* rounded per K tile */
{
    for (u32 i = 0; i < n; i++)
        for (u32 j = 0; j < n; j++) {
            s32 total = 0;
            for (u32 kt = 0; kt < n; kt += T) {
                long long sum = 0;
                for (u32 k = kt; k < kt + T; k++) sum += (s32)ma[i * n + k] * mb[k * n + j];
                total += q15(sum);
            }
            mc_tiled[i * n + j] = (s16)total;
        }
}

static int test_mmul(u32 n, u32 arm_reps, u32 reps)
{
    XTime t0, t1;
    u64 t_arm, t_hw = 0;

    /* values in -0.244 .. +0.244, so the sums do not wrap */
    for (u32 i = 0; i < n * n; i++) { ma[i] = rnd_range(8000); mb[i] = rnd_range(8000); mc_hw[i] = 0x5A5A; }

    XTime_GetTime(&t0);
    for (u32 r = 0; r < arm_reps; r++) arm_mmul(n);
    XTime_GetTime(&t1);
    t_arm = t1 - t0;

    for (u32 r = 0; r < reps; r++) {
        XTime_GetTime(&t0);
        int rc = tiled_mmul(n);
        XTime_GetTime(&t1);
        if (rc) return failed("MMUL", rc);
        t_hw += t1 - t0;
    }

    arm_mmul_reference(n);
    u32 wrong = 0;
    int max_diff = 0;
    for (u32 i = 0; i < n * n; i++) {
        wrong += mc_hw[i] != mc_tiled[i];
        int d = mc_hw[i] - mc_once[i];
        if (d < 0) d = -d;
        if (d > max_diff) max_diff = d;
    }
    put_line("MMUL", n, (n / T) * (n / T), t_arm, arm_reps, t_hw, reps, wrong, max_diff);
    return wrong != 0;
}

/* ---------------------------------------------------------------- transpose
 * Tile (i, j) of A, transposed, is tile (j, i) of the result. Both are tiles of a big matrix, so the load and
 * the store use the big matrix's row pitch. One program per tile; descriptors d0 = source tile, d2 = result tile.
 */
#define TT        128u                        /* a 128 x 128 tile fills a buffer */
#define MAX_TN    512u

static s16 ta[MAX_TN * MAX_TN] ALIGNED;
static s16 tr_hw[MAX_TN * MAX_TN] ALIGNED;
static s16 tr_arm[MAX_TN * MAX_TN];

static void arm_transpose(u32 n)
{
    for (u32 r = 0; r < n; r++)
        for (u32 c = 0; c < n; c++) tr_arm[c * n + r] = ta[r * n + c];
    __asm__ volatile("" ::: "memory");
}

/* n must be a multiple of TT */
static int tiled_transpose(u32 n)
{
    u32 bytes = n * n * 2u;
    u32 stride = n / SIMD_LANES;

    simd_flush(ta, bytes);
    simd_flush(tr_hw, bytes);

    for (u32 i = 0; i < n; i += TT)
        for (u32 j = 0; j < n; j += TT) {
            simd_prog_t p;

            simd_prog_init(&p);
            TRY(simd_emit_desc(&p, 0, ADDR(&ta[i * n + j]), 0, stride, TT, TT));
            TRY(simd_emit_dst(&p, 2, ADDR(&tr_hw[j * n + i]), 0, 0, stride));
            TRY(simd_emit(&p, SIMD_I_LOAD(0, 0)));
            TRY(simd_emit(&p, SIMD_I_COMP(SIMD_OP_MTRANS, 2, 0, 0)));
            TRY(simd_emit(&p, SIMD_I_STORE(2)));
            TRY(simd_emit(&p, SIMD_I_WAIT_IDLE(2)));
            TRY(simd_run(&p));
        }

    simd_invalidate(tr_hw, bytes);
    return SIMD_OK;
}

static int test_transpose(u32 n, u32 reps)
{
    XTime t0, t1;
    u64 t_arm, t_hw = 0;

    for (u32 i = 0; i < n * n; i++) { ta[i] = (s16)(rnd() >> 8); tr_hw[i] = 0x5A5A; }

    XTime_GetTime(&t0);
    for (u32 r = 0; r < reps; r++) arm_transpose(n);
    XTime_GetTime(&t1);
    t_arm = t1 - t0;

    for (u32 r = 0; r < reps; r++) {
        XTime_GetTime(&t0);
        int rc = tiled_transpose(n);
        XTime_GetTime(&t1);
        if (rc) return failed("MTRANS", rc);
        t_hw += t1 - t0;
    }

    u32 wrong = 0;
    for (u32 i = 0; i < n * n; i++) wrong += tr_hw[i] != tr_arm[i];
    put_line("MTRA", n, (n / TT) * (n / TT), t_arm, reps, t_hw, reps, wrong, -1);
    return wrong != 0;
}

/* ---------------------------------------------------------------- main */
int main(void)
{
    int failures = 0;

    xil_printf("\r\n SIMD processor: tiled operations on data larger than the local buffers\r\n");
    if (simd_busy()) {
        xil_printf(" the processor is still busy (a JUMP loop is waiting): reset the PL and run again\r\n");
        while (1);
    }
#ifdef __OPTIMIZE__
    xil_printf(" ARM code compiled WITH optimisation. Times in us.\r\n");
#else
    xil_printf(" ARM code compiled without optimisation. Times in us.\r\n");
#endif
    xil_printf("\r\n op       size  tiles       ARM      SIMD  speed-up  max diff  check\r\n");
    xil_printf(" ---------------------------------------------------------------------\r\n");

    for (u32 n = 32768; n <= MAX_VEC; n *= 2) failures += test_vadd(n, 10);
    xil_printf("\r\n");
    for (u32 n = 32768; n <= MAX_VEC; n *= 2) failures += test_vdot(n, 10);
    xil_printf("\r\n");
    failures += test_mmul(128, 3, 5);
    failures += test_mmul(256, 1, 3);
    xil_printf("\r\n");
    failures += test_transpose(256, 5);
    failures += test_transpose(512, 3);

    xil_printf("\r\n tiles: blocks of %d elements (VADD, VDOT); %dx%d result tiles (MMUL); %dx%d tiles (MTRA = MTRANS)\r\n",
               (int)BLOCK, (int)T, (int)T, (int)TT, (int)TT);
    if (failures) xil_printf("\r\n %d CHECK(S) FAILED\r\n", failures);
    else          xil_printf("\r\n ALL CHECKS PASSED\r\n");
    xil_printf(" FINISHED\r\n");
    while (1);
}
