/*
 * SIMD processor benchmark (Zybo Z7 / Zynq-7000): PS (ARM Cortex-A9) against the SIMD processor.
 *
 * The same operation on the same data is run on both sides and timed with the Cortex-A9 global timer
 * (XTime_GetTime, COUNTS_PER_SECOND = CPU clock / 2). Every result of the hardware is compared with the
 * software result, so a speed number is only reported next to a PASS.
 *
 *   PS   : plain C loop on the cached DDR data (one warm-up run first, then REPS timed runs)
 *   SIMD : "run"   = PROC_CTRL.START -> DONE, the program is already in the instruction memory
 *          "total" = what the PS really pays per call: flush the inputs, write the program, START -> DONE,
 *                    invalidate the result
 *
 * Operations: VADD, VMUL (Q1.15), VDOT on 64 and 2032 elements (the shape cols field is 11 bits, so 2047 at most;
 *             2032 = 127 words of 16 elements), MMUL on 8x8, 16x16 and 32x32.
 *
 * Hardware: 256-bit words = 16 lanes of 16 bits. Every matrix row is padded in DDR to a whole number of
 * words (pitch = ceil(cols / 16) * 16 elements); the result padding lanes come back as 0.
 *
 * Stage breakdown (second and third line of every case): flush of the inputs, program upload and result
 * invalidate are timed on their own; inside START -> DONE the setup / load DMA / compute / store DMA times
 * come from the difference of truncated programs, each ended by a WAIT on the last thing it started:
 *   level 0 setup only, 1 + VLOAD_PAIR, 2 + compute right after the load (it streams: the compute starts
 *   while the data is still arriving), 3 the full program (+ VSTORE), 4 + compute after a WAIT on the load
 *   (no overlap, the old behaviour).
 *   load = l1 - l0, compute (streaming) = l2 - l1 = the part of the compute NOT hidden behind the load,
 *   compute (after WAIT) = l4 - l1 = the whole compute, hidden = l4 - l2, store = l3 - l2.
 *   MMUL does not stream (its operands must be ready), so its hidden time is about 0.
 *   "n/a" = the processor rejected that truncated program.
 *
 * Rounds (second table): the operands are loaded once and R element-wise ops (VADD, VSUB, VMUL in turn) run
 * on the data that stays in the BRAM, one VSTORE at the end. The PS runs the same R ops on cache-hot data.
 * It shows how the DMA cost is spread over the rounds: "per round" is the PS time per op and the SIMD marginal
 * time per extra round, (run(R) - run(1)) / (R - 1). A program is 17 + R instructions, so R = 20 needs
 * INSTRUCTION_COUNT >= 37 in SIMD_top.v (and INSTR_SLOTS above); rounds that do not fit are skipped.
 *
 * Output: one table line per case (times are averages per call, in ns); lines starting with '#' are comments.
 * Build it as the application's only main() (do not link it together with test.c).
 */
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"
#include "xtime_l.h"

#define REG             0x40000000u     /* base address of S_AXI of SIMD_top */
#define PROC_CTRL       0x80
#define PROC_STATUS     0x84
#define PROC_INST_COUNT 0x88
#define PROC_ERR_CODE   0x90
#define INSTR_BASE      0x800

#define VADD            0x00u
#define VSUB            0x01u
#define VMUL            0x05u
#define VDOT            0x06u
#define MMUL            0x04u
#define VLOAD_PAIR      0x19u
#define VSTORE          0x1Au
#define WAIT            0x1Du
#define SET_DDR_HI      0x10u
#define SET_DDR_LO      0x11u
#define SET_LBASE       0x12u
#define SET_STRIDE      0x13u
#define SET_SHAPE       0x14u

#define W(o, v)  Xil_Out32(REG + (o), (v))
#define R(o)     Xil_In32(REG + (o))

#define INSTR(op, d, x)   (((u32)(op) << 27) | ((u32)(d) << 22) | (u32)(x))
#define DDR_HI(d, a)      INSTR(SET_DDR_HI, d, (u32)(a) >> 16)
#define DDR_LO(d, a)      INSTR(SET_DDR_LO, d, (u32)(a) & 0xFFFFu)
#define LBASE(d, base)    INSTR(SET_LBASE, d, base)
#define STRIDE(d, words)  INSTR(SET_STRIDE, d, words)
#define SHAPE(d, rows, cols) INSTR(SET_SHAPE, d, ((u32)(rows) << 11) | (u32)(cols))
#define LOAD_PAIR(a, b)   (((u32)VLOAD_PAIR << 27) | ((u32)(a) << 22) | ((u32)(b) << 17))
#define COMP(op, dst, a, b) (((u32)(op) << 27) | ((u32)(dst) << 22) | ((u32)(a) << 17) | ((u32)(b) << 12))
#define STORE(d)          INSTR(VSTORE, d, 0)
#define WAIT_IDLE(d)      (((u32)WAIT << 27) | ((u32)(d) << 22) | (1u << 21))

/* DDR buffers (1 MiB apart, away from the test.c ranges) */
#define BA_ADDR         0x18000000u     /* input A */
#define BB_ADDR         0x18100000u     /* input B */
#define BR_HW_ADDR      0x18200000u     /* result of the SIMD processor */
#define BR_SW_ADDR      0x18300000u     /* result of the PS */

#define INSTR_SLOTS     32              /* instruction memory of the processor (INSTRUCTION_COUNT in SIMD_top.v) */
#define REPS_SMALL      200             /* repetitions of the small cases */
#define REPS_BIG        20              /* repetitions of the 2032-element and 32x32 cases */

#define barrier()       __asm__ volatile("" ::: "memory")

static u32 prog[64];
static int plen;

static void emit(u32 w) { prog[plen++] = w; }

/* ---- program: d0 = A (pool A), d1 = B (pool B), d2 = op(d0, d1) -> output buffer, stored to DDR */
/* level: 0 descriptor setup only, 1 + VLOAD_PAIR (wait for it), 2 + compute right after the load (wait),
 *        3 + VSTORE (the full program), 4 + compute after a WAIT on the load (no overlap, wait) */
static void build(u32 op, int ra, int ca, int rb, int cb, int level)
{
    plen = 0;
    emit(DDR_HI(0, BA_ADDR)); emit(DDR_LO(0, BA_ADDR)); emit(LBASE(0, 0)); emit(STRIDE(0, 0)); emit(SHAPE(0, ra, ca));
    emit(DDR_HI(1, BB_ADDR)); emit(DDR_LO(1, BB_ADDR)); emit(LBASE(1, 0)); emit(STRIDE(1, 0)); emit(SHAPE(1, rb, cb));
    emit(DDR_HI(2, BR_HW_ADDR)); emit(DDR_LO(2, BR_HW_ADDR)); emit(LBASE(2, 0)); emit(STRIDE(2, 0));
    if (level >= 1) emit(LOAD_PAIR(0, 1));
    if (level == 1 || level == 4) emit(WAIT_IDLE(1));
    if (level >= 2) emit(COMP(op, 2, 0, 1));
    if (level == 2 || level == 4) emit(WAIT_IDLE(2));
    if (level == 3) { emit(STORE(2)); emit(WAIT_IDLE(2)); }
}

static void upload(void)
{
    for (int i = 0; i < plen; i++)
        W(INSTR_BASE + 4 * i, prog[i]);
    W(PROC_INST_COUNT, plen);
}

/* START -> DONE (the program is already uploaded); returns 0 or the error code (99 = timeout) */
static int start_wait(void)
{
    u32 st = 0;

    W(PROC_CTRL, 1);
    for (u32 t = 0; t < 100000000u; t++) {
        st = R(PROC_STATUS);
        if (st & 0xC) break;
    }
    if (!(st & 0xC)) return 99;
    if (st & 0x8) {
        int code = (int)R(PROC_ERR_CODE);
        W(PROC_CTRL, 0x8);                             /* CLR_ERR */
        return code ? code : 98;
    }
    return 0;
}

/* ---- software versions (same arithmetic as the hardware: 16-bit wrap, Q1.15 with rounding, 48-bit sum) */
static u16 narrow_q15(long long sum)
{
    return (u16)((sum + 0x4000LL) >> 15);
}

#define LANES       16
#define PITCH(c)    ((((c) + LANES - 1) / LANES) * LANES)     /* padded row length in elements */

/* a: A rows with pitch PITCH(k); b and r: rows with pitch PITCH(n); out = elements of r that are compared */
static void sw_op(u32 op, const u16 *a, const u16 *b, u16 *r, int m, int k, int n, int out)
{
    int pk = PITCH(k), pn = PITCH(n);
    switch (op) {
    case VADD:
        for (int i = 0; i < out; i++) r[i] = (u16)(a[i] + b[i]);
        break;
    case VSUB:
        for (int i = 0; i < out; i++) r[i] = (u16)(a[i] - b[i]);
        break;
    case VMUL:
        for (int i = 0; i < out; i++) r[i] = narrow_q15((long long)(s16)a[i] * (long long)(s16)b[i]);
        break;
    case VDOT: {
        long long sum = 0;
        for (int i = 0; i < k; i++) sum += (long long)(s16)a[i] * (long long)(s16)b[i];
        r[0] = narrow_q15(sum);
        for (int i = 1; i < LANES; i++) r[i] = 0;
        break;
    }
    case MMUL:
        for (int i = 0; i < m; i++)
            for (int j = 0; j < pn; j++) {
                long long sum = 0;
                if (j < n)
                    for (int kk = 0; kk < k; kk++)
                        sum += (long long)(s16)a[i * pk + kk] * (long long)(s16)b[kk * pn + j];
                r[i * pn + j] = narrow_q15(sum);      /* padding columns: sum = 0 -> 0, as the hardware writes them */
            }
        break;
    }
}

/* ---- printing (xil_printf has no 64-bit / width support, keep to %d %s %c) */
static void put_pad(u32 v, int width)
{
    char buf[12];
    int n = 0;

    if (v == 0) buf[n++] = '0';
    while (v) { buf[n++] = (char)('0' + v % 10); v /= 10; }
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static u32 ticks_to_ns(u64 ticks, u32 reps)       /* average ns per call */
{
    u64 per_us = COUNTS_PER_SECOND / 1000000u;     /* timer ticks per microsecond */
    return (u32)((ticks * 1000u) / ((u64)reps * per_us));
}

static void put_ratio(u32 ps_ns, u32 hw_ns)       /* PS / SIMD with one decimal, e.g. "12.3x" */
{
    u32 x10 = hw_ns ? (u32)(((u64)ps_ns * 10u) / hw_ns) : 0;

    put_pad(x10 / 10, 4);
    xil_printf(".%d", (int)(x10 % 10));
    xil_printf("x");
}

/* (hi - lo) ticks as average ns per call, signed (a small negative value is measurement noise); n/a if a program failed */
static void put_diff(u64 hi, u64 lo, u32 reps, int ok)
{
    if (!ok) {
        xil_printf("    n/a");
    } else if (hi >= lo) {
        put_pad(ticks_to_ns(hi - lo, reps), 7);
    } else {
        xil_printf("-");
        put_pad(ticks_to_ns(lo - hi, reps), 6);
    }
}

/* ---- one case */
static void bench(const char *name, u32 op, int m, int k, int n)
{
    /* sizes: vector ops use m = 1, k = n = elements; MMUL is (m x k) . (k x n); rows are padded to 16 elements in DDR */
    volatile u16 *a  = (u16 *)BA_ADDR;
    volatile u16 *b  = (u16 *)BB_ADDR;
    volatile u16 *rh = (u16 *)BR_HW_ADDR;
    u16 *rs = (u16 *)BR_SW_ADDR;
    int ra = (op == MMUL) ? m : 1, ca = k;
    int rb = (op == MMUL) ? k : 1, cb = n;
    int pa = PITCH(ca), pb = PITCH(cb);
    int out = (op == MMUL) ? m * pb : (op == VDOT ? LANES : pb);   /* VDOT: one word, dot in lane 0, rest 0 */
    int a_el = ra * pa, b_el = rb * pb;                           /* elements incl. row padding */
    u32 reps = (a_el > 600 || (op == MMUL && m * k * n > 4096)) ? REPS_BIG : REPS_SMALL;
    u32 seed = 0x2545F491u;
    XTime t0, t1;
    u64 t_sw = 0, t_run = 0, t_tot = 0;

    for (int i = 0; i < a_el; i++) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; a[i] = ((i % pa) < ca) ? (u16)(seed >> 8) : 0; }
    for (int i = 0; i < b_el; i++) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; b[i] = ((i % pb) < cb) ? (u16)(seed >> 8) : 0; }
    for (int i = 0; i < out + 4; i++) { rh[i] = 0xBEEF; rs[i] = 0xBEEF; }
    Xil_DCacheFlushRange(BA_ADDR, a_el * 2);
    Xil_DCacheFlushRange(BB_ADDR, b_el * 2);
    Xil_DCacheFlushRange(BR_HW_ADDR, (out + 4) * 2);

    /* ---- PS: warm-up, then reps timed calls */
    sw_op(op, (const u16 *)a, (const u16 *)b, rs, m, k, n, out);
    XTime_GetTime(&t0);
    for (u32 i = 0; i < reps; i++) {
        sw_op(op, (const u16 *)a, (const u16 *)b, rs, m, k, n, out);
        barrier();
    }
    XTime_GetTime(&t1);
    t_sw = t1 - t0;

    /* ---- SIMD: "run" only (program already in the instruction memory) */
    build(op, ra, ca, rb, cb, 3);
    upload();
    int err = start_wait();                       /* first run: also the warm-up */
    if (!err) {
        XTime_GetTime(&t0);
        for (u32 i = 0; i < reps && !err; i++)
            err = start_wait();
        XTime_GetTime(&t1);
        t_run = t1 - t0;
    }

    /* ---- SIMD: "total" = flush inputs + upload + START -> DONE + invalidate result */
    if (!err) {
        XTime_GetTime(&t0);
        for (u32 i = 0; i < reps && !err; i++) {
            Xil_DCacheFlushRange(BA_ADDR, a_el * 2);
            Xil_DCacheFlushRange(BB_ADDR, b_el * 2);
            upload();
            err = start_wait();
            Xil_DCacheInvalidateRange(BR_HW_ADDR, (out + 4) * 2);
        }
        XTime_GetTime(&t1);
        t_tot = t1 - t0;
    }

    /* ---- stage breakdown */
    u64 t_flush = 0, t_up = 0, t_inv = 0, t_lvl[5] = {0, 0, 0, 0, 0};
    int lvl_err[5] = {0, 0, 0, 0, 0};

    XTime_GetTime(&t0);
    for (u32 i = 0; i < reps; i++) {
        Xil_DCacheFlushRange(BA_ADDR, a_el * 2);
        Xil_DCacheFlushRange(BB_ADDR, b_el * 2);
    }
    XTime_GetTime(&t1);
    t_flush = t1 - t0;

    XTime_GetTime(&t0);
    for (u32 i = 0; i < reps; i++)
        upload();
    XTime_GetTime(&t1);
    t_up = t1 - t0;

    XTime_GetTime(&t0);
    for (u32 i = 0; i < reps; i++)
        Xil_DCacheInvalidateRange(BR_HW_ADDR, (out + 4) * 2);
    XTime_GetTime(&t1);
    t_inv = t1 - t0;

    for (int lv = 0; lv < 5; lv++) {                 /* START -> DONE of the truncated programs */
        build(op, ra, ca, rb, cb, lv);
        upload();
        lvl_err[lv] = start_wait();
        if (lvl_err[lv]) continue;
        XTime_GetTime(&t0);
        for (u32 i = 0; i < reps && !lvl_err[lv]; i++)
            lvl_err[lv] = start_wait();
        XTime_GetTime(&t1);
        t_lvl[lv] = t1 - t0;
    }
    build(op, ra, ca, rb, cb, 3);                    /* leave the full program in place */
    upload();

    xil_printf("%s", name);
    if (err) {
        xil_printf("  FAIL: processor error code %d (99 = timeout)\r\n", err);
        return;
    }

    /* ---- check the hardware result against the software result */
    Xil_DCacheInvalidateRange(BR_HW_ADDR, (out + 4) * 2);
    int bad = 0;
    for (int i = 0; i < out; i++) bad += (rh[i] != rs[i]);
    for (int i = out; i < out + 4; i++) bad += (rh[i] != 0xBEEF);          /* nothing written past the result */

    u32 ns_sw = ticks_to_ns(t_sw, reps), ns_run = ticks_to_ns(t_run, reps), ns_tot = ticks_to_ns(t_tot, reps);

    xil_printf("  %s  PS ", bad ? "FAIL" : "PASS");
    put_pad(ns_sw, 9);
    xil_printf("  SIMD run ");
    put_pad(ns_run, 9);
    xil_printf("  SIMD total ");
    put_pad(ns_tot, 9);
    xil_printf("  speed-up run ");
    put_ratio(ns_sw, ns_run);
    xil_printf("  total ");
    put_ratio(ns_sw, ns_tot);
    if (bad) xil_printf("  (%d wrong elements)", bad);
    xil_printf("\r\n");

    /* ---- stage breakdown */
#define LV_OK(a, b) (!lvl_err[a] && !lvl_err[b])
    xil_printf("    host       : flush ");
    put_pad(ticks_to_ns(t_flush, reps), 8);
    xil_printf("  upload ");
    put_pad(ticks_to_ns(t_up, reps), 8);
    xil_printf("  invalidate ");
    put_pad(ticks_to_ns(t_inv, reps), 8);
    xil_printf("\r\n");
    xil_printf("    START-DONE : setup ");
    put_diff(t_lvl[0], 0, reps, !lvl_err[0]);
    xil_printf("  load ");
    put_diff(t_lvl[1], t_lvl[0], reps, LV_OK(1, 0));
    xil_printf("  compute (streaming) ");
    put_diff(t_lvl[2], t_lvl[1], reps, LV_OK(2, 1));
    xil_printf("  compute (after WAIT) ");
    put_diff(t_lvl[4], t_lvl[1], reps, LV_OK(4, 1));
    xil_printf("  hidden ");
    put_diff(t_lvl[4], t_lvl[2], reps, LV_OK(4, 2));
    xil_printf("  store ");
    put_diff(t_lvl[3], t_lvl[2], reps, LV_OK(3, 2));
    xil_printf("\r\n");
#undef LV_OK
}

/* ---- rounds: the operands are loaded once, R element-wise ops run on the data that stays in the BRAM */
#define ROUND_FIXED     17              /* 14 setup instructions + VLOAD_PAIR + VSTORE + WAIT around the compute instructions */
static const u32 round_ops[3] = { VADD, VSUB, VMUL };

static void build_rounds(int n, int rounds)
{
    plen = 0;
    emit(DDR_HI(0, BA_ADDR)); emit(DDR_LO(0, BA_ADDR)); emit(LBASE(0, 0)); emit(STRIDE(0, 0)); emit(SHAPE(0, 1, n));
    emit(DDR_HI(1, BB_ADDR)); emit(DDR_LO(1, BB_ADDR)); emit(LBASE(1, 0)); emit(STRIDE(1, 0)); emit(SHAPE(1, 1, n));
    emit(DDR_HI(2, BR_HW_ADDR)); emit(DDR_LO(2, BR_HW_ADDR)); emit(LBASE(2, 0)); emit(STRIDE(2, 0));
    emit(LOAD_PAIR(0, 1));
    for (int k = 0; k < rounds; k++) emit(COMP(round_ops[k % 3], 2, 0, 1));    /* d2 = d0 (op) d1, again and again */
    emit(STORE(2));                                                             /* the last result only */
    emit(WAIT_IDLE(2));
}

static void sw_rounds(const u16 *a, const u16 *b, u16 *r, int n, int rounds)
{
    for (int k = 0; k < rounds; k++) {
        sw_op(round_ops[k % 3], a, b, r, 1, n, n, n);
        barrier();
    }
}

static void bench_rounds(int n)
{
    static const int round_list[4] = {1, 5, 10, 20};
    volatile u16 *a  = (u16 *)BA_ADDR;
    volatile u16 *b  = (u16 *)BB_ADDR;
    volatile u16 *rh = (u16 *)BR_HW_ADDR;
    u16 *rs = (u16 *)BR_SW_ADDR;
    int pn = PITCH(n);                                   /* elements incl. padding (a multiple of 16 for the sizes used) */
    u32 reps = (pn > 600) ? REPS_BIG : REPS_SMALL;
    u32 seed = 0x2545F491u;
    u32 run1_ns = 0;
    XTime t0, t1;

    for (int i = 0; i < pn; i++) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; a[i] = (i < n) ? (u16)(seed >> 8) : 0; }
    for (int i = 0; i < pn; i++) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; b[i] = (i < n) ? (u16)(seed >> 8) : 0; }
    Xil_DCacheFlushRange(BA_ADDR, pn * 2);
    Xil_DCacheFlushRange(BB_ADDR, pn * 2);

    for (int ri = 0; ri < 4; ri++) {
        int R = round_list[ri];
        u64 t_sw = 0, t_run = 0, t_tot = 0;
        int err = 0;

        xil_printf("  %d elem, %d rounds", n, R);
        if (ROUND_FIXED + R > INSTR_SLOTS) {
            xil_printf("  skipped: %d instructions, the processor holds %d (raise INSTRUCTION_COUNT in SIMD_top.v and INSTR_SLOTS)\r\n",
                       ROUND_FIXED + R, INSTR_SLOTS);
            continue;
        }
        for (int i = 0; i < pn + 4; i++) { rh[i] = 0xBEEF; rs[i] = 0xBEEF; }
        Xil_DCacheFlushRange(BR_HW_ADDR, (pn + 4) * 2);

        /* ---- PS: warm-up, then reps timed calls of R ops each */
        sw_rounds((const u16 *)a, (const u16 *)b, rs, pn, R);
        XTime_GetTime(&t0);
        for (u32 i = 0; i < reps; i++)
            sw_rounds((const u16 *)a, (const u16 *)b, rs, pn, R);
        XTime_GetTime(&t1);
        t_sw = t1 - t0;

        /* ---- SIMD: "run" (program already in the instruction memory), then "total" */
        build_rounds(n, R);
        upload();
        err = start_wait();                               /* first run: also the warm-up */
        if (!err) {
            XTime_GetTime(&t0);
            for (u32 i = 0; i < reps && !err; i++)
                err = start_wait();
            XTime_GetTime(&t1);
            t_run = t1 - t0;
        }
        if (!err) {
            XTime_GetTime(&t0);
            for (u32 i = 0; i < reps && !err; i++) {
                Xil_DCacheFlushRange(BA_ADDR, pn * 2);
                Xil_DCacheFlushRange(BB_ADDR, pn * 2);
                upload();
                err = start_wait();
                Xil_DCacheInvalidateRange(BR_HW_ADDR, (pn + 4) * 2);
            }
            XTime_GetTime(&t1);
            t_tot = t1 - t0;
        }
        if (err) {
            xil_printf("  FAIL: processor error code %d (99 = timeout)\r\n", err);
            continue;
        }

        /* ---- the last round's result of the hardware against the software result */
        Xil_DCacheInvalidateRange(BR_HW_ADDR, (pn + 4) * 2);
        int bad = 0;
        for (int i = 0; i < pn; i++) bad += (rh[i] != rs[i]);
        for (int i = pn; i < pn + 4; i++) bad += (rh[i] != 0xBEEF);

        u32 ns_sw = ticks_to_ns(t_sw, reps), ns_run = ticks_to_ns(t_run, reps), ns_tot = ticks_to_ns(t_tot, reps);
        if (R == 1) run1_ns = ns_run;

        xil_printf("  %s  PS ", bad ? "FAIL" : "PASS");
        put_pad(ns_sw, 9);
        xil_printf("  SIMD run ");
        put_pad(ns_run, 9);
        xil_printf("  SIMD total ");
        put_pad(ns_tot, 9);
        xil_printf("  speed-up run ");
        put_ratio(ns_sw, ns_run);
        xil_printf("  total ");
        put_ratio(ns_sw, ns_tot);
        xil_printf("  | per round: PS ");
        put_pad(ns_sw / (u32)R, 7);
        xil_printf("  SIMD ");
        if (R > 1 && ns_run >= run1_ns)
            put_pad((ns_run - run1_ns) / (u32)(R - 1), 7);
        else
            xil_printf("      -");
        if (bad) xil_printf("  (%d wrong elements)", bad);
        xil_printf("\r\n");
    }
}

int main(void)
{
    Xil_DCacheEnable();

    xil_printf("\r\n# PS (Cortex-A9) against the SIMD processor, times in ns per call (average of %d / %d runs)\r\n",
               REPS_SMALL, REPS_BIG);
    xil_printf("# timer: %d ticks per microsecond\r\n", (int)(COUNTS_PER_SECOND / 1000000u));
    xil_printf("# run = START -> DONE; total = flush inputs + write program + START -> DONE + invalidate result\r\n\r\n");

    bench("VADD  64 elem      ", VADD, 1, 64, 64);
    bench("VADD  2032 elem    ", VADD, 1, 2032, 2032);
    bench("VMUL  64 elem      ", VMUL, 1, 64, 64);
    bench("VMUL  2032 elem    ", VMUL, 1, 2032, 2032);
    bench("VDOT  64 elem      ", VDOT, 1, 64, 64);
    bench("VDOT  2032 elem    ", VDOT, 1, 2032, 2032);
    bench("MMUL  8x8 . 8x8    ", MMUL, 8, 8, 8);
    bench("MMUL  16x16 . 16x16", MMUL, 16, 16, 16);
    bench("MMUL  32x32 . 32x32", MMUL, 32, 32, 32);

    xil_printf("\r\n# rounds: the operands are loaded once, R element-wise ops (VADD, VSUB, VMUL in turn) run on the data in the BRAM,\r\n");
    xil_printf("# one VSTORE at the end; PS = the same R ops on cache-hot data. per round: PS ns per op, SIMD marginal ns per extra round\r\n");
    bench_rounds(64);
    bench_rounds(2032);

    xil_printf("\r\n# done\r\n");
    return 0;
}
