/*
 * Acoustic echo canceller (AEC) application: Zybo Z7 / Zynq-7000, bare metal.
 *
 * Input, loaded into DDR from the PC:  x[n] far end (loudspeaker), d[n] microphone, 8 kHz, 16 bit
 * Output, read back by the PC:         e[n] microphone signal with the echo removed
 *
 * For every sample:
 *   ARM        double-talk detector (dtd.c) and sample window
 *   filter     y = w . x                            (VDOT)
 *              e = d - y,  g = mu * e               (g = 0 while double talk is detected)
 *   update     w = w + g * x                        (VMUL.S, VADD)
 *
 * There are two versions of the processor program, chosen by prepare_audio.py:
 *   version 1  e and g computed in the processor    (--eg-on-simd)
 *   version 2  e and g computed on the ARM          (default, the faster one)
 *
 * The audio is processed twice, by the ARM alone and by the ARM with the SIMD processor, and the two
 * outputs are compared sample by sample. In the hardware versions the weights stay inside the processor
 * and one JUMP loop program runs for the whole recording. That loop never ends: reprogram the FPGA
 * before running again.
 *
 * Vitis: this folder's .c and .h files together with accel.h, driver.c and ops.c; optimisation None (-O0).
 */
#include <string.h>
#include "accel.h"
#include "dtd.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xtime_l.h"

/* ---------------------------------------------------------------- where the PC puts and reads the audio */
#ifndef AEC_IN_ADDR
#define AEC_IN_ADDR     0x10000000u
#define AEC_OUT_ADDR    0x12000000u
#endif
#define AEC_MAGIC       0x31434541u            /* "AEC1" */
#define HEADER_BYTES    32u                    /* 8 words: magic, samples, taps, mu (Q1.15), 4 unused */

#define MAX_SAMPLES     960000u                /* 120 s */
#define MAX_TAPS        1024u

/* double-talk detector */
#define DTD_WINDOW      200
#define DTD_HANGOVER    600
#define DTD_THR_NUM     1400                   /* threshold 1.4 */
#define DTD_THR_DEN     1000
#define DTD_FLOOR       328                    /* 0.01 in Q1.15 */

char inbyte(void);                             /* one character from the UART */

#define ALIGNED  __attribute__((aligned(32)))

static u32 nsamp, taps, words;
static u32 eg_in_simd;                         /* 1: e and g are computed in the processor */
static s32 mu;
static const s16 *in;                          /* x[0], d[0], x[1], d[1], ... */

static s16 e_arm[MAX_SAMPLES];
static dtd_t dtd;

static inline s16 sat16(s32 v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (s16)v); }
static inline s16 step_size(s16 e, int frozen) { return frozen ? 0 : sat16((mu * e + 16384) >> 15); }

static void dtd_reset(void)
{
    dtd_init(&dtd, DTD_WINDOW, DTD_HANGOVER, DTD_THR_NUM, DTD_THR_DEN, DTD_FLOOR);
}

/* ---------------------------------------------------------------- 1. ARM alone
 * The x window is a doubled ring buffer, so it is never shifted: ring[pos] is the newest sample. */
static s16 w_arm[MAX_TAPS];
static s16 ring[2 * MAX_TAPS];

static void run_arm(void)
{
    u32 pos = 0;

    memset(w_arm, 0, sizeof w_arm);
    memset(ring, 0, sizeof ring);
    dtd_reset();

    for (u32 n = 0; n < nsamp; n++) {
        s16 xn = in[2 * n], dn = in[2 * n + 1];
        int frozen = dtd_step(&dtd, xn, dn);

        pos = (pos ? pos : taps) - 1;
        ring[pos] = ring[pos + taps] = xn;
        const s16 *x = &ring[pos];

        long long acc = 0;
        for (u32 i = 0; i < taps; i++) acc += (s32)w_arm[i] * x[i];
        s16 y = (s16)((acc + 0x4000) >> 15);
        s16 e = sat16((s32)dn - y);
        e_arm[n] = e;

        s16 g = step_size(e, frozen);
        for (u32 i = 0; i < taps; i++) w_arm[i] = (s16)(w_arm[i] + (((s32)g * x[i] + 0x4000) >> 15));
    }
}

/* ---------------------------------------------------------------- ARM + SIMD processor: shared by both versions */
static s16 w_start[MAX_TAPS] ALIGNED;          /* starting weights (zero), loaded once */
static s16 x_even[MAX_TAPS]  ALIGNED;          /* x window of the even samples */
static s16 x_odd[MAX_TAPS]   ALIGNED;          /* x window of the odd samples */
static s16 window[MAX_TAPS];                   /* x[n], x[n-1], ... */
static simd_prog_t loop;

#define TRY(x)  do { int rc_ = (x); if (rc_) return rc_; } while (0)
#define ADDR(p) ((u32)(UINTPTR)(p))

/* ---------------------------------------------------------------- 2. version 1: e and g computed in the processor
 * (prepare_audio.py --eg-on-simd)
 * The ARM only sends the new window, d and the step size (0 while double talk is detected), and reads e back.
 *
 * Descriptors              local buffer (word address)
 *   d0, d1  weights        A, 0 and words
 *   d2      g              A, 2 * words       (loaded once as 0, then the result of mu * e)
 *   d3, d4  x windows      B, 0 and words
 *   d5      g * x          B, 2 * words
 *   d6      y              B, 3 * words
 *   d7      d              A, 2 * words + 1
 *   d8      mu             A, 2 * words + 2
 *   d9      e, for DDR     output buffer
 *   d10     e, for g       B, 3 * words + 1   (e is computed twice: a result in A or B cannot be stored)
 * The processor does not saturate: e = d - y wraps around if it overflows.
 */
static s16 g_start[16] ALIGNED;                /* g before the first sample: 0 */
static s16 d_word[16]  ALIGNED;
static s16 mu_word[16] ALIGNED;
static s16 e_word[16]  ALIGNED;

static int hw_prepare_eg_simd(void)
{
    simd_prog_t setup;

    memset(w_start, 0, sizeof w_start);
    memset(x_even, 0, sizeof x_even);
    memset(x_odd, 0, sizeof x_odd);
    memset(window, 0, sizeof window);
    memset(g_start, 0, sizeof g_start);
    memset(d_word, 0, sizeof d_word);
    memset(mu_word, 0, sizeof mu_word);
    memset(e_word, 0, sizeof e_word);
    simd_flush(w_start, sizeof w_start);
    simd_flush(x_even, sizeof x_even);
    simd_flush(x_odd, sizeof x_odd);
    simd_flush(g_start, sizeof g_start);
    simd_flush(d_word, sizeof d_word);
    simd_flush(mu_word, sizeof mu_word);
    simd_flush(e_word, sizeof e_word);

    simd_prog_init(&setup);
    TRY(simd_emit_dst(&setup, 0, ADDR(w_start), 0, 1, 0));
    TRY(simd_emit(&setup, SIMD_I_SHAPE(0, 1, taps)));
    TRY(simd_emit_dst(&setup, 1, 0, words, 1, 0));
    TRY(simd_emit_dst(&setup, 2, ADDR(g_start), 2 * words, 1, 0));
    TRY(simd_emit(&setup, SIMD_I_SHAPE(2, 1, 1)));
    TRY(simd_emit_desc(&setup, 3, ADDR(x_even), 0,     0, 1, taps));
    TRY(simd_emit_desc(&setup, 4, ADDR(x_odd),  words, 0, 1, taps));
    TRY(simd_run(&setup));

    simd_prog_init(&setup);
    TRY(simd_emit_dst(&setup, 5, 0, 2 * words, 2, 0));
    TRY(simd_emit_dst(&setup, 6, 0, 3 * words, 2, 0));
    TRY(simd_emit_desc(&setup, 7, ADDR(d_word),  2 * words + 1, 0, 1, 1));
    TRY(simd_emit_desc(&setup, 8, ADDR(mu_word), 2 * words + 2, 0, 1, 1));
    TRY(simd_emit_dst(&setup, 9, ADDR(e_word), 0, 0, 0));
    TRY(simd_emit_dst(&setup, 10, 0, 3 * words + 1, 2, 0));
    TRY(simd_run(&setup));

    simd_prog_init(&loop);
    TRY(simd_emit(&loop, SIMD_I_LOAD_PAIR(0, 4)));                      /* once: weights, previous window */
    TRY(simd_emit(&loop, SIMD_I_LOAD(2, 0)));                           /* once: g = 0 */
    u32 top = loop.n;
    for (u32 r = 0; r < 2; r++) {
        u32 w_old = r, w_new = 1u - r, x_new = 3u + r, x_prev = 4u - r;
        TRY(simd_emit(&loop, SIMD_I_LOAD_PAIR(7, x_new)));              /* d and the new window */
        TRY(simd_emit(&loop, SIMD_I_LOAD(8, 0)));                       /* mu of this sample */
        TRY(simd_emit(&loop, SIMD_I_COMP_S(SIMD_OP_VMUL, 5, 2, x_prev)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VADD, w_new, w_old, 5)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VDOT, 6, w_new, x_new)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VSUB, 9, 7, 6)));      /* e = d - y */
        TRY(simd_emit(&loop, SIMD_I_STORE(9)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VSUB, 10, 7, 6)));     /* e again, into buffer B */
        TRY(simd_emit(&loop, SIMD_I_COMP_S(SIMD_OP_VMUL, 2, 8, 10)));   /* g = mu * e */
        u32 target = (r == 0) ? loop.n + 1u : top;
        TRY(simd_emit(&loop, SIMD_I_JUMP(target, 1)));
    }
    return simd_load_program(&loop);
}

/* e goes straight to the output area; returns the number of samples completed */
static u32 run_hw_eg_simd(s16 *e_out, u64 *busy_ticks)
{
    XTime t1, t2;

    dtd_reset();
    for (u32 n = 0; n < nsamp; n++) {
        s16 xn = in[2 * n], dn = in[2 * n + 1];
        int frozen = dtd_step(&dtd, xn, dn);
        s16 *xbuf = (n & 1) ? x_odd : x_even;

        memmove(&window[1], &window[0], (taps - 1) * sizeof(s16));
        window[0] = xn;
        memcpy(xbuf, window, taps * sizeof(s16));
        d_word[0]  = dn;
        mu_word[0] = frozen ? 0 : (s16)mu;
        simd_flush(xbuf, taps * sizeof(s16));
        simd_flush(d_word, sizeof d_word);
        simd_flush(mu_word, sizeof mu_word);

        XTime_GetTime(&t1);
        if (n == 0) simd_start();
        else        simd_go();
        int rc = simd_wait(1000000u);
        XTime_GetTime(&t2);
        *busy_ticks += t2 - t1;
        if (rc) {
            xil_printf(" sample %d: %s, processor error code %d\r\n", (int)n, simd_strerror(rc), (int)simd_get_error());
            return n;
        }

        simd_invalidate(e_word, sizeof e_word);
        e_out[n] = e_word[0];
    }
    return nsamp;
}

/* ---------------------------------------------------------------- 3. version 2: e and g computed on the ARM
 * (default of prepare_audio.py)
 * The ARM sends g and the new window, reads y back and computes e and g.
 *
 * Descriptors              local buffer (word address)
 *   d0  weights, copy 0    A, 0
 *   d1  weights, copy 1    A, words
 *   d2  g                  A, 2 * words
 *   d3  x window, even     B, 0
 *   d4  x window, odd      B, words
 *   d5  g * x              B, 2 * words      (a result written into input buffer B)
 *   d6  y                  output buffer
 */
static s16 g_word[16] ALIGNED;                 /* the scalar g, lane 0 */
static s16 y_word[16] ALIGNED;                 /* the filter output y, lane 0 */

static int hw_prepare_eg_arm(void)
{
    simd_prog_t setup;

    memset(w_start, 0, sizeof w_start);
    memset(x_even, 0, sizeof x_even);
    memset(x_odd, 0, sizeof x_odd);
    memset(window, 0, sizeof window);
    memset(g_word, 0, sizeof g_word);
    memset(y_word, 0, sizeof y_word);
    simd_flush(w_start, sizeof w_start);
    simd_flush(x_even, sizeof x_even);
    simd_flush(x_odd, sizeof x_odd);
    simd_flush(g_word, sizeof g_word);
    simd_flush(y_word, sizeof y_word);

    simd_prog_init(&setup);
    TRY(simd_emit_dst(&setup, 0, ADDR(w_start), 0, 1, 0));
    TRY(simd_emit(&setup, SIMD_I_SHAPE(0, 1, taps)));
    TRY(simd_emit_dst(&setup, 1, 0, words, 1, 0));
    TRY(simd_emit_desc(&setup, 2, ADDR(g_word), 2 * words, 0, 1, 1));
    TRY(simd_emit_desc(&setup, 3, ADDR(x_even), 0,         0, 1, taps));
    TRY(simd_emit_desc(&setup, 4, ADDR(x_odd),  words,     0, 1, taps));
    TRY(simd_run(&setup));

    simd_prog_init(&setup);
    TRY(simd_emit_dst(&setup, 5, 0, 2 * words, 2, 0));
    TRY(simd_emit_dst(&setup, 6, ADDR(y_word), 0, 0, 0));
    TRY(simd_run(&setup));

    /* the loop: two rounds, because the old and new weights (and x windows) swap places every sample */
    simd_prog_init(&loop);
    TRY(simd_emit(&loop, SIMD_I_LOAD_PAIR(0, 4)));                      /* once: weights, previous window */
    u32 top = loop.n;
    for (u32 r = 0; r < 2; r++) {
        u32 w_old = r, w_new = 1u - r, x_new = 3u + r, x_prev = 4u - r;
        TRY(simd_emit(&loop, SIMD_I_LOAD_PAIR(2, x_new)));              /* g and the new window */
        TRY(simd_emit(&loop, SIMD_I_COMP_S(SIMD_OP_VMUL, 5, 2, x_prev)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VADD, w_new, w_old, 5)));
        TRY(simd_emit(&loop, SIMD_I_COMP(SIMD_OP_VDOT, 6, w_new, x_new)));
        TRY(simd_emit(&loop, SIMD_I_STORE(6)));
        u32 target = (r == 0) ? loop.n + 1u : top;
        TRY(simd_emit(&loop, SIMD_I_JUMP(target, 1)));                  /* wait here for GO */
    }
    return simd_load_program(&loop);
}

/* returns the number of samples completed */
static u32 run_hw_eg_arm(s16 *e_out, u64 *busy_ticks)
{
    s16 g_prev = 0;
    XTime t1, t2;

    dtd_reset();
    for (u32 n = 0; n < nsamp; n++) {
        s16 xn = in[2 * n], dn = in[2 * n + 1];
        int frozen = dtd_step(&dtd, xn, dn);
        s16 *xbuf = (n & 1) ? x_odd : x_even;

        memmove(&window[1], &window[0], (taps - 1) * sizeof(s16));
        window[0] = xn;
        memcpy(xbuf, window, taps * sizeof(s16));
        g_word[0] = g_prev;
        simd_flush(xbuf, taps * sizeof(s16));
        simd_flush(g_word, sizeof g_word);

        XTime_GetTime(&t1);
        if (n == 0) simd_start();
        else        simd_go();
        int rc = simd_wait(1000000u);
        XTime_GetTime(&t2);
        *busy_ticks += t2 - t1;
        if (rc) {
            xil_printf(" sample %d: %s, processor error code %d\r\n", (int)n, simd_strerror(rc), (int)simd_get_error());
            return n;
        }

        simd_invalidate(y_word, sizeof y_word);
        s16 e = sat16((s32)dn - (s32)y_word[0]);
        e_out[n] = e;
        g_prev = step_size(e, frozen);
    }
    return nsamp;
}

/* ---------------------------------------------------------------- main */
static void wait_for_audio(void)
{
    const volatile u32 *header = (const volatile u32 *)(UINTPTR)AEC_IN_ADDR;

    while (1) {
        xil_printf("\r\n Load the audio from the XSCT console:\r\n");
        xil_printf("   stop\r\n   dow -data audio_in.bin 0x%08x\r\n   con\r\n", (unsigned)AEC_IN_ADDR);
        xil_printf(" then press a key here.\r\n");
        inbyte();

        Xil_DCacheFlushRange((INTPTR)AEC_IN_ADDR, HEADER_BYTES);
        nsamp = header[1];
        taps  = header[2];
        mu    = (s32)header[3];
        eg_in_simd = header[4];
        if (header[0] == AEC_MAGIC && nsamp >= 2 && nsamp <= MAX_SAMPLES && !(nsamp & 1) &&
            taps >= 16 && taps <= MAX_TAPS && !(taps % 16) && mu > 0 && mu < 32768 && eg_in_simd <= 1)
            break;
        xil_printf(" no valid audio at that address\r\n");
    }
    Xil_DCacheFlushRange((INTPTR)AEC_IN_ADDR, HEADER_BYTES + 4 * nsamp);
    in    = (const s16 *)(UINTPTR)(AEC_IN_ADDR + HEADER_BYTES);
    words = taps / SIMD_LANES;
}

static u32 ns_per_sample(u64 ticks)
{
    /* in two steps: ticks * 1e9 does not fit 64 bits for runs longer than about 57 s */
    return (u32)(((ticks * 1000000ull) / nsamp) * 1000ull / COUNTS_PER_SECOND);
}

int main(void)
{
    s16 *e_out = (s16 *)(UINTPTR)AEC_OUT_ADDR;
    XTime t0, t1;
    u64 busy_ticks = 0;

    xil_printf("\r\n Acoustic echo canceller on the SIMD processor\r\n");
    if (simd_busy()) {
        xil_printf(" the processor is still in an earlier loop: reprogram the FPGA and run again\r\n");
        while (1);
    }
    wait_for_audio();
    xil_printf("\r\n %d samples (%d s at 8 kHz), %d taps, mu = %d/32768\r\n",
               (int)nsamp, (int)(nsamp / 8000), (int)taps, (int)mu);
    xil_printf(" e = d - y and g = mu * e are computed by %s\r\n", eg_in_simd ? "the SIMD processor" : "the ARM");

    xil_printf(" running on the ARM alone ...\r\n");
    XTime_GetTime(&t0); run_arm(); XTime_GetTime(&t1);
    u32 ns_arm = ns_per_sample(t1 - t0);

    xil_printf(" running on the ARM with the SIMD processor ...\r\n");
    int rc = eg_in_simd ? hw_prepare_eg_simd() : hw_prepare_eg_arm();
    if (rc) {
        xil_printf(" setup failed: %s\r\n", simd_strerror(rc));
        while (1);
    }
    XTime_GetTime(&t0); u32 done = eg_in_simd ? run_hw_eg_simd(e_out, &busy_ticks) : run_hw_eg_arm(e_out, &busy_ticks); XTime_GetTime(&t1);
    u32 ns_hw = ns_per_sample(t1 - t0);

    u32 wrong = 0;
    for (u32 n = 0; n < done; n++) wrong += e_out[n] != e_arm[n];
    Xil_DCacheFlushRange((INTPTR)AEC_OUT_ADDR, nsamp * sizeof(s16));

    u32 x100 = ns_hw ? (u32)(((u64)ns_arm * 100u) / ns_hw) : 0;
    xil_printf("\r\n Time per sample (the limit for real time at 8 kHz is 125000 ns)\r\n");
    xil_printf("   ARM alone          %d ns\r\n", (int)ns_arm);
    xil_printf("   ARM + SIMD         %d ns   (processor busy %d ns)\r\n", (int)ns_hw, (int)ns_per_sample(busy_ticks));
    xil_printf("   speed-up           %d.%d%d\r\n", (int)(x100 / 100), (int)((x100 / 10) % 10), (int)(x100 % 10));
    xil_printf(" samples completed    %d of %d\r\n", (int)done, (int)nsamp);
    xil_printf(" outputs that differ  %d\r\n", (int)wrong);
    xil_printf(" %s\r\n", (done == nsamp && wrong == 0) ? "PASS" : "FAIL");

    xil_printf("\r\n Read the result from the XSCT console:\r\n");
    xil_printf("   mrd -bin -file audio_out.bin 0x%08x %d\r\n", (unsigned)AEC_OUT_ADDR, (int)(nsamp / 2));
    xil_printf(" FINISHED. Reprogram the FPGA before the next run.\r\n");
    while (1);
}
