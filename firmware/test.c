#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"

#define REG            0x40000000

#define RD_CONTROL     0x00
#define RD_SRC_ADDR    0x04
#define RD_LENGTH      0x08   // bytes
#define RD_STATUS      0x0C   // bit0 DONE, bit2 ERR
#define WR_DST_ADDR    0x14
#define WR_LENGTH      0x18
#define WR_STATUS      0x1C
#define COMPUTE_STATUS 0x20

#define RX_BASE        0x40   // regs 16..23: first 8 S_AXIS beats (low 32 bits)
#define RX_N           8

#define ST_DONE 0x1
#define ST_ERR  0x4

#define SRC_ADDR 0x10000000
#define DST_ADDR 0x11000000
#define MARKER   0xDEADBEEFDEADBEEFULL
#define N        16           // number of 64-bit elements

#define W(o,v)  Xil_Out32(REG + (o), (v))
#define R(o)    Xil_In32(REG + (o))

static void p64(u64 v) { xil_printf("%08x%08x", (u32)(v >> 32), (u32)v); }

// Wait for DONE (bit0); returns 0 on success, -1 on error/timeout.
static int wait_done(u32 off, const char *name)
{
    for (u32 t = 0; t < 2000000; t++) {
        u32 s = R(off);
        if (s & ST_DONE) return 0;
        if ((off == RD_STATUS || off == WR_STATUS) && (s & ST_ERR)) {
            xil_printf("%s ERROR status=%08x\r\n", name, s);
            return -1;
        }
    }
    xil_printf("%s TIMEOUT\r\n", name);
    return -1;
}

int main(void)
{
    volatile u64 *src = (u64 *)SRC_ADDR;
    volatile u64 *dst = (u64 *)DST_ADDR;
    u32 len = N * 8;

    xil_printf("\r\n--- SIMD copy test (%d elements) ---\r\n", N);

    for (int i = 0; i < N; i++) {
        src[i] = ((u64)(0x5A000000u + i) << 32) | (u32)(0xA5FFFF00u + i * 3);
        dst[i] = MARKER;
    }
    Xil_DCacheFlushRange(SRC_ADDR, len);
    Xil_DCacheFlushRange(DST_ADDR, len);

    W(RD_SRC_ADDR, SRC_ADDR);  W(RD_LENGTH, len);
    W(WR_DST_ADDR, DST_ADDR);  W(WR_LENGTH, len);
    W(RD_CONTROL, 1);

    if (wait_done(RD_STATUS,      "READ DMA") ||
        wait_done(COMPUTE_STATUS, "COMPUTE")  ||
        wait_done(WR_STATUS,      "WRITE DMA")) {
        xil_printf("aborted\r\n");
        while (1);
    }

    Xil_DCacheInvalidateRange(DST_ADDR, len);

    int errors = 0;
    for (int i = 0; i < N; i++) {
        u64 exp = src[i], got = dst[i];
        xil_printf("[%02d] exp=", i); p64(exp);
        xil_printf(" got=");          p64(got);
        if (exp == got) xil_printf("  MATCH\r\n");
        else          { xil_printf("  MISMATCH\r\n"); errors++; }
    }

    xil_printf("Result: %d/%d match, %d mismatch -> %s\r\n",
               N - errors, N, errors, errors ? "FAIL" : "PASS");

    // First 8 beats seen on the input stream (low 32 bits), captured in RTL
    xil_printf("\r\nS_AXIS capture (low 32 bits of first %d beats):\r\n", RX_N);
    for (int k = 0; k < RX_N; k++) {
        u32 exp = (u32)src[k];
        u32 got = R(RX_BASE + 4 * k);
        xil_printf("[%d] exp=%08x got=%08x  %s\r\n", k, exp, got,
                   exp == got ? "MATCH" : "MISMATCH");
    }
    while (1);
}
