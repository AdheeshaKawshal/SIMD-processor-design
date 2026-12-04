/*
 * Minimum SIMD test: use this to find out WHERE things stop (UART, bitstream, processor, DMA).
 * Replace test.c by this file in the Vitis project (or exclude test.c from the build).
 *
 * It prints a line at every step, so the last line on the terminal tells where it stopped:
 *   step 0  "alive"                    printed before anything else: if missing, the UART / ps7_init /
 *                                      BSP stdout / terminal settings are wrong (not the design)
 *   step 1  read of PROC_STATUS        first access to the SIMD hardware: if the next line is missing,
 *                                      the bitstream is not programmed or the address 0x40000000 is wrong
 *   step 2  program written + START    one VADD of 2 words (32 elements), d0 + d1 -> d2
 *   step 3  wait for DONE / ERROR      with a timeout, prints the status and the error code
 *   step 4  compare the 32 results     PASS / FAIL with the first wrong elements
 *
 * Instruction format (5-bit id field, 16 descriptors):  [31:27] opcode | [26:22] descriptor | operands
 */
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"

#define REG             0x40000000u     /* base address of S_AXI of the SIMD design */
#define PROC_CTRL       0x80            /* bit0 START, bit3 CLR_ERR */
#define PROC_STATUS     0x84            /* bit0 idle, bit1 busy, bit2 done, bit3 error */
#define PROC_INST_COUNT 0x88
#define PROC_PC         0x8C
#define PROC_ERR_CODE   0x90
#define INSTR_BASE      0x800

#define VADD            0x00u
#define SET_DDR_HI      0x10u
#define SET_DDR_LO      0x11u
#define SET_LBASE       0x12u
#define SET_STRIDE      0x13u
#define SET_SHAPE       0x14u
#define VLOAD_PAIR      0x19u
#define VSTORE          0x1Au
#define WAIT            0x1Du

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

#define A_ADDR          0x10000000u     /* input A (DDR) */
#define B_ADDR          0x10100000u     /* input B (DDR) */
#define R_ADDR          0x11000000u     /* result (DDR) */
#define NE              32              /* elements = 2 words of 16 */

static void hex4(u32 v)
{
    static const char h[] = "0123456789abcdef";
    for (int s = 12; s >= 0; s -= 4) xil_printf("%c", h[(v >> s) & 0xF]);
}

int main(void)
{
    volatile u16 *a = (u16 *)A_ADDR;
    volatile u16 *b = (u16 *)B_ADDR;
    volatile u16 *r = (u16 *)R_ADDR;
    int bad = 0;

    xil_printf("\r\n[step 0] alive: the UART works\r\n");

    /* ---- step 1: first access to the SIMD hardware ---- */
    xil_printf("[step 1] reading PROC_STATUS at 0x%08x ...\r\n", REG + PROC_STATUS);
    u32 st = R(PROC_STATUS);
    xil_printf("[step 1] PROC_STATUS = 0x%08x (bit0 idle, bit1 busy, bit2 done, bit3 error)\r\n", st);
    if (st & 0x8) {
        xil_printf("[step 1] a stale error was set, error code %d: clearing it\r\n", R(PROC_ERR_CODE));
        W(PROC_CTRL, 0x8);
    }

    /* ---- data: A[e] = e, B[e] = 100 + 3 e, result region marked ---- */
    for (int e = 0; e < NE; e++) {
        a[e] = (u16)e;
        b[e] = (u16)(100 + 3 * e);
        r[e] = 0xBEEF;
    }
    Xil_DCacheFlushRange(A_ADDR, NE * 2);
    Xil_DCacheFlushRange(B_ADDR, NE * 2);
    Xil_DCacheFlushRange(R_ADDR, NE * 2);

    /* ---- step 2: the program: d2 = d0 + d1, stored to DDR ---- */
    const u32 prog[] = {
        DDR_HI(0, A_ADDR), DDR_LO(0, A_ADDR), LBASE(0, 0), STRIDE(0, 0), SHAPE(0, 1, NE),
        DDR_HI(1, B_ADDR), DDR_LO(1, B_ADDR), LBASE(1, 0), STRIDE(1, 0), SHAPE(1, 1, NE),
        DDR_HI(2, R_ADDR), DDR_LO(2, R_ADDR), LBASE(2, 0), STRIDE(2, 0),
        LOAD_PAIR(0, 1),
        COMP(VADD, 2, 0, 1),
        STORE(2),
        WAIT_IDLE(2),
    };
    const int count = sizeof(prog) / sizeof(prog[0]);

    xil_printf("[step 2] writing %d instructions, then START\r\n", count);
    for (int i = 0; i < count; i++)
        W(INSTR_BASE + 4 * i, prog[i]);
    xil_printf("[step 2] instruction %d reads back as 0x%08x (wrote 0x%08x)\r\n",
               count - 1, R(INSTR_BASE + 4 * (count - 1)), prog[count - 1]);
    W(PROC_INST_COUNT, count);
    W(PROC_CTRL, 1);

    /* ---- step 3: wait for DONE or ERROR, with a timeout ---- */
    xil_printf("[step 3] waiting for DONE / ERROR ...\r\n");
    u32 t;
    for (t = 0; t < 20000000u; t++) {
        st = R(PROC_STATUS);
        if (st & 0xC) break;
    }
    xil_printf("[step 3] PROC_STATUS = 0x%08x, pc = %d, polls = %d\r\n", st, (int)R(PROC_PC), (int)t);
    if (!(st & 0xC)) {
        xil_printf("[step 3] TIMEOUT: the program never finished (a DMA or the AXI-Lite config path is stuck)\r\n");
        while (1);
    }
    if (st & 0x8) {
        xil_printf("[step 3] ERROR code %d (1 opcode, 2 descriptor, 3 DMA, 4 size, 5 count)\r\n", (int)R(PROC_ERR_CODE));
        while (1);
    }

    /* ---- step 4: compare ---- */
    Xil_DCacheInvalidateRange(R_ADDR, NE * 2);
    for (int e = 0; e < NE; e++) {
        u16 want = (u16)(a[e] + b[e]);
        if (r[e] != want) {
            if (bad < 6) {
                xil_printf("  element %d: hardware ", e);
                hex4(r[e]);
                xil_printf(", expected ");
                hex4(want);
                xil_printf("\r\n");
            }
            bad++;
        }
    }
    if (bad == 0) xil_printf("[step 4] PASS: all %d results are correct\r\n", NE);
    else          xil_printf("[step 4] FAIL: %d of %d results are wrong\r\n", bad, NE);

    while (1);
}
