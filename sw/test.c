/*
 * Simple SIMD processor test (Zybo Z7 / Zynq-7000).
 *
 * Writes a small program (raw instruction words built from opcodes) into the
 * instruction memory, runs it, and prints the result stored in DDR.
 *
 *   R[i] = A[i] + B[i]      (64-bit words)
 *
 * Instruction format:  [31:27] opcode | [26:23] descriptor | [22:0] operands
 *
 * The pool is not set by any SET_* instruction: VLOAD_PAIR loads its first
 * descriptor into pool A and its second into pool B, VSTORE uses the result pool.
 * A vector sits in the BRAM slot of its descriptor id (256 words per slot), so
 * one vector holds at most 256 words.
 */
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"

#define REG             0x40000000u     /* base address of S_AXI of SIMD_top */
#define PROC_CTRL       0x80            /* bit0 START, bit3 CLR_ERR */
#define PROC_STATUS     0x84            /* bit0 idle, bit1 busy, bit2 done, bit3 error */
#define PROC_INST_COUNT 0x88
#define PROC_ERR_CODE   0x90
#define INSTR_BASE      0x800

/* opcodes */
#define SET_DDR_HI      0x10u
#define SET_DDR_LO      0x11u
#define SET_SHAPE       0x14u           /* rows [21:11], length [10:0] */
#define VLOAD_PAIR      0x19u
#define VSTORE          0x1Au
#define WAIT            0x1Du

/* DDR buffers */
#define A_ADDR          0x10000000u
#define B_ADDR          0x10100000u
#define R_ADDR          0x11000000u
#define N               16              /* number of 64-bit words, 1..256 */

#define W(o, v)  Xil_Out32(REG + (o), (v))
#define R(o)     Xil_In32(REG + (o))

/* instruction = opcode, descriptor, operand */
#define INSTR(op, d, x)  (((op) << 27) | ((d) << 23) | (x))

/* one vector of `len` words (a plain vector has 1 row) */
#define SHAPE(d, len)    INSTR(SET_SHAPE, d, (1u << 11) | (len))

int main(void)
{
    volatile u64 *a = (u64 *)A_ADDR;
    volatile u64 *b = (u64 *)B_ADDR;
    volatile u64 *r = (u64 *)R_ADDR;

    /* the program: d0 = A, d1 = B, d2 = result */
    const u32 prog[] = {
        /* d0: vector A */
        INSTR(SET_DDR_HI, 0, A_ADDR >> 16),
        INSTR(SET_DDR_LO, 0, A_ADDR & 0xFFFF),
        SHAPE(0, N),
        /* d1: vector B */
        INSTR(SET_DDR_HI, 1, B_ADDR >> 16),
        INSTR(SET_DDR_LO, 1, B_ADDR & 0xFFFF),
        SHAPE(1, N),
        /* d2: result */
        INSTR(SET_DDR_HI, 2, R_ADDR >> 16),
        INSTR(SET_DDR_LO, 2, R_ADDR & 0xFFFF),
        SHAPE(2, N),
        /* run */
        (VLOAD_PAIR << 27) | (0 << 23) | (1 << 19),   /* d0 -> pool A, d1 -> pool B */
        INSTR(VSTORE, 2, 0),                          /* store result (d2) */
        (WAIT << 27) | (2 << 23) | (1 << 22),         /* wait for the store to finish */
    };
    const int count = sizeof(prog) / sizeof(prog[0]);

    /* input data, clear the result */
    for (int i = 0; i < N; i++) {
        a[i] = i;
        b[i] = 100 + i;
        r[i] = 0;
    }
    Xil_DCacheFlushRange(A_ADDR, N * 8);
    Xil_DCacheFlushRange(B_ADDR, N * 8);
    Xil_DCacheFlushRange(R_ADDR, N * 8);

    /* write program, start, wait */
    for (int i = 0; i < count; i++)
        W(INSTR_BASE + 4 * i, prog[i]);
    W(PROC_INST_COUNT, count);
    W(PROC_CTRL, 1);

    u32 st;
    do { st = R(PROC_STATUS); } while (!(st & 0xC));   /* DONE or ERROR */

    if (st & 0x8) {
        xil_printf("ERROR, code %d\r\n", R(PROC_ERR_CODE));
        W(PROC_CTRL, 0x8);
        while (1);
    }

    /* the result is in DDR at R_ADDR */
    Xil_DCacheInvalidateRange(R_ADDR, N * 8);
    for (int i = 0; i < N; i++)
        xil_printf("R[%d] = %d   (A=%d + B=%d)\r\n",
                   i, (u32)r[i], (u32)a[i], (u32)b[i]);

    while (1);
}
