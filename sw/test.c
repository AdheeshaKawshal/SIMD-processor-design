/*
 * SIMD processor bare-metal test (Zybo Z7 / Zynq-7000).
 *
 * Mirrors sim/simd_program_tb.sv: the PS writes a program into the instruction
 * memory, starts it, and the PL fetches / decodes it, loads vectors A and B with
 * two read DMAs, adds them in the DPU, and stores the result back to DDR with the
 * write DMA.
 *
 *   result[i] = A[i] + B[i]      (64-bit words, wrap-around)
 *
 * There are no DMA address / length / start registers any more: the DRAM address
 * and length of every transfer are set by SET_* instructions, and VLOAD /
 * VLOAD_PAIR / VSTORE start the DMAs.
 *
 * Register map (byte offsets from REG, see rtl/SIMD_wrapper.sv):
 *   0x24 RD_DMA_SR   0x28 WR_DMA_SR   0x2C DEBUG_STATUS   0x30 RDB_DMA_SR   (debug)
 *   0x40..0x5C RX_CAPTURE[0..7]       low 32 bits of the first 8 beats of input A
 *   0x80 PROC_CTRL   bit0 START, bit3 CLR_ERR (write 1)
 *   0x84 PROC_STATUS bit0 IDLE, bit1 BUSY, bit2 DONE, bit3 ERROR
 *   0x88 PROC_INST_COUNT   0x8C PROC_PC   0x90 PROC_ERR_CODE
 *   0x800 + 4*i  instruction memory (INSTR_SLOTS words)
 */
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"

#define REG             0x40000000u     /* base address of S_AXI of SIMD_top */

/* ---- CSR offsets ---- */
#define RD_DMA_SR       0x24
#define WR_DMA_SR       0x28
#define DEBUG_STATUS    0x2C
#define RDB_DMA_SR      0x30
#define RX_BASE         0x40
#define RX_N            8
#define PROC_CTRL       0x80
#define PROC_STATUS     0x84
#define PROC_INST_COUNT 0x88
#define PROC_PC         0x8C
#define PROC_ERR_CODE   0x90
#define INSTR_BASE      0x800
#define INSTR_SLOTS     32

#define CTRL_START      0x1u
#define CTRL_CLR_ERR    0x8u

#define ST_IDLE         0x1u
#define ST_BUSY         0x2u
#define ST_DONE         0x4u
#define ST_ERROR        0x8u

/* ---- error codes (PROC_ERR_CODE) ---- */
#define ERR_ILLEGAL_OP  1
#define ERR_DESC        2
#define ERR_DMA         3
#define ERR_BOUNDS      4
#define ERR_OVERRUN     5

/* ---- opcodes (architecture/simd_memory_isa.md) ---- */
#define OP_SET_DDR_HI   0x10u
#define OP_SET_DDR_LO   0x11u
#define OP_SET_LBASE    0x12u
#define OP_SET_VROWS    0x13u
#define OP_SET_VLENGTH  0x14u
#define OP_VLOAD        0x18u
#define OP_VLOAD_PAIR   0x19u
#define OP_VSTORE       0x1Au
#define OP_WAIT         0x1Du

/* descriptor pools: select the DMA channel */
#define POOL_A          0u      /* input A  : read DMA A  */
#define POOL_B          1u      /* input B  : read DMA B  */
#define POOL_R          2u      /* result   : write DMA   */

/* ---- DDR layout (byte addresses), 1 MB apart ---- */
#define A_ADDR          0x10000000u
#define B_ADDR          0x10100000u
#define R_ADDR          0x11000000u
#define MAX_WORDS       1023u
#define MARKER          0xDEADBEEFDEADBEEFULL

#define W(o, v)  Xil_Out32(REG + (o), (v))
#define R(o)     Xil_In32(REG + (o))

static void p64(u64 v) { xil_printf("%08x%08x", (u32)(v >> 32), (u32)v); }

/* ------------------------------------------------------------------ */
/* instruction builders                                                */
/* ------------------------------------------------------------------ */
static u32 i_set(u32 op, u32 d, u32 v)   { return (op << 27) | (d << 23) | (v & 0xFFFFu); }
static u32 i_lbase(u32 d, u32 pool, u32 off)
                                         { return (OP_SET_LBASE << 27) | (d << 23) | (pool << 21) | (off & 0xFFFFu); }
static u32 i_vload(u32 d)                { return (OP_VLOAD << 27) | (d << 23); }
static u32 i_vload_pair(u32 da, u32 db)  { return (OP_VLOAD_PAIR << 27) | (da << 23) | (db << 19); }
static u32 i_vstore(u32 d)               { return (OP_VSTORE << 27) | (d << 23); }
static u32 i_wait(u32 d, u32 mode)       { return (OP_WAIT << 27) | (d << 23) | (mode << 22); }

static u32 prog[INSTR_SLOTS];
static int plen;

static void emit(u32 w) { if (plen < INSTR_SLOTS) prog[plen++] = w; }

/* one complete descriptor: DRAM address, pool, 1 row, `len` words (5 instructions) */
static void emit_desc(u32 d, u32 ddr, u32 pool, u32 len)
{
    emit(i_set(OP_SET_DDR_HI, d, ddr >> 16));
    emit(i_set(OP_SET_DDR_LO, d, ddr & 0xFFFFu));
    emit(i_lbase(d, pool, 0));
    emit(i_set(OP_SET_VROWS, d, 1));
    emit(i_set(OP_SET_VLENGTH, d, len));
}

/* ------------------------------------------------------------------ */
/* run a program                                                       */
/* ------------------------------------------------------------------ */
static void dump_debug(void)
{
    xil_printf("  PROC_STATUS=%08x PC=%d ERR_CODE=%d\r\n",
               R(PROC_STATUS), R(PROC_PC), R(PROC_ERR_CODE));
    xil_printf("  DMA SR: readA=%08x readB=%08x write=%08x   DEBUG=%08x\r\n",
               R(RD_DMA_SR), R(RDB_DMA_SR), R(WR_DMA_SR), R(DEBUG_STATUS));
}

static void print_program(const char *name)
{
    xil_printf("  program '%s': %d instructions\r\n", name, plen);
}

/* write the program into instruction memory, set the length, start it */
static int load_and_start(int count)
{
    if (!(R(PROC_STATUS) & ST_IDLE)) {
        xil_printf("  processor is not idle (status=%08x)\r\n", R(PROC_STATUS));
        return -1;
    }
    for (int i = 0; i < plen; i++)
        W(INSTR_BASE + 4 * i, prog[i]);

    /* read back to be sure the instructions arrived */
    for (int i = 0; i < plen; i++) {
        u32 got = R(INSTR_BASE + 4 * i);
        if (got != prog[i]) {
            xil_printf("  instruction %d readback %08x, expected %08x\r\n", i, got, prog[i]);
            return -1;
        }
    }
    W(PROC_INST_COUNT, count);
    W(PROC_CTRL, CTRL_START);
    return 0;
}

/* poll PROC_STATUS until DONE or ERROR; returns the status, 0 on timeout */
static u32 wait_proc(u32 max_polls)
{
    for (u32 t = 0; t < max_polls; t++) {
        u32 s = R(PROC_STATUS);
        if (s & (ST_DONE | ST_ERROR)) return s;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* A + B test: load A and B, add, store to R, check against the PS     */
/* ------------------------------------------------------------------ */
static int test_ab(const char *name, u32 n, int use_pair)
{
    volatile u64 *a = (u64 *)A_ADDR;
    volatile u64 *b = (u64 *)B_ADDR;
    volatile u64 *r = (u64 *)R_ADDR;
    u32 len_bytes = n * 8;
    int errors = 0;

    xil_printf("\r\n==== %s: %d words, %s ====\r\n", name, n,
               use_pair ? "VLOAD_PAIR" : "VLOAD x2 + WAIT");

    for (u32 i = 0; i < n; i++) {
        a[i] = ((u64)(0x5A000000u + i) << 32) | (u32)(0xA5FFFF00u + i * 3);
        b[i] = ((u64)(0x10000000u * (i & 7)) << 32) | (u32)(0x01020304u + i * 7);
        r[i] = MARKER;
    }
    r[n] = MARKER;                                   /* guard word after the result */
    Xil_DCacheFlushRange(A_ADDR, len_bytes);
    Xil_DCacheFlushRange(B_ADDR, len_bytes);
    Xil_DCacheFlushRange(R_ADDR, len_bytes + 8);

    /* d0 = vector A, d1 = vector B, d2 = result */
    plen = 0;
    emit_desc(0, A_ADDR, POOL_A, n);
    emit_desc(1, B_ADDR, POOL_B, n);
    emit_desc(2, R_ADDR, POOL_R, n);
    if (use_pair) {
        emit(i_vload_pair(0, 1));
    } else {
        emit(i_vload(0));
        emit(i_vload(1));
        emit(i_wait(0, 0));                          /* until A is ready */
        emit(i_wait(1, 0));                          /* until B is ready */
    }
    emit(i_vstore(2));
    emit(i_wait(2, 1));                              /* until the store finished */
    print_program(name);

    if (load_and_start(plen)) return 1;

    u32 st = wait_proc(5000000u);
    if (!st) {
        xil_printf("  TIMEOUT waiting for DONE\r\n");
        dump_debug();
        return 1;
    }
    if (st & ST_ERROR) {
        xil_printf("  program raised ERROR, code %d\r\n", R(PROC_ERR_CODE));
        dump_debug();
        W(PROC_CTRL, CTRL_CLR_ERR);
        return 1;
    }

    Xil_DCacheInvalidateRange(R_ADDR, len_bytes + 8);
    for (u32 i = 0; i < n; i++) {
        u64 exp = a[i] + b[i], got = r[i];
        if (exp != got) {
            if (errors < 8) {
                xil_printf("  R[%d] exp=", i); p64(exp);
                xil_printf(" got=");           p64(got);
                xil_printf("  MISMATCH\r\n");
            }
            errors++;
        }
    }
    if (r[n] != MARKER) {
        xil_printf("  write DMA wrote past the end of the result\r\n");
        errors++;
    }

    /* first beats seen on input A (low 32 bits), captured in RTL */
    if (n >= RX_N) {
        for (int k = 0; k < RX_N; k++) {
            u32 exp = (u32)a[k], got = R(RX_BASE + 4 * k);
            if (exp != got) {
                xil_printf("  RX_CAPTURE[%d] exp=%08x got=%08x  MISMATCH\r\n", k, exp, got);
                errors++;
            }
        }
    }

    xil_printf("  %s: %d mismatch(es) in %d words\r\n", errors ? "FAIL" : "PASS", errors, (int)n);
    return errors != 0;
}

/* ------------------------------------------------------------------ */
/* error test: the program must stop with the expected error code      */
/* ------------------------------------------------------------------ */
static int test_err(const char *name, u32 expected, int count_override)
{
    xil_printf("\r\n==== error case: %s ====\r\n", name);
    print_program(name);

    if (load_and_start(count_override >= 0 ? count_override : plen)) return 1;

    u32 st = wait_proc(200000u);
    int bad = 0;
    if (!st) {
        xil_printf("  TIMEOUT, no error raised\r\n");
        dump_debug();
        return 1;
    }
    if (!(st & ST_ERROR)) {
        xil_printf("  expected ERROR, status=%08x\r\n", st);
        bad = 1;
    } else {
        u32 code = R(PROC_ERR_CODE);
        if (code != expected) {
            xil_printf("  ERR_CODE=%d, expected %d\r\n", code, expected);
            bad = 1;
        } else {
            xil_printf("  ERROR raised as expected, ERR_CODE=%d\r\n", code);
        }
    }

    W(PROC_CTRL, CTRL_CLR_ERR);                      /* CLR_ERR must clear it */
    if ((R(PROC_STATUS) & ST_ERROR) || R(PROC_ERR_CODE) != 0) {
        xil_printf("  ERROR not cleared by CLR_ERR\r\n");
        bad = 1;
    }
    xil_printf("  %s\r\n", bad ? "FAIL" : "PASS");
    return bad;
}

/* ------------------------------------------------------------------ */
int main(void)
{
    int fails = 0, tests = 0;

    xil_printf("\r\n--- SIMD processor test: descriptors + 3 DMAs, R = A + B ---\r\n");

    /* A + B runs, same cases as the simulation testbench */
    fails += test_ab("pair load",          16, 1); tests++;
    fails += test_ab("separate loads",     16, 0); tests++;
    fails += test_ab("single word",         1, 1); tests++;
    fails += test_ab("40 words",           40, 1); tests++;
    fails += test_ab("128 words",         128, 0); tests++;
    fails += test_ab("max length",   MAX_WORDS, 1); tests++;

    /* bad programs */
    plen = 0; emit(0x00000000u);                                  /* opcode 0: compute, not implemented */
    fails += test_err("illegal opcode", ERR_ILLEGAL_OP, -1); tests++;

    plen = 0; emit(i_vload(7));                                   /* descriptor never configured */
    fails += test_err("VLOAD of an unconfigured descriptor", ERR_DESC, -1); tests++;

    plen = 0; emit_desc(0, A_ADDR, POOL_R, 8); emit(i_vload(0));  /* result-pool descriptor used for a load */
    fails += test_err("VLOAD of a result-pool descriptor", ERR_DESC, -1); tests++;

    plen = 0; emit_desc(0, A_ADDR, POOL_A, 0); emit(i_vload(0));  /* zero length */
    fails += test_err("VLOAD with zero length", ERR_BOUNDS, -1); tests++;

    plen = 0; emit_desc(0, A_ADDR, POOL_A, 2000); emit(i_vload(0)); /* longer than the buffer */
    fails += test_err("VLOAD longer than the buffer", ERR_BOUNDS, -1); tests++;

    plen = 0; emit(i_vload(0));
    fails += test_err("INST_COUNT larger than instruction memory", ERR_OVERRUN, INSTR_SLOTS + 1); tests++;

    xil_printf("\r\n*** %s: %d of %d tests passed ***\r\n",
               fails ? "FAILED" : "PASSED", tests - fails, tests);
    while (1);
}
