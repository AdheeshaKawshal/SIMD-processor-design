/*
 * SIMD processor software library: declarations.
 *
 * Layers
 *   1. driver     (driver.c)  load a program, start, wait, read errors
 *   2. emitters   (ops.c)     append instruction words to a program
 *   3. generators (ops.c)     build the whole program for one operation
 *   4. helpers    (ops.c)     sizes, checks, cache wrappers, high-level calls
 *
 * Data model: an element is a 16-bit value, a 256-bit word (32 bytes) holds 16 of them. A matrix is row-major
 * and every row is padded up to a whole number of words (pitch = ceil(cols / 16) * 16 elements).
 * A vector is a matrix with one row. DDR buffers must start on a 32-byte boundary.
 *
 * Instruction format (5-bit id fields, 16 descriptors in the table, ids 16..31 raise error 2):
 *   [31:27] opcode | [26:22] descriptor | [21:0] operands
 *   compute: dst [26:22], srcA [21:17], srcB [16:12], bit 11 = srcA is a scalar (VMUL.S)
 *   SET_LBASE: [17:16] = where a compute writes this descriptor's result (0 output buffer, 1 pool A, 2 pool B)
 *   JUMP: bit 26 = wait for the PS (finish everything, raise DONE with BUSY = 1, jump after GO), [9:0] target
 * Products and sums are narrowed from Q2.30 to Q1.15 with round half up (no saturation).
 * Matches sw/test.c.
 */
#ifndef ACCEL_H
#define ACCEL_H

#include "xil_types.h"

/* ---------------------------------------------------------------- hardware limits */
/* Limits used by the library to check its arguments. SIMD_MAX_INSTR is the limit of the library: the
 * instruction memory of the current hardware (block RAM) holds 512, and the programs built here are short.
 */
#define SIMD_MAX_INSTR   32u        /* instruction memory depth */
#define SIMD_BUF_WORDS   1024u      /* depth of each local buffer, in 256-bit words */
#define SIMD_LANES       16u        /* 16-bit elements per 256-bit word */
#define SIMD_MAX_DIM     2047u      /* rows and cols fields are 11 bits */
#define SIMD_NUM_DESC    16u        /* descriptors d0..d15 (the id field is 5 bits wide, 16..31 are errors) */

/* padded row length in elements (a macro, so it can size a static array) */
#define SIMD_PITCH(cols) ((((cols) + 15u) / 16u) * 16u)

/* ---------------------------------------------------------------- opcodes */
/* Value of instruction bits [31:27]. Must be the same as the OP_ constants in rtl/decoder.sv. */
#define SIMD_OP_VADD         0x00u
#define SIMD_OP_VSUB         0x01u
#define SIMD_OP_MADD         0x02u
#define SIMD_OP_MSUB         0x03u
#define SIMD_OP_MMUL         0x04u      /* C = A x B (A is M x K, B is K x N) */
#define SIMD_OP_VMUL         0x05u      /* element-wise Q1.15 product (a * b) >> 15 */
#define SIMD_OP_VDOT         0x06u      /* dot product, one 16-bit result in lane 0 */
#define SIMD_OP_MTRANS       0x07u      /* D = A transposed; one source. Needs a bitstream with transpose */
#define SIMD_OP_VLOAD        0x18u
#define SIMD_OP_SET_DDR_HI   0x10u
#define SIMD_OP_SET_DDR_LO   0x11u
#define SIMD_OP_SET_LBASE    0x12u
#define SIMD_OP_SET_STRIDE   0x13u
#define SIMD_OP_SET_SHAPE    0x14u
#define SIMD_OP_VLOAD_PAIR   0x19u
#define SIMD_OP_VSTORE       0x1Au
#define SIMD_OP_WAIT         0x1Du
#define SIMD_OP_JUMP         0x1Eu

/* ---------------------------------------------------------------- instruction builders */
/* Each macro builds one 32-bit instruction word by shifting the fields to their bit positions.
 * Example: SIMD_I_SHAPE(2, 8, 16) makes "descriptor 2 has 8 rows and 16 columns".
 */
#define SIMD_INSTR(op, d, x)        (((u32)(op) << 27) | ((u32)(d) << 22) | (u32)(x))
#define SIMD_I_DDR_HI(d, a)         SIMD_INSTR(SIMD_OP_SET_DDR_HI, d, (u32)(a) >> 16)
#define SIMD_I_DDR_LO(d, a)         SIMD_INSTR(SIMD_OP_SET_DDR_LO, d, (u32)(a) & 0xFFFFu)
#define SIMD_I_LBASE(d, b)          SIMD_INSTR(SIMD_OP_SET_LBASE, d, b)
#define SIMD_I_STRIDE(d, w)         SIMD_INSTR(SIMD_OP_SET_STRIDE, d, w)
#define SIMD_I_SHAPE(d, r, c)       SIMD_INSTR(SIMD_OP_SET_SHAPE, d, ((u32)(r) << 11) | (u32)(c))
#define SIMD_I_LOAD_PAIR(a, b)      (((u32)SIMD_OP_VLOAD_PAIR << 27) | ((u32)(a) << 22) | ((u32)(b) << 17))
#define SIMD_I_COMP(op, dst, a, b)  (((u32)(op) << 27) | ((u32)(dst) << 22) | ((u32)(a) << 17) | ((u32)(b) << 12))
#define SIMD_I_STORE(d)             SIMD_INSTR(SIMD_OP_VSTORE, d, 0)
#define SIMD_I_WAIT_IDLE(d)         (((u32)SIMD_OP_WAIT << 27) | ((u32)(d) << 22) | (1u << 21))
/* new in the current hardware */
#define SIMD_I_COMP_S(op, dst, a, b) (SIMD_I_COMP(op, dst, a, b) | (1u << 11))   /* VMUL.S: srcA is a 1 x 1 scalar */
#define SIMD_I_LBASE_POOL(d, b, pool) SIMD_INSTR(SIMD_OP_SET_LBASE, d, ((u32)(pool) << 16) | (u32)(b))  /* pool: 0 output buffer, 1 A, 2 B */
#define SIMD_I_LOAD(d, pool)        SIMD_INSTR(SIMD_OP_VLOAD, d, (u32)(pool) << 20)   /* single load; pool: 0 = A, 1 = B */

/* pc = target (an instruction index inside the program). wait = 1: first finish everything, raise DONE
 * (BUSY stays 1) and wait for simd_go(). A loop never ends by itself: only a reset of the PL stops it. */
#define SIMD_I_JUMP(target, wait)   (((u32)SIMD_OP_JUMP << 27) | ((u32)(wait) << 26) | (u32)(target))

/* ---------------------------------------------------------------- return codes */
enum {
    SIMD_OK = 0,
    SIMD_ERR_ARG        = -1,   /* bad argument (zero size, unknown op, ...) */
    SIMD_ERR_TOO_BIG    = -2,   /* does not fit a local buffer (this is where tiling will plug in) */
    SIMD_ERR_ALIGN      = -3,   /* a DDR address is not 32-byte aligned */
    SIMD_ERR_PROG_FULL  = -4,   /* more than SIMD_MAX_INSTR instructions */
    SIMD_ERR_HW         = -5,   /* the processor reported an error, see simd_get_error() */
    SIMD_ERR_TIMEOUT    = -6,   /* the processor did not finish in time */
    SIMD_ERR_BUSY       = -7    /* a program is still running (or waiting in a JUMP loop): reset the PL */
};

/* ---------------------------------------------------------------- program */
/* A program under construction: the instruction words and how many are used. It lives in ARM memory
 * until simd_load_program copies it into the processor.
 */
typedef struct {
    u32 w[SIMD_MAX_INSTR];
    u32 n;                      /* number of instructions in w[] */
} simd_prog_t;

/* ---------------------------------------------------------------- layer 1: driver */
int  simd_load_program(const simd_prog_t *p);   /* write the words and the count */
void simd_start(void);
int  simd_wait(u32 max_polls);                  /* until DONE (program end, or a JUMP waiting for GO) */
void simd_go(void);                             /* release a waiting JUMP; clears DONE */
int  simd_busy(void);                           /* 1 while a program runs or waits */
u32  simd_get_error(void);                      /* hardware error code (1 opcode, 2 descriptor, 3 DMA, 4 size, 5 count) */
void simd_clear_error(void);
int  simd_run(const simd_prog_t *p);            /* load + start + wait; clears a hardware error */

/* ---------------------------------------------------------------- layer 2: emitters */
void simd_prog_init(simd_prog_t *p);
int  simd_emit(simd_prog_t *p, u32 word);
/* the SET_* instructions for descriptor d; rows == 0 means "do not set a shape" (result descriptors) */
int  simd_emit_desc(simd_prog_t *p, u32 d, u32 ddr, u32 lbase, u32 stride_words, u32 rows, u32 cols);

/* a result descriptor: DDR address for VSTORE, BRAM placement and where a compute writes it
 * (pool: 0 output buffer, 1 input buffer A, 2 input buffer B); the shape comes from the compute */
int  simd_emit_dst(simd_prog_t *p, u32 d, u32 ddr, u32 lbase, u32 pool, u32 stride_words);

/* ---------------------------------------------------------------- layer 3: generators
 * One operation: R = A (op) B, A and B loaded to local word 0 of pool A / pool B, the result
 * stored from word 0 of the output buffer. Descriptors used: d0 = A, d1 = B, d2 = R.
 * Addresses are DDR byte addresses. Nothing is run; the program is only built. */
/* any compute operation (SIMD_OP_VADD .. SIMD_OP_VDOT); A is ar x ac, B is br x bc; scalar = 1: VMUL.S, A is 1 x 1 */
int simd_gen_compute(simd_prog_t *p, u32 op, u32 scalar, u32 a, u32 ar, u32 ac, u32 b, u32 br, u32 bc, u32 r);
/* the shape of an n-element vector: one row up to 2047 elements, rows of 1024 above that */
int simd_vector_shape(u32 n, u32 *rows, u32 *cols);
int simd_gen_binary(simd_prog_t *p, u32 op, u32 a, u32 b, u32 r, u32 rows, u32 cols);
int simd_gen_vadd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n);                 /* n elements */
int simd_gen_vsub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n);
int simd_gen_madd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols);
int simd_gen_msub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols);
/* R = A transposed: A is rows x cols, R is cols x rows. Descriptors: d0 = A, d2 = R. */
int simd_gen_transpose(simd_prog_t *p, u32 a, u32 r, u32 rows, u32 cols);

/* ---------------------------------------------------------------- layer 4: helpers */
u32  simd_pitch(u32 cols);                       /* padded row length in elements */
u32  simd_words(u32 rows, u32 cols);             /* footprint in 256-bit words */
void simd_flush(const void *p, u32 bytes);       /* ARM cache -> DDR, before the PL reads */
void simd_invalidate(void *p, u32 bytes);        /* drop the cached copy, before the ARM reads a PL result */
const char *simd_strerror(int code);

/* High level: generate + flush + run + invalidate in one call.
 * For matrices a, b, r point to arrays with the padded row length SIMD_PITCH(cols).
 * For vectors the arrays hold n elements rounded up to a multiple of 16. */
int simd_vadd(const u16 *a, const u16 *b, u16 *r, u32 n);
int simd_vsub(const u16 *a, const u16 *b, u16 *r, u32 n);
int simd_madd(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols);
int simd_msub(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols);
int simd_vmul(const u16 *a, const u16 *b, u16 *r, u32 n);                 /* element-wise Q1.15 product */
int simd_vmuls(const u16 *s, const u16 *b, u16 *r, u32 n);                /* s[0] x b; s holds 16 elements */
int simd_vdot(const u16 *a, const u16 *b, u16 *r, u32 n);                 /* r[0] = dot product; r holds 16 */
int simd_mmul(const u16 *a, const u16 *b, u16 *r, u32 m, u32 k, u32 n);   /* (m x k) x (k x n), rows padded */
int simd_mtrans(const u16 *a, u16 *r, u32 rows, u32 cols);                /* r (cols x rows) = a transposed */

#endif /* ACCEL_H */
