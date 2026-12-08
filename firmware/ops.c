/*
 * Layers 2-4: emitters, generators and helpers. Only the cache wrappers touch hardware;
 * everything else just fills a simd_prog_t, so it can be checked by printing the words.
 */
#include "accel.h"
#include "xil_cache.h"

/* TRY(call): if the call returns an error code, return it from the current function at once. */
#define TRY(x)  do { int rc_ = (x); if (rc_) return rc_; } while (0)

/* ================================================================== layer 4: helpers */

/* Row length after padding to a multiple of 16 elements, for example 20 columns become 32. */
u32 simd_pitch(u32 cols)
{
    return SIMD_PITCH(cols);
}

/* Size of a matrix in 256-bit buffer words (rows x words per row). One word is 32 bytes. */
u32 simd_words(u32 rows, u32 cols)
{
    return rows * (SIMD_PITCH(cols) / SIMD_LANES);
}

/* Cache handling. The DMA engines read and write DDR directly and do not see the ARM's data cache:
 *   flush      before the processor READS data the ARM has written
 *   invalidate before the ARM READS data the processor has written
 */
void simd_flush(const void *p, u32 bytes)
{
    Xil_DCacheFlushRange((INTPTR)p, bytes);
}

void simd_invalidate(void *p, u32 bytes)
{
    Xil_DCacheInvalidateRange((INTPTR)p, bytes);
}

/* Text for a return code of the library. */
const char *simd_strerror(int code)
{
    switch (code) {
    case SIMD_OK:            return "ok";
    case SIMD_ERR_ARG:       return "bad argument";
    case SIMD_ERR_TOO_BIG:   return "does not fit a local buffer (needs tiling)";
    case SIMD_ERR_ALIGN:     return "DDR address not 32-byte aligned";
    case SIMD_ERR_PROG_FULL: return "program longer than the instruction memory";
    case SIMD_ERR_HW:        return "processor reported an error";
    case SIMD_ERR_TIMEOUT:   return "timeout";
    case SIMD_ERR_BUSY:      return "processor busy (a JUMP loop is still waiting?), reset the PL";
    default:                 return "unknown";
    }
}

/* ================================================================== layer 2: emitters */

/* Start a new, empty program. */
void simd_prog_init(simd_prog_t *p)
{
    p->n = 0;
}

/* Append one instruction word. */
int simd_emit(simd_prog_t *p, u32 word)
{
    if (p->n >= SIMD_MAX_INSTR) return SIMD_ERR_PROG_FULL;
    p->w[p->n++] = word;
    return SIMD_OK;
}

int simd_emit_desc(simd_prog_t *p, u32 d, u32 ddr, u32 lbase, u32 stride_words, u32 rows, u32 cols)
{
    /* descriptors keep their fields between programs, so every field is set every time */
    TRY(simd_emit(p, SIMD_I_DDR_HI(d, ddr)));
    TRY(simd_emit(p, SIMD_I_DDR_LO(d, ddr)));
    TRY(simd_emit(p, SIMD_I_LBASE(d, lbase)));
    TRY(simd_emit(p, SIMD_I_STRIDE(d, stride_words)));
    if (rows != 0)
        TRY(simd_emit(p, SIMD_I_SHAPE(d, rows, cols)));
    return SIMD_OK;
}

/* Descriptor of a result: where to store it in DDR, where to place it in the buffers and in which
 * buffer (pool). No shape is set, because the hardware takes it from the computation.
 */
int simd_emit_dst(simd_prog_t *p, u32 d, u32 ddr, u32 lbase, u32 pool, u32 stride_words)
{
    if (pool > 2) return SIMD_ERR_ARG;
    TRY(simd_emit(p, SIMD_I_DDR_HI(d, ddr)));
    TRY(simd_emit(p, SIMD_I_DDR_LO(d, ddr)));
    TRY(simd_emit(p, SIMD_I_LBASE_POOL(d, lbase, pool)));
    TRY(simd_emit(p, SIMD_I_STRIDE(d, stride_words)));
    return SIMD_OK;
}

/* ================================================================== layer 3: generators */

/* The rows and cols fields have 11 bits (at most 2047), so a long vector is described as a matrix
 * with rows of 1024 elements.
 */
int simd_vector_shape(u32 n, u32 *rows, u32 *cols)
{
    if (n == 0) return SIMD_ERR_ARG;
    if (n <= SIMD_MAX_DIM) { *rows = 1; *cols = n; return SIMD_OK; }
    if (n % 1024u)         return SIMD_ERR_ARG;            /* a long vector is split into rows of 1024 */
    *rows = n / 1024u;
    *cols = 1024u;
    return SIMD_OK;
}

/* An operand must have a valid size, fit in one buffer and start on a 32-byte boundary in DDR.
 * The hardware does not check buffer bounds, so the library does.
 */
static int check_operand(u32 addr, u32 rows, u32 cols)
{
    if (rows == 0 || cols == 0)                            return SIMD_ERR_ARG;
    if (rows > SIMD_MAX_DIM || cols > SIMD_MAX_DIM)        return SIMD_ERR_TOO_BIG;
    if (simd_words(rows, cols) > SIMD_BUF_WORDS)           return SIMD_ERR_TOO_BIG;
    if (addr & 31u)                                        return SIMD_ERR_ALIGN;
    return SIMD_OK;
}

/* the shape of the result of op on A (ar x ac) and B (br x bc); also checks that the shapes fit together */
static int result_shape(u32 op, u32 scalar, u32 ar, u32 ac, u32 br, u32 bc, u32 *rr, u32 *rc)
{
    if (op > SIMD_OP_VDOT || (scalar && op != SIMD_OP_VMUL)) return SIMD_ERR_ARG;

    if (op == SIMD_OP_MMUL) {
        if (ac != br) return SIMD_ERR_ARG;
        *rr = ar; *rc = bc;
    } else if (scalar) {
        if (ar != 1 || ac != 1) return SIMD_ERR_ARG;
        *rr = br; *rc = bc;
    } else {
        if (ar != br || ac != bc) return SIMD_ERR_ARG;
        if (op == SIMD_OP_VDOT) { *rr = 1; *rc = 1; }
        else                    { *rr = ar; *rc = ac; }
    }
    return SIMD_OK;
}

/* Builds the standard program of one operation:
 *     set up d0 (A), d1 (B), d2 (result)
 *     VLOAD_PAIR d0, d1         load both operands in parallel
 *     compute    d2, d0, d1
 *     VSTORE     d2             store the result
 *     WAIT       d2, idle       wait until the store has finished
 */
int simd_gen_compute(simd_prog_t *p, u32 op, u32 scalar, u32 a, u32 ar, u32 ac, u32 b, u32 br, u32 bc, u32 r)
{
    u32 rr, rc;

    if (p == 0) return SIMD_ERR_ARG;
    TRY(check_operand(a, ar, ac));
    TRY(check_operand(b, br, bc));
    TRY(result_shape(op, scalar, ar, ac, br, bc, &rr, &rc));
    TRY(check_operand(r, rr, rc));

    simd_prog_init(p);

    /* d0 = A (pool A word 0), d1 = B (pool B word 0), d2 = R (output word 0) */
    TRY(simd_emit_desc(p, 0, a, 0, 0, ar, ac));
    TRY(simd_emit_desc(p, 1, b, 0, 0, br, bc));
    TRY(simd_emit_desc(p, 2, r, 0, 0, 0, 0));              /* result shape comes from the compute */

    TRY(simd_emit(p, SIMD_I_LOAD_PAIR(0, 1)));             /* d0 -> pool A, d1 -> pool B */
    TRY(simd_emit(p, scalar ? SIMD_I_COMP_S(op, 2, 0, 1) : SIMD_I_COMP(op, 2, 0, 1)));
    TRY(simd_emit(p, SIMD_I_STORE(2)));
    TRY(simd_emit(p, SIMD_I_WAIT_IDLE(2)));
    return SIMD_OK;
}

/* Add and subtract (vector or matrix): both operands have the same shape. */
int simd_gen_binary(simd_prog_t *p, u32 op, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    if (op > SIMD_OP_MSUB) return SIMD_ERR_ARG;
    return simd_gen_compute(p, op, 0, a, rows, cols, b, rows, cols, r);
}

int simd_gen_vadd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n)
{
    u32 rows, cols;
    TRY(simd_vector_shape(n, &rows, &cols));
    return simd_gen_binary(p, SIMD_OP_VADD, a, b, r, rows, cols);
}

int simd_gen_vsub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n)
{
    u32 rows, cols;
    TRY(simd_vector_shape(n, &rows, &cols));
    return simd_gen_binary(p, SIMD_OP_VSUB, a, b, r, rows, cols);
}

int simd_gen_madd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    return simd_gen_binary(p, SIMD_OP_MADD, a, b, r, rows, cols);
}

int simd_gen_msub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    return simd_gen_binary(p, SIMD_OP_MSUB, a, b, r, rows, cols);
}

/* Transpose has only one operand, so it loads d0 alone into buffer A. */
int simd_gen_transpose(simd_prog_t *p, u32 a, u32 r, u32 rows, u32 cols)
{
    if (p == 0) return SIMD_ERR_ARG;
    TRY(check_operand(a, rows, cols));
    TRY(check_operand(r, cols, rows));             /* the result has its own row padding */

    simd_prog_init(p);
    TRY(simd_emit_desc(p, 0, a, 0, 0, rows, cols));
    TRY(simd_emit_desc(p, 2, r, 0, 0, 0, 0));      /* result shape comes from the compute */
    TRY(simd_emit(p, SIMD_I_LOAD(0, 0)));          /* d0 -> pool A */
    TRY(simd_emit(p, SIMD_I_COMP(SIMD_OP_MTRANS, 2, 0, 0)));   /* the second source field is ignored */
    TRY(simd_emit(p, SIMD_I_STORE(2)));
    TRY(simd_emit(p, SIMD_I_WAIT_IDLE(2)));
    return SIMD_OK;
}

/* ================================================================== high level */

/* One complete call: build the program, flush the data, run, invalidate the result.
 * All the one-call functions below end up here (transpose has its own version).
 */
static int run_compute(u32 op, u32 scalar, const u16 *a, u32 ar, u32 ac, const u16 *b, u32 br, u32 bc, u16 *r)
{
    simd_prog_t prog;
    u32 rr, rc;

    TRY(simd_gen_compute(&prog, op, scalar, (u32)(UINTPTR)a, ar, ac, (u32)(UINTPTR)b, br, bc, (u32)(UINTPTR)r));
    TRY(result_shape(op, scalar, ar, ac, br, bc, &rr, &rc));

    simd_flush(a, simd_words(ar, ac) * 32u);
    simd_flush(b, simd_words(br, bc) * 32u);
    simd_flush(r, simd_words(rr, rc) * 32u);       /* so no dirty line is written back over the PL result */

    TRY(simd_run(&prog));

    simd_invalidate(r, simd_words(rr, rc) * 32u);  /* the ARM now reads what the PL wrote */
    return SIMD_OK;
}

/* Vector operations: turn the element count into rows and columns first. */
static int run_vector(u32 op, const u16 *a, const u16 *b, u16 *r, u32 n)
{
    u32 rows, cols;
    TRY(simd_vector_shape(n, &rows, &cols));
    return run_compute(op, 0, a, rows, cols, b, rows, cols, r);
}

int simd_vadd(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_vector(SIMD_OP_VADD, a, b, r, n);
}

int simd_vsub(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_vector(SIMD_OP_VSUB, a, b, r, n);
}

int simd_vmul(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_vector(SIMD_OP_VMUL, a, b, r, n);
}

int simd_vmuls(const u16 *s, const u16 *b, u16 *r, u32 n)
{
    u32 rows, cols;
    TRY(simd_vector_shape(n, &rows, &cols));
    return run_compute(SIMD_OP_VMUL, 1, s, 1, 1, b, rows, cols, r);
}

int simd_vdot(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_vector(SIMD_OP_VDOT, a, b, r, n);
}

int simd_madd(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols)
{
    return run_compute(SIMD_OP_MADD, 0, a, rows, cols, b, rows, cols, r);
}

int simd_msub(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols)
{
    return run_compute(SIMD_OP_MSUB, 0, a, rows, cols, b, rows, cols, r);
}

int simd_mmul(const u16 *a, const u16 *b, u16 *r, u32 m, u32 k, u32 n)
{
    return run_compute(SIMD_OP_MMUL, 0, a, m, k, b, k, n, r);
}

int simd_mtrans(const u16 *a, u16 *r, u32 rows, u32 cols)
{
    simd_prog_t prog;

    TRY(simd_gen_transpose(&prog, (u32)(UINTPTR)a, (u32)(UINTPTR)r, rows, cols));
    simd_flush(a, simd_words(rows, cols) * 32u);
    simd_flush(r, simd_words(cols, rows) * 32u);
    TRY(simd_run(&prog));
    simd_invalidate(r, simd_words(cols, rows) * 32u);
    return SIMD_OK;
}
