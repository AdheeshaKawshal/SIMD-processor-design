/*
 * Layers 2-4: emitters, generators and helpers. Only the cache wrappers touch hardware;
 * everything else just fills a simd_prog_t, so it can be checked by printing the words.
 */
#include "simd.h"
#include "xil_cache.h"

#define TRY(x)  do { int rc_ = (x); if (rc_) return rc_; } while (0)

/* ================================================================== layer 4: helpers */

u32 simd_pitch(u32 cols)
{
    return SIMD_PITCH(cols);
}

u32 simd_words(u32 rows, u32 cols)
{
    return rows * (SIMD_PITCH(cols) / SIMD_LANES);
}

void simd_flush(const void *p, u32 bytes)
{
    Xil_DCacheFlushRange((INTPTR)p, bytes);
}

void simd_invalidate(void *p, u32 bytes)
{
    Xil_DCacheInvalidateRange((INTPTR)p, bytes);
}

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

void simd_prog_init(simd_prog_t *p)
{
    p->n = 0;
}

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

int simd_gen_binary(simd_prog_t *p, u32 op, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    if (p == 0 || op > SIMD_OP_MSUB)                       return SIMD_ERR_ARG;
    if (rows == 0 || cols == 0)                            return SIMD_ERR_ARG;
    if (rows > SIMD_MAX_DIM || cols > SIMD_MAX_DIM)        return SIMD_ERR_TOO_BIG;
    if (simd_words(rows, cols) > SIMD_BUF_WORDS)           return SIMD_ERR_TOO_BIG;
    if ((a | b | r) & 31u)                                  return SIMD_ERR_ALIGN;

    simd_prog_init(p);

    /* d0 = A (pool A word 0), d1 = B (pool B word 0), d2 = R (output word 0) */
    TRY(simd_emit_desc(p, 0, a, 0, 0, rows, cols));
    TRY(simd_emit_desc(p, 1, b, 0, 0, rows, cols));
    TRY(simd_emit_desc(p, 2, r, 0, 0, 0, 0));              /* result shape comes from the compute */

    TRY(simd_emit(p, SIMD_I_LOAD_PAIR(0, 1)));             /* d0 -> pool A, d1 -> pool B */
    TRY(simd_emit(p, SIMD_I_COMP(op, 2, 0, 1)));           /* d2 = d0 (op) d1 */
    TRY(simd_emit(p, SIMD_I_STORE(2)));
    TRY(simd_emit(p, SIMD_I_WAIT_IDLE(2)));
    return SIMD_OK;
}

int simd_gen_vadd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n)
{
    return simd_gen_binary(p, SIMD_OP_VADD, a, b, r, 1, n);
}

int simd_gen_vsub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 n)
{
    return simd_gen_binary(p, SIMD_OP_VSUB, a, b, r, 1, n);
}

int simd_gen_madd(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    return simd_gen_binary(p, SIMD_OP_MADD, a, b, r, rows, cols);
}

int simd_gen_msub(simd_prog_t *p, u32 a, u32 b, u32 r, u32 rows, u32 cols)
{
    return simd_gen_binary(p, SIMD_OP_MSUB, a, b, r, rows, cols);
}

/* ================================================================== high level */

static int run_binary(u32 op, const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols)
{
    simd_prog_t prog;
    u32 bytes = simd_words(rows, cols) * 32u;

    TRY(simd_gen_binary(&prog, op, (u32)(UINTPTR)a, (u32)(UINTPTR)b, (u32)(UINTPTR)r, rows, cols));

    simd_flush(a, bytes);
    simd_flush(b, bytes);
    simd_flush(r, bytes);                  /* so no dirty line is written back over the PL result */

    TRY(simd_run(&prog));

    simd_invalidate(r, bytes);             /* the ARM now reads what the PL wrote */
    return SIMD_OK;
}

int simd_vadd(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_binary(SIMD_OP_VADD, a, b, r, 1, n);
}

int simd_vsub(const u16 *a, const u16 *b, u16 *r, u32 n)
{
    return run_binary(SIMD_OP_VSUB, a, b, r, 1, n);
}

int simd_madd(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols)
{
    return run_binary(SIMD_OP_MADD, a, b, r, rows, cols);
}

int simd_msub(const u16 *a, const u16 *b, u16 *r, u32 rows, u32 cols)
{
    return run_binary(SIMD_OP_MSUB, a, b, r, rows, cols);
}
