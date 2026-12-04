/*
 * Example: vector addition and matrix addition with the SIMD library.
 *
 *   1. vector add, low-level calls: build the program, flush, run, invalidate (every step visible)
 *   2. matrix add, high-level call: one function does all of it
 *
 * Both results are checked against a software reference.
 */
#include "simd.h"
#include "xil_printf.h"

/* ---------------------------------------------------------------- data (static arrays, placed
 * by the linker in DDR). Aligned to 32 bytes because the PL moves whole 256-bit words. */
#define ALIGN8  __attribute__((aligned(32)))

#define VEC_N       32                          /* elements, a multiple of 16 */

#define MAT_ROWS    6
#define MAT_COLS    10                          /* not a multiple of 16 ... */
#define MAT_PITCH   ((int)SIMD_PITCH(MAT_COLS)) /* ... so every row is padded to 16 elements */

static u16 va[VEC_N]                  ALIGN8;
static u16 vb[VEC_N]                  ALIGN8;
static u16 vr[VEC_N]                  ALIGN8;

static u16 ma[MAT_ROWS * MAT_PITCH]   ALIGN8;
static u16 mb[MAT_ROWS * MAT_PITCH]   ALIGN8;
static u16 mr[MAT_ROWS * MAT_PITCH]   ALIGN8;

/* ================================================================== 1. vector add, low level */
static int example_vector_add(void)
{
    simd_prog_t prog;
    int bad = 0;

    xil_printf("\r\n--- vector add: %d elements (low-level calls) ---\r\n", VEC_N);

    for (int i = 0; i < VEC_N; i++) {
        va[i] = (u16)i;
        vb[i] = (u16)(100 + 3 * i);
        vr[i] = 0xBEEF;                              /* marker: untouched */
    }

    /* 1. generate the program (nothing runs yet) */
    int rc = simd_gen_vadd(&prog, (u32)(UINTPTR)va, (u32)(UINTPTR)vb, (u32)(UINTPTR)vr, VEC_N);
    if (rc) { xil_printf("generate failed: %s\r\n", simd_strerror(rc)); return 1; }
    xil_printf("program: %d instructions\r\n", (int)prog.n);

    /* 2. make the data visible to the PL */
    simd_flush(va, sizeof(va));
    simd_flush(vb, sizeof(vb));
    simd_flush(vr, sizeof(vr));

    /* 3. load, start, wait */
    rc = simd_run(&prog);
    if (rc) { xil_printf("run failed: %s\r\n", simd_strerror(rc)); return 1; }

    /* 4. read the result */
    simd_invalidate(vr, sizeof(vr));

    for (int i = 0; i < VEC_N; i++) {
        u16 want = (u16)(va[i] + vb[i]);
        if (vr[i] != want) {
            xil_printf("  [%d] got %d, want %d\r\n", i, (int)vr[i], (int)want);
            bad++;
        }
    }
    xil_printf("vector add: %s (%d wrong)\r\n", bad ? "FAIL" : "PASS", bad);
    return bad;
}

/* ================================================================== 2. matrix add, high level */
static int example_matrix_add(void)
{
    int bad = 0;

    xil_printf("\r\n--- matrix add: %d x %d, row pitch %d (high-level call) ---\r\n",
               MAT_ROWS, MAT_COLS, MAT_PITCH);

    for (int r = 0; r < MAT_ROWS; r++)
        for (int c = 0; c < MAT_PITCH; c++) {
            int i = r * MAT_PITCH + c;
            /* real columns get values, the padding lanes get garbage on purpose */
            ma[i] = (c < MAT_COLS) ? (u16)(r * 100 + c)      : 0xAAAA;
            mb[i] = (c < MAT_COLS) ? (u16)(c * 7 + r + 1000) : 0x5555;
            mr[i] = 0xBEEF;
        }

    int rc = simd_madd(ma, mb, mr, MAT_ROWS, MAT_COLS);   /* generate + flush + run + invalidate */
    if (rc) { xil_printf("madd failed: %s\r\n", simd_strerror(rc)); return 1; }

    for (int r = 0; r < MAT_ROWS; r++)
        for (int c = 0; c < MAT_PITCH; c++) {
            int i = r * MAT_PITCH + c;
            u16 want = (c < MAT_COLS) ? (u16)(ma[i] + mb[i]) : 0;   /* padding comes back as 0 */
            if (mr[i] != want) {
                xil_printf("  (%d,%d) got %d, want %d\r\n", r, c, (int)mr[i], (int)want);
                bad++;
            }
        }

    /* print the first row of the result as a sample */
    xil_printf("row 0 of A + B:");
    for (int c = 0; c < MAT_COLS; c++) xil_printf(" %d", (int)mr[c]);
    xil_printf("\r\n");

    xil_printf("matrix add: %s (%d wrong)\r\n", bad ? "FAIL" : "PASS", bad);
    return bad;
}

int main(void)
{
    int failures = 0;

    xil_printf("\r\nSIMD library example: vector add and matrix add\r\n");

    failures += example_vector_add();
    failures += example_matrix_add();

    xil_printf("\r\n%s\r\n", failures ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED");
    while (1);
}
