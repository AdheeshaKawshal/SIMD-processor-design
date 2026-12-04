/*
 * Application: vector addition and matrix addition, using only the one-call library functions.
 *
 * The SIMD work is one line each (simd_vadd, simd_madd); the rest is small helpers for
 * filling the inputs and checking the result, so main() stays readable.
 *
 * Build either this file or example.c, not both: each has its own main().
 */
#include "simd.h"
#include "xil_printf.h"

#define ALIGN8  __attribute__((aligned(32)))    /* the PL moves whole 256-bit words */

/* ---------------------------------------------------------------- data (static, placed in DDR) */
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

/* ================================================================== helpers */

/* print the error text when a library call failed; returns 1 on failure, 0 on success */
static int failed(int rc, const char *what)
{
    if (rc == SIMD_OK) return 0;
    xil_printf("%s failed: %s\r\n", what, simd_strerror(rc));
    return 1;
}

static void fill_vectors(void)
{
    for (int i = 0; i < VEC_N; i++) {
        va[i] = (u16)i;
        vb[i] = (u16)(100 + 3 * i);
        vr[i] = 0xBEEF;                                   /* marker: untouched */
    }
}

static int check_vector_add(void)
{
    int bad = 0;

    for (int i = 0; i < VEC_N; i++) {
        u16 want = (u16)(va[i] + vb[i]);
        if (vr[i] != want) {
            xil_printf("  [%d] got %d, want %d\r\n", i, (int)vr[i], (int)want);
            bad++;
        }
    }
    return bad;
}

static void fill_matrices(void)
{
    for (int r = 0; r < MAT_ROWS; r++)
        for (int c = 0; c < MAT_PITCH; c++) {
            int i = r * MAT_PITCH + c;
            /* real columns get values, the padding lanes get garbage on purpose */
            ma[i] = (c < MAT_COLS) ? (u16)(r * 100 + c)      : 0xAAAA;
            mb[i] = (c < MAT_COLS) ? (u16)(c * 7 + r + 1000) : 0x5555;
            mr[i] = 0xBEEF;
        }
}

static int check_matrix_add(void)
{
    int bad = 0;

    for (int r = 0; r < MAT_ROWS; r++)
        for (int c = 0; c < MAT_PITCH; c++) {
            int i = r * MAT_PITCH + c;
            u16 want = (c < MAT_COLS) ? (u16)(ma[i] + mb[i]) : 0;   /* padding comes back as 0 */
            if (mr[i] != want) {
                xil_printf("  (%d,%d) got %d, want %d\r\n", r, c, (int)mr[i], (int)want);
                bad++;
            }
        }
    return bad;
}

/* ================================================================== the two jobs */

static int vector_add_job(void)
{
    xil_printf("\r\n--- vector add: %d elements ---\r\n", VEC_N);

    fill_vectors();
    if (failed(simd_vadd(va, vb, vr, VEC_N), "vector add")) return 1;

    int bad = check_vector_add();
    xil_printf("vector add: %s (%d wrong)\r\n", bad ? "FAIL" : "PASS", bad);
    return bad;
}

static int matrix_add_job(void)
{
    xil_printf("\r\n--- matrix add: %d x %d, row pitch %d ---\r\n", MAT_ROWS, MAT_COLS, MAT_PITCH);

    fill_matrices();
    if (failed(simd_madd(ma, mb, mr, MAT_ROWS, MAT_COLS), "matrix add")) return 1;

    int bad = check_matrix_add();
    xil_printf("matrix add: %s (%d wrong)\r\n", bad ? "FAIL" : "PASS", bad);
    return bad;
}

/* ================================================================== main */

int main(void)
{
    int failures = 0;

    xil_printf("\r\nSIMD application: vector add and matrix add\r\n");

    failures += vector_add_job();
    failures += matrix_add_job();

    xil_printf("\r\n%s\r\n", failures ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED");
    while (1);
}
