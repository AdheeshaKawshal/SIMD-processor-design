/*
 * SIMD processor test (Zybo Z7 / Zynq-7000).
 *
 * Writes small programs (raw instruction words built from opcodes) into the instruction
 * memory, runs them, and prints the input vectors / matrices and the hardware results as
 * readable tables. Every result is checked against a software reference.
 *
 *   1. vector add     VADD   R = A + B                      8 words = 32 elements, flat walk
 *   2. matrix add/sub MADD / MSUB  R = A +/- B              6 x 10 matrix, row by row
 *                     the last word of every row is only partly used (10 columns = 2.5 words,
 *                     padded to 12); the matrix ops write 0 into the padding lanes
 *   3. strided tile   MADD on a 4 x 8 tile of an 8 x 64-element matrix in DDR
 *                     (SET_STRIDE: one DMA transaction per tile row), the rest of the result
 *                     matrix has to stay untouched
 *
 * Reading the printout
 *   - vectors are printed 16 elements per line, with the index range of the line
 *   - matrices are printed as rows (r0, r1, ...) x columns (0, 1, ...); a matrix whose
 *     columns are not a multiple of 4 has padding lanes at the end of every row, printed
 *     after a '|' as 4-digit hex (inputs: garbage on purpose, matrix results: must be 0000)
 *   - a hardware result that differs from the expected value is followed by '*' (and the
 *     expected table is printed as well)
 *
 * Data model: an element is 16 bits (unsigned, wrap-around), a 64-bit word holds 4 of them
 * (four processing elements, one per lane). A matrix is stored row-major, every row padded
 * to a multiple of 4 elements, so a row of `cols` elements takes ceil(cols / 4) words.
 *
 * Instruction format:  [31:27] opcode | [26:23] descriptor | [22:0] operands
 *
 * The pool is not set by any SET_* instruction: VLOAD_PAIR loads its first descriptor
 * into pool A and its second into pool B, VSTORE uses the result pool. Every descriptor
 * is placed in its buffer by SET_LBASE (BRAM word address, the size comes from SET_SHAPE).
 * The hardware derives the footprint (words = rows * ceil(cols / 4)). The buffers are
 * 1024 words deep. Descriptors keep their fields between programs, so every program
 * sets everything it relies on (also SET_STRIDE, 0 = contiguous).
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
#define VADD            0x00u           /* dst [26:23], srcA [22:19], srcB [18:15]: flat vector op */
#define VSUB            0x01u
#define MADD            0x02u           /* same fields: matrix op, row by row, padding lanes = 0 */
#define MSUB            0x03u
#define SET_DDR_HI      0x10u
#define SET_DDR_LO      0x11u
#define SET_LBASE       0x12u           /* BRAM word address of the descriptor */
#define SET_STRIDE      0x13u           /* DDR row pitch in 64-bit words, 0 = contiguous */
#define SET_SHAPE       0x14u           /* rows [21:11], cols [10:0] in 16-bit elements */
#define VLOAD_PAIR      0x19u
#define VSTORE          0x1Au
#define WAIT            0x1Du

#define W(o, v)  Xil_Out32(REG + (o), (v))
#define R(o)     Xil_In32(REG + (o))

/* instruction builders */
#define INSTR(op, d, x)   (((u32)(op) << 27) | ((u32)(d) << 23) | (u32)(x))
#define DDR_HI(d, a)      INSTR(SET_DDR_HI, d, (u32)(a) >> 16)
#define DDR_LO(d, a)      INSTR(SET_DDR_LO, d, (u32)(a) & 0xFFFFu)
#define LBASE(d, base)    INSTR(SET_LBASE, d, base)
#define STRIDE(d, words)  INSTR(SET_STRIDE, d, words)
#define SHAPE(d, rows, cols) INSTR(SET_SHAPE, d, ((u32)(rows) << 11) | (u32)(cols))
#define LOAD_PAIR(a, b)   (((u32)VLOAD_PAIR << 27) | ((u32)(a) << 23) | ((u32)(b) << 19))
#define COMP(op, dst, a, b) (((u32)(op) << 27) | ((u32)(dst) << 23) | ((u32)(a) << 19) | ((u32)(b) << 15))
#define STORE(d)          INSTR(VSTORE, d, 0)
#define WAIT_IDLE(d)      (((u32)WAIT << 27) | ((u32)(d) << 23) | (1u << 22))

/* DDR buffers */
#define A_ADDR          0x10000000u     /* test 1: vectors */
#define B_ADDR          0x10100000u
#define R_ADDR          0x11000000u
#define MA_ADDR         0x12000000u     /* test 2: matrices */
#define MB_ADDR         0x12100000u
#define MR_ADDR         0x13000000u     /* MADD result */
#define MS_ADDR         0x13100000u     /* MSUB result */
#define TA_ADDR         0x14000000u     /* test 3: big matrices */
#define TB_ADDR         0x14100000u
#define TR_ADDR         0x15000000u

static int failures = 0;

/* ================================================================== printing helpers */

/* the bare minimum of xil_printf is used (%s %c %d), so this also works with the small printf */

static void put_num(u32 v, int width)            /* unsigned decimal, right aligned */
{
    char buf[12];
    int n = 0;

    if (v == 0) buf[n++] = '0';
    while (v) { buf[n++] = (char)('0' + v % 10); v /= 10; }
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static void put_hex4(u32 v)                      /* 4 hex digits */
{
    static const char hex[] = "0123456789abcdef";
    for (int s = 12; s >= 0; s -= 4) xil_printf("%c", hex[(v >> s) & 0xF]);
}

static void rule(char c)
{
    xil_printf("\r\n");
    for (int i = 0; i < 78; i++) xil_printf("%c", c);
    xil_printf("\r\n");
}

static void banner(const char *title)
{
    rule('=');
    xil_printf(" %s", title);
    rule('=');
}

/* a vector of n elements, 16 per line; with `exp`, a wrong element is followed by '*'.
 * returns the number of wrong elements */
static int print_vector(const char *title, const volatile u16 *v, int n, const u16 *exp)
{
    int bad = 0;

    xil_printf("\r\n %s   (%d elements = %d words)\r\n", title, n, n / 4);
    for (int base = 0; base < n; base += 16) {
        int last = (base + 15 < n) ? base + 15 : n - 1;
        xil_printf("   [");
        put_num(base, 2);
        xil_printf("..");
        put_num(last, 2);
        xil_printf("]");
        for (int e = base; e <= last; e++) {
            int wrong = exp && (v[e] != exp[e]);
            put_num(v[e], 6);
            xil_printf("%c", wrong ? '*' : ' ');
            bad += wrong;
        }
        xil_printf("\r\n");
    }
    return bad;
}

/* a rows x cols matrix stored with a row pitch of `pcols` elements. The columns are printed in
 * decimal; the pcols - cols padding lanes at the end of every row are printed in hex after a '|'.
 * With `exp` (same layout as the matrix), a wrong element is followed by '*'.
 * returns the number of wrong elements (padding lanes included) */
static int print_matrix(const char *title, const volatile u16 *m, int rows, int cols, int pcols, const u16 *exp)
{
    int bad = 0;

    xil_printf("\r\n %s   (%d rows x %d columns", title, rows, cols);
    if (pcols > cols) xil_printf(", %d padding lane(s) per row", pcols - cols);
    xil_printf(")\r\n       ");
    for (int c = 0; c < cols; c++) { put_num(c, 6); xil_printf(" "); }
    if (pcols > cols) xil_printf("  | pad");
    xil_printf("\r\n");

    for (int r = 0; r < rows; r++) {
        xil_printf("  r");
        put_num(r, 2);
        xil_printf(" |");
        for (int c = 0; c < cols; c++) {
            int i = r * pcols + c;
            int wrong = exp && (m[i] != exp[i]);
            put_num(m[i], 6);
            xil_printf("%c", wrong ? '*' : ' ');
            bad += wrong;
        }
        if (pcols > cols) {
            xil_printf(" |");
            for (int c = cols; c < pcols; c++) {
                int i = r * pcols + c;
                int wrong = exp && (m[i] != exp[i]);
                xil_printf(" ");
                put_hex4(m[i]);
                xil_printf("%c", wrong ? '*' : ' ');
                bad += wrong;
            }
        }
        xil_printf("\r\n");
    }
    return bad;
}

static void verdict(const char *name, int bad, int checked)
{
    if (bad == 0) {
        xil_printf("\r\n -> %s: PASS (%d values checked)\r\n", name, checked);
    } else {
        xil_printf("\r\n -> %s: FAIL, %d of %d values differ (marked *)\r\n", name, bad, checked);
        failures += bad;
    }
}

/* write a program, start it, wait for DONE; returns 0 when it finished without error */
static int run_program(const u32 *prog, int count)
{
    for (int i = 0; i < count; i++)
        W(INSTR_BASE + 4 * i, prog[i]);
    W(PROC_INST_COUNT, count);
    W(PROC_CTRL, 1);

    u32 st;
    do { st = R(PROC_STATUS); } while (!(st & 0xC));   /* DONE or ERROR */

    if (st & 0x8) {
        xil_printf("\r\n ERROR from the processor, code %d (1 opcode, 2 descriptor, 3 DMA, 4 size, 5 count)\r\n",
                   R(PROC_ERR_CODE));
        W(PROC_CTRL, 0x8);                             /* CLR_ERR */
        return -1;
    }
    xil_printf(" program of %d instructions finished\r\n", count);
    return 0;
}

/* ================================================================== 1. vector add */
#define N               8               /* number of 64-bit words, 1..1024 */
#define NE              (N * 4)         /* elements */

static void test_vector(void)
{
    volatile u16 *a = (u16 *)A_ADDR;
    volatile u16 *b = (u16 *)B_ADDR;
    volatile u16 *r = (u16 *)R_ADDR;
    u16 exp[NE];

    banner("TEST 1: vector add  VADD  R = A + B");
    xil_printf(" %d words = %d elements, flat walk, A -> pool A, B -> pool B, R at output word 0\r\n", N, NE);
    xil_printf(" program: SET_* d0 (A), d1 (B), d2 (R) | VLOAD_PAIR d0,d1 | VADD d2,d0,d1 | VSTORE d2 | WAIT d2\r\n");

    /* the program: d0 = A, d1 = B, d2 = result */
    const u32 prog[] = {
        DDR_HI(0, A_ADDR), DDR_LO(0, A_ADDR), LBASE(0, 0), STRIDE(0, 0), SHAPE(0, 1, NE),
        DDR_HI(1, B_ADDR), DDR_LO(1, B_ADDR), LBASE(1, 0), STRIDE(1, 0), SHAPE(1, 1, NE),
        DDR_HI(2, R_ADDR), DDR_LO(2, R_ADDR), LBASE(2, 0), STRIDE(2, 0),   /* result: shape comes from the compute */
        LOAD_PAIR(0, 1),                                  /* d0 -> pool A, d1 -> pool B */
        COMP(VADD, 2, 0, 1),                              /* d2 = d0 + d1, starts once both are loaded */
        STORE(2),                                         /* store result (d2) */
        WAIT_IDLE(2),                                     /* wait for the store to finish */
    };

    for (int e = 0; e < NE; e++) {
        a[e] = (u16)e;
        b[e] = (u16)(100 + 3 * e);
        r[e] = 0xBEEF;                                    /* untouched marker */
        exp[e] = (u16)(a[e] + b[e]);
    }
    Xil_DCacheFlushRange(A_ADDR, NE * 2);
    Xil_DCacheFlushRange(B_ADDR, NE * 2);
    Xil_DCacheFlushRange(R_ADDR, NE * 2);

    print_vector("Input A", a, NE, 0);
    print_vector("Input B", b, NE, 0);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(R_ADDR, NE * 2);
    int bad = print_vector("Output R = A + B  (hardware)", r, NE, exp);
    if (bad) print_vector("Expected R = A + B", exp, NE, 0);
    verdict("test 1", bad, NE);
}

/* ================================================================== 2. matrix add / sub */
#define MR_ROWS         6
#define MR_COLS         10              /* 2.5 words per row: the last word of a row is half used */
#define MR_PCOLS        12              /* padded to a multiple of 4 elements = 3 words per row */
#define MR_WORDS        (MR_ROWS * MR_PCOLS / 4)
#define MR_BYTES        (MR_WORDS * 8)

static void test_matrix(void)
{
    volatile u16 *a  = (u16 *)MA_ADDR;
    volatile u16 *b  = (u16 *)MB_ADDR;
    volatile u16 *ra = (u16 *)MR_ADDR;
    volatile u16 *rs = (u16 *)MS_ADDR;
    u16 ea[MR_ROWS * MR_PCOLS];
    u16 es[MR_ROWS * MR_PCOLS];

    banner("TEST 2: matrix add / subtract  MADD, MSUB  (row by row)");
    xil_printf(" %d x %d matrices: %d columns = 2.5 words, rows padded to %d elements (3 words), %d words in all\r\n",
               MR_ROWS, MR_COLS, MR_COLS, MR_PCOLS, MR_WORDS);
    xil_printf(" the 2 padding lanes of every row hold garbage in the inputs; the results must have 0000 there\r\n");
    xil_printf(" program: SET_* d0 (A), d1 (B), d2 (A+B), d3 (A-B) | VLOAD_PAIR d0,d1 | MADD d2,d0,d1 | MSUB d3,d0,d1\r\n");
    xil_printf("          | VSTORE d2 | VSTORE d3 | WAIT d3\r\n");

    /* d0 = A (pool A word 0), d1 = B (pool B word 0), d2 = A + B (output word 0), d3 = A - B (output word 32) */
    const u32 prog[] = {
        DDR_HI(0, MA_ADDR), DDR_LO(0, MA_ADDR), LBASE(0, 0), STRIDE(0, 0), SHAPE(0, MR_ROWS, MR_COLS),
        DDR_HI(1, MB_ADDR), DDR_LO(1, MB_ADDR), LBASE(1, 0), STRIDE(1, 0), SHAPE(1, MR_ROWS, MR_COLS),
        DDR_HI(2, MR_ADDR), DDR_LO(2, MR_ADDR), LBASE(2, 0),  STRIDE(2, 0),
        DDR_HI(3, MS_ADDR), DDR_LO(3, MS_ADDR), LBASE(3, 32), STRIDE(3, 0),
        LOAD_PAIR(0, 1),
        COMP(MADD, 2, 0, 1),                              /* d2 = d0 + d1, row by row */
        COMP(MSUB, 3, 0, 1),                              /* d3 = d0 - d1, runs after the MADD */
        STORE(2),
        STORE(3),
        WAIT_IDLE(3),
    };

    for (int r = 0; r < MR_ROWS; r++)
        for (int c = 0; c < MR_PCOLS; c++) {
            int i = r * MR_PCOLS + c;
            a[i]  = (c < MR_COLS) ? (u16)(r * 100 + c)      : 0xAAAA;   /* padding lanes hold garbage */
            b[i]  = (c < MR_COLS) ? (u16)(c * 7 + r + 1000) : 0x5555;
            ra[i] = 0xBEEF;                                              /* untouched marker */
            rs[i] = 0xBEEF;
            ea[i] = (c < MR_COLS) ? (u16)(a[i] + b[i]) : 0;              /* padding = 0 */
            es[i] = (c < MR_COLS) ? (u16)(a[i] - b[i]) : 0;
        }
    Xil_DCacheFlushRange(MA_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MB_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MR_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MS_ADDR, MR_BYTES);

    print_matrix("Input A", a, MR_ROWS, MR_COLS, MR_PCOLS, 0);
    print_matrix("Input B", b, MR_ROWS, MR_COLS, MR_PCOLS, 0);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(MR_ADDR, MR_BYTES);
    Xil_DCacheInvalidateRange(MS_ADDR, MR_BYTES);

    int bad_a = print_matrix("Output MADD: R = A + B  (hardware)", ra, MR_ROWS, MR_COLS, MR_PCOLS, ea);
    if (bad_a) print_matrix("Expected A + B", ea, MR_ROWS, MR_COLS, MR_PCOLS, 0);
    int bad_s = print_matrix("Output MSUB: R = A - B  (hardware, 16-bit wrap-around)", rs, MR_ROWS, MR_COLS, MR_PCOLS, es);
    if (bad_s) print_matrix("Expected A - B", es, MR_ROWS, MR_COLS, MR_PCOLS, 0);
    verdict("test 2 (MADD)", bad_a, MR_ROWS * MR_PCOLS);
    verdict("test 2 (MSUB)", bad_s, MR_ROWS * MR_PCOLS);
}

/* ================================================================== 3. strided tile */
#define BIG_ROWS        8
#define BIG_PW          16              /* big-matrix row pitch in 64-bit words */
#define BIG_PE          (BIG_PW * 4)    /* ... in 16-bit elements */
#define BIG_BYTES       (BIG_ROWS * BIG_PW * 8)
#define T_R0            2               /* tile position: row 2, word 4 (= element 16) */
#define T_C0W           4
#define T_ROWS          4
#define T_COLS          8               /* 2 words per tile row */
#define T_ADDR_OFF      (8u * (T_R0 * BIG_PW + T_C0W))      /* byte offset of the tile's first word */

static void test_tile(void)
{
    volatile u16 *a = (u16 *)TA_ADDR;
    volatile u16 *b = (u16 *)TB_ADDR;
    volatile u16 *r = (u16 *)TR_ADDR;
    u16 ta[T_ROWS * T_COLS], tb[T_ROWS * T_COLS], tr[T_ROWS * T_COLS], te[T_ROWS * T_COLS];

    banner("TEST 3: tile of a bigger matrix  SET_STRIDE + MADD");
    xil_printf(" big matrices: %d rows x %d elements (%d words per row = the DMA row pitch)\r\n", BIG_ROWS, BIG_PE, BIG_PW);
    xil_printf(" tile: %d rows x %d elements at big-matrix row %d, element column %d (word %d)\r\n",
               T_ROWS, T_COLS, T_R0, T_C0W * 4, T_C0W);
    xil_printf(" the load / store is one DMA transaction per tile row (%d words each);\r\n", T_COLS / 4);
    xil_printf(" everything outside the tile in the result matrix has to stay 0\r\n");
    xil_printf(" program: SET_* with SET_STRIDE %d on d0 (A), d1 (B), d2 (R) | VLOAD_PAIR | MADD d2,d0,d1 | VSTORE d2\r\n", BIG_PW);

    const u32 prog[] = {
        DDR_HI(0, TA_ADDR + T_ADDR_OFF), DDR_LO(0, TA_ADDR + T_ADDR_OFF), LBASE(0, 0), STRIDE(0, BIG_PW), SHAPE(0, T_ROWS, T_COLS),
        DDR_HI(1, TB_ADDR + T_ADDR_OFF), DDR_LO(1, TB_ADDR + T_ADDR_OFF), LBASE(1, 0), STRIDE(1, BIG_PW), SHAPE(1, T_ROWS, T_COLS),
        DDR_HI(2, TR_ADDR + T_ADDR_OFF), DDR_LO(2, TR_ADDR + T_ADDR_OFF), LBASE(2, 0), STRIDE(2, BIG_PW),
        LOAD_PAIR(0, 1),                                  /* 4 DMA transactions of 2 words per input */
        COMP(MADD, 2, 0, 1),
        STORE(2),                                         /* 4 DMA transactions of 2 words into the big matrix */
        WAIT_IDLE(2),
    };

    for (int i = 0; i < BIG_ROWS * BIG_PE; i++) {
        a[i] = (u16)(i + 1);
        b[i] = (u16)(3 * i + 7);
        r[i] = 0;
    }
    Xil_DCacheFlushRange(TA_ADDR, BIG_BYTES);
    Xil_DCacheFlushRange(TB_ADDR, BIG_BYTES);
    Xil_DCacheFlushRange(TR_ADDR, BIG_BYTES);

    /* the tile as the program sees it: rows of the big matrices, T_COLS elements each */
    for (int row = 0; row < T_ROWS; row++)
        for (int c = 0; c < T_COLS; c++) {
            int i = (T_R0 + row) * BIG_PE + T_C0W * 4 + c;
            ta[row * T_COLS + c] = a[i];
            tb[row * T_COLS + c] = b[i];
            te[row * T_COLS + c] = (u16)(a[i] + b[i]);
        }
    print_matrix("Input A tile (read from the big matrix with stride)", ta, T_ROWS, T_COLS, T_COLS, 0);
    print_matrix("Input B tile (read from the big matrix with stride)", tb, T_ROWS, T_COLS, T_COLS, 0);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(TR_ADDR, BIG_BYTES);

    for (int row = 0; row < T_ROWS; row++)
        for (int c = 0; c < T_COLS; c++)
            tr[row * T_COLS + c] = r[(T_R0 + row) * BIG_PE + T_C0W * 4 + c];

    int bad_tile = print_matrix("Output tile (written into the big result matrix)", tr, T_ROWS, T_COLS, T_COLS, te);
    if (bad_tile) print_matrix("Expected tile  A + B", te, T_ROWS, T_COLS, T_COLS, 0);

    /* the whole result matrix, one character per 64-bit word:
     *   T tile word, correct    . untouched word, correct    X wrong value in the word */
    int bad = 0;
    xil_printf("\r\n Big result matrix, one character per 64-bit word (T = tile word, . = untouched, X = wrong)\r\n");
    xil_printf("          word: ");
    for (int w = 0; w < BIG_PW; w++) xil_printf("%c", (char)('0' + w % 10));
    xil_printf("\r\n");
    for (int row = 0; row < BIG_ROWS; row++) {
        xil_printf("         row ");
        put_num(row, 2);
        xil_printf(": ");
        for (int w = 0; w < BIG_PW; w++) {
            int in_tile = (row >= T_R0 && row < T_R0 + T_ROWS) && (w >= T_C0W && w < T_C0W + T_COLS / 4);
            int wrong = 0;
            for (int l = 0; l < 4; l++) {
                int i = row * BIG_PE + w * 4 + l;
                u16 want = in_tile ? (u16)(a[i] + b[i]) : 0;           /* outside the tile: untouched */
                if (r[i] != want) { wrong++; bad++; }
            }
            xil_printf("%c", wrong ? 'X' : (in_tile ? 'T' : '.'));
        }
        xil_printf("\r\n");
    }
    verdict("test 3", bad, BIG_ROWS * BIG_PE);
}

int main(void)
{
    xil_printf("\r\n SIMD processor test: vectors, matrices and a strided tile\r\n");
    xil_printf(" (16-bit elements, 4 per 64-bit word; '*' marks a wrong value, padding lanes are shown in hex after '|')\r\n");

    test_vector();
    test_matrix();
    test_tile();

    rule('=');
    if (failures == 0)
        xil_printf(" ALL TESTS PASSED\r\n");
    else
        xil_printf(" FAILED: %d wrong values in total\r\n", failures);
    rule('=');

    while (1);
}
